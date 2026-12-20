"""In-process ORA session using recorded observations and memory-only state."""
import hashlib
import json
import uuid
from pathlib import Path
import numpy as np
from ora.contracts.action import validate_runtime_action, RUNTIME_ACTION_SCHEMA
from ora.environment.base import validate_environment_status, ENVIRONMENT_STATUS_SCHEMA
from geometry import DATA, scene, seed, plan, solve, check_path, screen
from memory_cell import MemoryCell, Rejected


def dump(path, obj):
    with path.open("x", encoding="utf8") as f:
        json.dump(obj, f, ensure_ascii=False, allow_nan=False, indent=2)


class ArchiveSession:
    def __init__(self, folder):
        self.folder = Path(folder)
        self.cell = MemoryCell(seed(), 0.5)
        self.held = self.bound = self.reason = None
        self.index = 0
        self.trace = []
        self.uid = uuid.uuid4().hex

    def start(self):
        if self.held or self.reason:
            raise Rejected("already started or closed")
        self.folder.mkdir(parents=True, exist_ok=False)
        self.scene = scene()
        self.table, self.steps = plan(self.scene)
        self.held = self.cell.take_over(("arm",), mode="hold", gripper_limits={})
        return self.status()

    def observe(self, destination):
        if not self.held or self.reason:
            raise Rejected("inactive")
        destination = Path(destination)
        destination.mkdir(parents=True, exist_ok=True)
        oid = self.uid + "-" + str(self.index)
        state = dict(observation_id=oid, archive=self.scene, state=self.cell.observe(),
                     completed=[r["tool"] for r in self.trace], motion_permitted=False,
                     image_source="archived earlier still, unchanged throughout")
        image = destination / (oid+".jpg")
        with image.open("xb") as f:
            f.write((DATA/"cam_high.jpg").read_bytes())
        state["image_sha256"] = hashlib.sha256(image.read_bytes()).hexdigest()
        path = destination / (oid+".json")
        dump(path, state)
        self.bound = (oid, hashlib.sha256(path.read_bytes()).hexdigest())
        return state, [image]

    def envelope(self, tool):
        if not self.bound or self.reason or tool != self.steps[self.index][0]:
            raise Rejected("stale observation or unexpected tool")
        oid, digest = self.bound
        args = self.steps[self.index][1]
        return dict(schema=RUNTIME_ACTION_SCHEMA, observation_id=oid, action_id=oid+"-action",
                    bound_observation_sha256=digest, arguments=json.loads(json.dumps(args)),
                    action="set_gripper" if "gripper" in args else "move_pose")

    def execute(self, action):
        if self.reason or not self.bound:
            raise Rejected("no active observation")
        tool = self.steps[self.index][0]
        expected = self.envelope(tool)
        a = validate_runtime_action(action)
        if action != expected:
            raise Rejected("unbound or modified action")
        args = a["arguments"]
        q = self.held.joints()["arm"]
        count = 1
        if a["action"] == "move_pose":
            target = solve(q, args["position_m"], args["orientation_xyzw"])
            count = check_path(q, target, self.table)
            self.held.command({"arm": target})
        else:
            screen(q, self.table)
            self.held.grip({"arm": args["gripper"]})
        self.bound = None
        receipt = dict(tool=tool, action=a, samples=count, after=self.cell.observe(),
                       max_joint_delta_deg=float(np.rad2deg(abs(self.held.joints()["arm"]-q).max())))
        dump(self.folder/f"receipt-{self.index}.json", receipt)
        self.trace.append(receipt)
        self.index += 1
        if self.index == len(self.steps):
            self.reason = "preview_complete"
            self.held.release()
        return receipt

    @property
    def is_terminal(self):
        return bool(self.reason)

    def status(self):
        return validate_environment_status(dict(schema=ENVIRONMENT_STATUS_SCHEMA,
            phase="terminal" if self.reason else "running", terminal=self.is_terminal,
            reason=self.reason, source="ec66_archive", policy_visibility="control_only", signals=[]))

    def abort(self, reason):
        self.reason = self.reason or "aborted"
        self.bound = None
        self.cell.disable_all()

    def persist_official_verdict(self):
        if not self.reason:
            raise Rejected("still running")
        result = dict(status=self.status(), preview_complete=self.reason=="preview_complete",
                      grasp_success=None, physical_motion=False, steps=self.index,
                      limitations=["static RGB-D", "unverified TCP and extrinsics", "proxy collision only",
                                   "no contact, force or object dynamics"])
        dump(self.folder/"verdict.json", result)
        return result

    def finalize_operator_video(self):
        return None

    def close(self):
        self.abort("closed")
