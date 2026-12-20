"""Physical EC66 task behind ORA's session and action contracts."""
import hashlib
import json
from pathlib import Path
import tempfile
import uuid
import cv2
import numpy as np
import mujoco as mj
from ora.environment.base import validate_environment_session, validate_environment_status, ENVIRONMENT_STATUS_SCHEMA
from ora.contracts.action import RUNTIME_ACTION_SCHEMA, validate_runtime_action
from archive_session import dump
from physics import Lab, ROT, STEPS, Rejected


def locate(rgb, lab):
    h,w = rgb.shape[:2]
    mask = (rgb.min(axis=2)>224).astype("uint8")
    _, _, stats, centers = cv2.connectedComponentsWithStats(mask)
    slots = [i for i,(_,_,width,height,area) in enumerate(stats)
             if i and 300<area<1300 and .6<width/height<1.6 and area>.52*width*height]
    if len(slots)!=1:
        raise Rejected("expected one bright top")
    u,v = centers[slots[0]]
    cam = lab.d.camera("eye")
    focal = h/2/np.tan(np.deg2rad(lab.m.camera("eye").fovy[0])/2)
    ray = cam.xmat.reshape(3,3) @ np.array([(u+.5-w/2)/focal,(h/2-v-.5)/focal,-1])
    # Known table height and block edge, not the simulator's block pose.
    point = cam.xpos + ray*((.008-cam.xpos[2])/ray[2])
    return point[:2].tolist()


class Session:
    steps = STEPS
    def __init__(self, folder, offset=(0.,0.)):
        self.folder = Path(folder)
        self.lab = Lab(offset)
        self.reason = self.bound = self.xy = self.camera = None
        self.done = []
        self.uid = uuid.uuid4().hex

    def start(self):
        if self.reason or self.camera is not None:
            raise Rejected("inactive or busy")
        self.folder.mkdir(parents=True,exist_ok=False)
        self.camera = mj.Renderer(self.lab.m,height=320,width=480)
        return self.status()

    def observe(self,destination):
        if self.reason or self.bound or self.camera is None:
            raise Rejected("invalid observation state")
        self.camera.update_scene(self.lab.d,camera="eye")
        rgb = self.camera.render()
        if self.xy is None:
            self.xy = locate(rgb,self.lab)
        oid = self.uid+"-"+str(len(self.done))
        dest=Path(destination)
        dest.mkdir(exist_ok=True,parents=True)
        image = dest/(oid+".png")
        data = cv2.imencode(".png",rgb[:,:,::-1])[1].tobytes()
        image.write_bytes(data)
        f,_ = self.lab.touch()
        state = dict(observation_id=oid,completed=self.done.copy(),target_xy_m=self.xy.copy(),
                     gap_mm=round(float(self.lab.d.qpos[6:8].sum()*1000),2),
                     pad_N=f.round(2).tolist(),simulation_only=True,
                     image_sha256=hashlib.sha256(data).hexdigest())
        path = dest/(oid+".json")
        dump(path,state)
        self.bound = (oid,hashlib.sha256(path.read_bytes()).hexdigest())
        return state,[image]

    def envelope(self,tool):
        if self.reason or not self.bound or tool!=self.steps[len(self.done)]:
            raise Rejected("unexpected tool or stale observation")
        oid,digest = self.bound
        if tool in ("open","close","release"):
            args = dict(arm="right",gripper=.95 if tool in ("open","release") else .2)
        else:
            args = dict(arm="right",position_m=self.xy+[{"approach":.318,"descend":.218,"lift":.328,"lower":.218,"retreat":.318}[tool]],
                        orientation_xyzw=list(ROT))
        return dict(schema=RUNTIME_ACTION_SCHEMA,action_id=oid+"-a",observation_id=oid,
                    bound_observation_sha256=digest,arguments=args,
                    action="set_gripper" if "gripper" in args else "move_pose")

    def execute(self,action):
        if not self.bound or self.reason:
            raise Rejected("no active observation")
        tool = self.steps[len(self.done)]
        validate_runtime_action(action)
        if action!=self.envelope(tool):
            raise Rejected("modified action")
        self.bound = None
        self.lab.step({"lower":"descend","release":"open","retreat":"approach"}.get(tool,tool),self.xy)
        self.done.append(tool)
        row = dict(tool=tool,action=action,sim_seconds=float(self.lab.d.time))
        dump(self.folder/(tool+".json"),row)
        if len(self.done)==len(self.steps):
            self.reason="finished"
        return row

    @property
    def is_terminal(self):
        return bool(self.reason)

    def status(self):
        return validate_environment_status(dict(schema=ENVIRONMENT_STATUS_SCHEMA,
            phase="terminal" if self.reason else "running",terminal=self.is_terminal,
            reason=self.reason,source="ec66_mujoco",policy_visibility="control_only",signals=[]))

    def abort(self,reason):
        self.reason = self.reason or "aborted"
        self.bound = None

    def persist_official_verdict(self):
        if not self.reason:
            raise Rejected("running")
        result = dict(status=self.status(),physics=self.lab.verdict(),completed=self.done,
                      detected_xy=self.xy,physical_hardware=False)
        dump(self.folder/"verdict.json",result)
        return result

    def finalize_operator_video(self):
        return None

    def close(self):
        self.abort("closed")
        if self.camera is not None:
            self.camera.close()
            self.camera = None


def policy(obs):
    if not obs["simulation_only"] or obs["completed"]!=list(STEPS[:len(obs["completed"])]):
        return "abort"
    if len(obs["completed"]) in (1,2,3) and obs["gap_mm"]<=40:
        return "abort"
    if len(obs["completed"])==4 and min(obs["pad_N"])<=0:
        return "abort"
    return STEPS[len(obs["completed"])]


def episode(offset=(0,0),capture=None,decide=policy):
    with tempfile.TemporaryDirectory() as tmp:
        session=validate_environment_session(Session(Path(tmp)/"session",offset))
        try:
            session.start()
            session.lab.capture=capture
            while not session.is_terminal:
                state,_=session.observe(Path(tmp)/"obs")
                tool=decide(state)
                if tool=="abort":
                    session.abort("policy")
                    break
                session.execute(session.envelope(tool))
            return session.persist_official_verdict()
        finally:
            session.close()


if __name__=="__main__":
    print(json.dumps(episode(),indent=2))
