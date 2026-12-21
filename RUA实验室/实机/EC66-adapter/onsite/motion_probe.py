"""Execute one bounded motion command sent by motion.py (runs on Ubuntu via SSH stdin).

Reads base64 JSON from env MOTION_CMD. Supported actions:
  status | gripper (target 0..1000) | stream (q_start -> q_target deg, small delta) | stop

Every action returns before/after feedback. Refuses if controller is not remote mode,
not stopped, servo off, collision nonzero, or transparent transmission is busy.
"""
import base64
import json
import math
import os
import subprocess
import sys
import time
from contextlib import closing

import numpy as np

from ora.environment.backends.ec66.drivers.elite import EliteClient
from ora.environment.backends.ec66.drivers.gripper import Gripper

ROBOT_IP, ROBOT_PORT = "192.168.1.200", 8055
GRIP_PORT, GRIP_ID = "/dev/ttyUSB0", 1
MAX_JOINT_STEP_DEG = 5.0
SAMPLE_S = 0.01


def _arm_state(e):
    return dict(joints=e.joints(), pose=e.flange_pose(), state=e.robot_state(),
                mode=e.robot_mode(), servo=e.servo_status(), motor=e.motor_status(),
                collision=e.collision_state(), tt=e.tt_state())


def _arm_ready(s):
    return bool(s["mode"] == 2 and s["state"] == 0 and s["collision"] == 0
                and s["servo"] is True and s["motor"] is True and s["tt"] == 0)


def _grip_state(g):
    s = g.state()
    return {k: s.get(k) for k in ("motion_state", "motion_state_text", "fault",
                                  "temperature_C", "position", "force_setting")}


def _open_gripper():
    import os as _os
    if not _os.path.samefile(GRIP_PORT, "/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0"):
        raise RuntimeError("serial adapter changed")
    chk = subprocess.run(["fuser", GRIP_PORT], capture_output=True, timeout=3)
    if chk.returncode != 1 or chk.stderr or chk.stdout:
        raise RuntimeError("gripper port occupied or uncertain")
    return Gripper(GRIP_PORT, GRIP_ID, timeout=0.3, allow_arm=True)


def act_status(cmd):
    with closing(EliteClient(ip=ROBOT_IP, port=ROBOT_PORT, timeout=2.0, allow_arm=False)) as e:
        e.connect()
        out = {"ok": True, "arm": _arm_state(e)}
    try:
        with closing(_open_gripper()) as g:
            out["gripper"] = _grip_state(g)
    except Exception as exc:
        out["gripper_error"] = str(exc)[:200]
    return out


def act_gripper(cmd):
    target = cmd.get("target")
    if isinstance(target, bool) or not isinstance(target, int) or not 0 <= target <= 1000:
        return {"ok": False, "error": "target must be int in 0..1000"}
    with closing(_open_gripper()) as g:
        g.arm()
        before = _grip_state(g)
        g.move(target)
        time.sleep(0.9)
        after = _grip_state(g)
    return {"ok": True, "before": before, "after": after, "target": target}


def act_stream(cmd):
    q_start = np.asarray(cmd.get("q_start"), dtype=float)
    q_target = np.asarray(cmd.get("q_target"), dtype=float)
    duration = float(cmd.get("duration_s", 2.0))
    if q_start.shape != (6,) or q_target.shape != (6,) or not np.isfinite(q_start).all() or not np.isfinite(q_target).all():
        return {"ok": False, "error": "q_start/q_target must be 6 finite numbers"}
    dq = np.abs(q_target - q_start)
    if dq.max() > MAX_JOINT_STEP_DEG:
        return {"ok": False, "error": f"joint step {dq.max():.2f} deg exceeds {MAX_JOINT_STEP_DEG}"}
    if not (0.5 <= duration <= 4.0):
        return {"ok": False, "error": "duration_s must be 0.5..4.0"}
    n = int(round(duration / SAMPLE_S))
    if not 50 <= n <= 400:
        return {"ok": False, "error": "invalid sample count"}

    out = {"ok": False}
    with closing(EliteClient(ip=ROBOT_IP, port=ROBOT_PORT, timeout=2.0, allow_arm=True)) as e:
        e.connect()
        e.arm()
        pre = _arm_state(e)
        out["pre"] = pre
        if not _arm_ready(pre):
            out["error"] = "controller not ready (need remote/stopped/servo/collision 0/tt 0)"
            return out
        if np.abs(np.asarray(pre["joints"]) - q_start).max() > 0.25:
            out["error"] = "controller joints differ from q_start"
            return out
        if not e.tt_init(40.0, 10.0, 0.3):
            out["error"] = "tt_init rejected"
            return out
        if not e.tt_set_current(q_start.tolist()):
            out["error"] = "tt_set_current rejected"
            e.tt_clear()
            return out
        t0 = time.monotonic()
        aborted = None
        k = 0
        for k in range(1, n + 1):
            s = k / n
            ease = s * s * (3 - 2 * s)
            q = q_start + (q_target - q_start) * ease
            if not e.tt_put(q.tolist()):
                aborted = f"tt_put false at {k}/{n}"
                break
            if k % 20 == 0:
                cs = e.collision_state()
                rs = e.robot_state()
                if cs not in (0, None) or rs in (2, 4, 5):
                    aborted = f"collision={cs} state={rs} at {k}/{n}"
                    break
            dt = t0 + k * SAMPLE_S - time.monotonic()
            if dt > 0:
                time.sleep(dt)
        out["sent"] = k
        out["aborted"] = aborted
        if aborted:
            try:
                e.stop()
                out["stop_sent"] = True
            except Exception as exc:
                out["stop_error"] = str(exc)[:150]
        out["tt_clear"] = bool(e.tt_clear())
        time.sleep(0.5)
        post = _arm_state(e)
        out["post"] = post
        out["ok"] = aborted is None
        if aborted:
            out["error"] = aborted
    return out


def act_stop(cmd):
    with closing(EliteClient(ip=ROBOT_IP, port=ROBOT_PORT, timeout=2.0, allow_arm=True)) as e:
        e.connect()
        e.arm()
        ok = e.stop()
        time.sleep(0.3)
        return {"ok": bool(ok), "post": _arm_state(e)}


ACTIONS = {"status": act_status, "gripper": act_gripper, "stream": act_stream, "stop": act_stop}


def main():
    try:
        cmd = json.loads(base64.b64decode(os.environ["MOTION_CMD"]).decode())
        action = cmd.get("action")
        if action not in ACTIONS:
            raise ValueError("unknown action")
        result = ACTIONS[action](cmd)
        result.setdefault("action", action)
        result["time"] = time.strftime("%Y-%m-%dT%H:%M:%S%z")
    except Exception as exc:
        result = {"ok": False, "error": f"{type(exc).__name__}: {str(exc)[:200]}"}
    print("MOTION_RESULT=" + json.dumps(result, ensure_ascii=False))


if __name__ == "__main__":
    main()
