"""Bounded real-machine motion client for EC66 + EG (Windows side, talks to Ubuntu over SSH).

Limits per action:
  - translation jog: |dx|,|dy|,|dz| <= 10 mm, total 2..10 mm, speed <= 5 mm/s (<=4 s), max joint delta <= 5 deg,
    URDF limit margin >= 3 deg, FK vs controller flange <= 5 mm.
  - gripper: target 0..1000, at most 500 raw units from current position per call.
Every action records before/after feedback and a receipt under motion_runs/<timestamp>/.
"""
import argparse
import base64
import json
import math
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
PROJECT = HERE.parents[3]
LIB = PROJECT / "EC66机械臂" / "EC66-Library"
if str(LIB) not in sys.path:
    sys.path.insert(0, str(LIB))
from zwt_ec66.kin import Kin  # noqa: E402

MAX_STEP_MM = 10.0
MIN_STEP_MM = 2.0
MAX_SPEED_MM_S = 5.0
MIN_SPEED_MM_S = 2.5
MAX_DQ_DEG = 5.0
LIMIT_MARGIN_DEG = 3.0
FK_TOL_MM = 5.0
MAX_GRIP_DELTA = 500
SAMPLE_S = 0.01


class Refused(ValueError):
    pass


def remote(cmd, timeout=70):
    src = (HERE / "motion_probe.py").read_text(encoding="utf-8-sig")
    b64 = base64.b64encode(json.dumps(cmd, allow_nan=False).encode()).decode()
    inner = "source ~/Andy/RUA/env.sh >/dev/null 2>&1; export MOTION_CMD=" + b64 + "; exec python -B -"
    args = ["ssh", "-T", "-o", "BatchMode=yes", "-o", "StrictHostKeyChecking=yes",
            "-o", "ConnectTimeout=6", "-o", "ClearAllForwardings=yes", "ubuntu20",
            "bash -c '" + inner + "'"]
    r = subprocess.run(args, input=src.encode(), capture_output=True, timeout=timeout)
    rows = [x for x in r.stdout.splitlines() if x.startswith(b"MOTION_RESULT=")]
    if r.returncode or len(rows) != 1:
        msg = r.stderr.decode("utf8", "replace").strip()[-400:] or "no MOTION_RESULT"
        raise RuntimeError("remote failed: " + msg)
    return json.loads(rows[0].split(b"=", 1)[1])


def _norm_branch(q_ctrl_deg, kin):
    out = []
    for d, lo, hi in zip(q_ctrl_deg, kin.lower_rad, kin.upper_rad):
        b = math.radians(float(d))
        cands = [b + 2 * math.pi * k for k in range(-2, 3)]
        ok = [c for c in cands if lo <= c <= hi]
        out.append(min(ok, key=lambda c: abs(c - b)) if ok else b)
    return np.array(out)


def _rotvec(R):
    tr = float(R[0, 0] + R[1, 1] + R[2, 2])
    c = max(-1.0, min(1.0, (tr - 1.0) / 2.0))
    th = math.acos(c)
    vee = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]], float)
    if th < 1e-6:
        return 0.5 * vee
    return vee / (2.0 * math.sin(th)) * th


def _ik(kin, q0, T, iters=80):
    lo = kin.lower_rad + math.radians(1.0)
    hi = kin.upper_rad - math.radians(1.0)
    q = np.clip(np.asarray(q0, float), lo, hi)
    eps = 1e-5
    for _ in range(iters):
        T0 = kin.fk_flange_T(q)
        ep = T[:3, 3] - T0[:3, 3]
        er = _rotvec(T[:3, :3] @ T0[:3, :3].T)
        err = np.r_[ep, er]
        if np.linalg.norm(ep) < 2e-4 and np.linalg.norm(er) < 2e-3:
            return q
        J = np.zeros((6, 6))
        for i in range(6):
            dq = np.zeros(6)
            dq[i] = eps
            Tp = kin.fk_flange_T(q + dq)
            J[:3, i] = (Tp[:3, 3] - T0[:3, 3]) / eps
            J[3:, i] = _rotvec(Tp[:3, :3] @ T0[:3, :3].T) / eps
        dq = J.T @ np.linalg.solve(J @ J.T + 1e-3 * np.eye(6), err)
        n = np.linalg.norm(dq)
        if n > 0.3:
            dq *= 0.3 / n
        q = np.clip(q + dq, lo, hi)
    raise Refused("IK did not converge")


def check_ready(arm):
    if arm.get("mode") != 2:
        raise Refused("controller not in remote mode")
    if arm.get("state") != 0:
        raise Refused("controller state is not stopped")
    if arm.get("collision") != 0:
        raise Refused("collision state nonzero")
    if arm.get("servo") is not True or arm.get("motor") is not True:
        raise Refused("servo/motor not enabled")
    if arm.get("tt") != 0:
        raise Refused("transparent transmission busy")


def plan_jog(arm, dx, dy, dz, speed, kin):
    check_ready(arm)
    for name, v in (("dx", dx), ("dy", dy), ("dz", dz), ("speed", speed)):
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
            raise Refused(f"{name} must be finite number")
    for v in (dx, dy, dz):
        if abs(v) > MAX_STEP_MM:
            raise Refused(f"|axis step| exceeds {MAX_STEP_MM} mm")
    dist = float(math.sqrt(dx * dx + dy * dy + dz * dz))
    if not MIN_STEP_MM <= dist <= MAX_STEP_MM:
        raise Refused(f"step norm {dist:.2f} mm outside {MIN_STEP_MM}..{MAX_STEP_MM} mm")
    if not MIN_SPEED_MM_S <= speed <= MAX_SPEED_MM_S:
        raise Refused(f"speed outside {MIN_SPEED_MM_S}..{MAX_SPEED_MM_S} mm/s")
    duration = max(0.6, dist / float(speed))
    if duration > 4.0:
        raise Refused("duration would exceed 4 s")

    q_ctrl = np.asarray(arm["joints"], float)
    ref = np.asarray(arm["pose"][:3], float)
    if q_ctrl.shape != (6,) or not np.isfinite(q_ctrl).all() or ref.shape != (3,):
        raise Refused("bad arm feedback shape")
    q0 = _norm_branch(q_ctrl, kin)
    T0 = kin.fk_flange_T(q0)
    fk_err = float(np.linalg.norm(T0[:3, 3] * 1000.0 - ref))
    if fk_err > FK_TOL_MM:
        raise Refused(f"FK mismatch {fk_err:.2f} mm > {FK_TOL_MM} mm")
    T1 = T0.copy()
    T1[0, 3] += dx / 1000.0
    T1[1, 3] += dy / 1000.0
    T1[2, 3] += dz / 1000.0
    qt = _ik(kin, q0, T1)
    dq_deg = np.degrees(qt - q0)
    if float(np.abs(dq_deg).max()) > MAX_DQ_DEG:
        raise Refused(f"joint delta {float(np.abs(dq_deg).max()):.2f} deg exceeds {MAX_DQ_DEG}")
    margin = math.radians(LIMIT_MARGIN_DEG)
    if np.any(qt < kin.lower_rad + margin) or np.any(qt > kin.upper_rad - margin):
        raise Refused("target too close to joint limits")
    q_target_ctrl = q_ctrl + dq_deg
    return {
        "q_start": [float(v) for v in q_ctrl],
        "q_target": [float(v) for v in q_target_ctrl],
        "duration_s": round(duration, 3),
        "expected": {"dx": float(dx), "dy": float(dy), "dz": float(dz)},
        "fk_error_mm": round(fk_err, 3),
        "joint_delta_deg": [round(float(v), 3) for v in dq_deg],
        "limit_margin_deg": LIMIT_MARGIN_DEG,
    }


def verify_jog(plan, pre, post):
    exp = np.array([plan["expected"]["dx"], plan["expected"]["dy"], plan["expected"]["dz"]], float)
    ach = np.asarray(post["pose"][:3], float) - np.asarray(pre["pose"][:3], float)
    dist = float(np.linalg.norm(exp))
    err = float(np.linalg.norm(ach - exp))
    tol = max(1.5, 0.2 * dist)
    along = float(np.dot(ach, exp) / dist) if dist else 0.0
    return {"ok": bool(err <= tol and along >= 0.5 * dist),
            "achieved_delta_mm": [round(float(v), 3) for v in ach],
            "expected_delta_mm": [round(float(v), 3) for v in exp],
            "error_mm": round(err, 3), "tolerance_mm": round(tol, 3)}


def _save(run_dir, seq, action, payload):
    path = Path(run_dir) / f"{seq:02d}-{action}.json"
    path.write_text(json.dumps(payload, ensure_ascii=False, indent=2, allow_nan=False), encoding="utf8")
    return path


def _new_run_dir():
    d = HERE / "motion_runs" / datetime.now().strftime("%Y%m%d-%H%M%S")
    d.mkdir(parents=True, exist_ok=False)
    return d


def cmd_status():
    print(json.dumps(remote({"action": "status"}), ensure_ascii=False, indent=1))
    return 0


def cmd_gripper(target):
    if not 0 <= target <= 1000:
        print("refused: target must be 0..1000")
        return 1
    st = remote({"action": "status"})
    cur = (st.get("gripper") or {}).get("position")
    if cur is None:
        print("refused: gripper state unavailable")
        return 1
    if abs(target - cur) > MAX_GRIP_DELTA:
        print(f"refused: |{target}-{cur}| > {MAX_GRIP_DELTA} per call")
        return 1
    res = remote({"action": "gripper", "target": int(target)})
    run = _new_run_dir()
    rec = {"action": "gripper", "target": int(target), "before_position": cur, "result": res}
    _save(run, 1, "gripper", rec)
    print(json.dumps({"ok": res.get("ok"), "target": target,
                      "after": (res.get("after") or {}).get("position"),
                      "state": (res.get("after") or {}).get("motion_state_text"),
                      "receipt": str(run)}, ensure_ascii=False))
    return 0 if res.get("ok") else 1


def cmd_jog(dx, dy, dz, speed):
    kin = Kin(use_pinocchio=False)
    st = remote({"action": "status"})
    arm = st.get("arm")
    if not isinstance(arm, dict):
        print("refused: no arm state")
        return 1
    try:
        plan = plan_jog(arm, dx, dy, dz, speed, kin)
    except Refused as exc:
        print("refused:", exc)
        return 1
    run = _new_run_dir()
    _save(run, 1, "plan", {"plan": plan, "arm_before": arm})
    res = remote({"action": "stream", "q_start": plan["q_start"], "q_target": plan["q_target"],
                  "duration_s": plan["duration_s"]}, timeout=80)
    rec = {"action": "jog", "plan": plan, "result": res}
    if res.get("ok") and isinstance(res.get("pre"), dict) and isinstance(res.get("post"), dict):
        rec["verify"] = verify_jog(plan, res["pre"], res["post"])
    _save(run, 2, "jog", rec)
    ok = bool(res.get("ok") and rec.get("verify", {}).get("ok"))
    print(json.dumps({"ok": ok, "error": res.get("error"),
                      "verify": rec.get("verify"),
                      "joints_after": (res.get("post") or {}).get("joints"),
                      "receipt": str(run)}, ensure_ascii=False))
    return 0 if ok else 1


def cmd_stop():
    res = remote({"action": "stop"})
    run = _new_run_dir()
    _save(run, 1, "stop", res)
    print(json.dumps({"ok": res.get("ok"), "post": res.get("post"), "receipt": str(run)}, ensure_ascii=False))
    return 0 if res.get("ok") else 1


def main(argv=None):
    ap = argparse.ArgumentParser(description="EC66 + EG bounded motion client (small, slow, with receipts)")
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("status")
    g = sub.add_parser("gripper"); g.add_argument("target", type=int)
    j = sub.add_parser("jog")
    j.add_argument("--dx", type=float, default=0.0)
    j.add_argument("--dy", type=float, default=0.0)
    j.add_argument("--dz", type=float, default=0.0)
    j.add_argument("--speed", type=float, default=MAX_SPEED_MM_S)
    sub.add_parser("stop")
    a = ap.parse_args(argv)
    try:
        if a.cmd == "status":
            return cmd_status()
        if a.cmd == "gripper":
            return cmd_gripper(a.target)
        if a.cmd == "jog":
            return cmd_jog(a.dx, a.dy, a.dz, a.speed)
        if a.cmd == "stop":
            return cmd_stop()
    except Exception as exc:
        print(f"error: {type(exc).__name__}: {exc}")
        return 1


if __name__ == "__main__":
    sys.exit(main())
