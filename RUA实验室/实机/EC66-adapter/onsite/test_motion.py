import json
import math

import pytest

import motion
from zwt_ec66.kin import Kin


def arm_state():
    snap = json.loads((motion.PROJECT / "EC66机械臂" / "EC66-EG" / "snapshot.json").read_text(encoding="utf-8-sig"))
    return {"joints": snap["joints"], "pose": snap["flange_pose"], "state": 0, "mode": 2,
            "servo": True, "motor": True, "collision": 0, "tt": 0}


@pytest.fixture(scope="module")
def kin():
    return Kin(use_pinocchio=False)


def test_plan_jog_up_10mm(kin):
    plan = motion.plan_jog(arm_state(), 0, 0, 10, 5.0, kin)
    assert plan["duration_s"] == 2.0
    assert plan["fk_error_mm"] < 1.0
    assert max(abs(v) for v in plan["joint_delta_deg"]) <= motion.MAX_DQ_DEG
    assert len(plan["q_start"]) == 6 and len(plan["q_target"]) == 6
    assert plan["expected"] == {"dx": 0.0, "dy": 0.0, "dz": 10.0}


@pytest.mark.parametrize("dx,dy,dz", [(11, 0, 0), (0, 0, -10.5), (0, 0, 1.0), (0, 0, 0), (8, 8, 0)])
def test_plan_jog_rejects_bad_step(kin, dx, dy, dz):
    with pytest.raises(motion.Refused):
        motion.plan_jog(arm_state(), dx, dy, dz, 5.0, kin)


def test_plan_jog_rejects_bad_speed_and_state(kin):
    with pytest.raises(motion.Refused):
        motion.plan_jog(arm_state(), 0, 0, 5, 6.0, kin)
    st = arm_state()
    st["mode"] = 1
    with pytest.raises(motion.Refused):
        motion.plan_jog(st, 0, 0, 5, 5.0, kin)
    st = arm_state()
    st["collision"] = 1
    with pytest.raises(motion.Refused):
        motion.plan_jog(st, 0, 0, 5, 5.0, kin)
    st = arm_state()
    st["pose"] = [st["pose"][0] + 50.0, st["pose"][1], st["pose"][2], *st["pose"][3:]]
    with pytest.raises(motion.Refused):
        motion.plan_jog(st, 0, 0, 5, 5.0, kin)


def test_verify_jog():
    plan = {"expected": {"dx": 0.0, "dy": 0.0, "dz": 10.0}}
    pre = {"pose": [-341.0, 182.0, 328.0, 0, 0, 0]}
    post = {"pose": [-340.9, 182.0, 337.9, 0, 0, 0]}
    v = motion.verify_jog(plan, pre, post)
    assert v["ok"] and v["error_mm"] < 0.2
    bad = {"pose": [-341.0, 182.0, 331.0, 0, 0, 0]}
    assert not motion.verify_jog(plan, pre, bad)["ok"]
    back = {"pose": [-341.0, 182.0, 318.0, 0, 0, 0]}
    assert not motion.verify_jog(plan, pre, back)["ok"]
