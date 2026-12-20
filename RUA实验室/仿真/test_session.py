import json
import numpy as np
import pytest
from archive_session import ArchiveSession
from memory_cell import Rejected, flange
from geometry import screen, solve, seed, vision
from preview import run, parse
from ora.environment.base import validate_environment_session
from ora.contracts.action import validate_runtime_action


def test_roundtrip(tmp_path):
    folder = tmp_path/"episode"
    result = run(folder)
    assert result["preview_complete"] and result["steps"] == 5
    assert not result["physical_motion"] and result["grasp_success"] is None
    rows = [json.loads(f.read_text()) for f in sorted(folder.glob("receipt*"))]
    assert [r["tool"] for r in rows] == ["open","approach","descend","close","lift"]
    for row in rows:
        a = validate_runtime_action(row["action"])
        if a["action"] == "move_pose":
            np.testing.assert_allclose(flange(row["after"]["q_rad"])[:3,3],
                                       a["arguments"]["position_m"], atol=1e-5)


def test_binding(tmp_path):
    folder = tmp_path/"archive"
    s = validate_environment_session(ArchiveSession(folder))
    s.start()
    s.observe(folder)
    first = s.envelope("open")
    for key,value in [("action_id","bad"),("bound_observation_sha256","bad"),
                      ("observation_id","bad"),("arguments",dict(arm="left",gripper=1))]:
        with pytest.raises(Rejected):
            s.execute(dict(first, **{key:value}))
    with pytest.raises(Rejected):
        s.envelope("lift")
    assert s.cell.observe()["opening"] == 0.5
    s.execute(first)
    with pytest.raises(Rejected):
        s.execute(first)
    s.observe(folder)
    with pytest.raises(Rejected):
        s.execute(first)
    s.abort("user")
    with pytest.raises(Rejected):
        s.execute(first)
    assert not s.cell.observe()["owned"] and not s.persist_official_verdict()["preview_complete"]


@pytest.mark.parametrize("calls", [[], ["open","lift"], ["move_joint"], ["open:bad"]])
def test_bad_tool(calls):
    items = [dict(type="function",function=dict(name=n.split(":")[0],
             arguments='{"q":1}' if ":" in n else "{}")) for n in calls]
    with pytest.raises(Rejected):
        parse(dict(choices=[dict(message=dict(tool_calls=items))]))


def test_unreachable():
    with pytest.raises(Rejected):
        solve(seed(), [4,0,0], [0,0,0,1])


def test_table():
    with pytest.raises(Rejected, match="table"):
        screen(seed(), 0.2)


def test_no_target():
    with pytest.raises(ValueError):
        vision.select(np.zeros((480,640,3),dtype=np.uint8))


def test_local_ik():
    from scipy.spatial.transform import Rotation
    q = seed()
    t = flange(q)
    x = solve(q+.01, t[:3,3], Rotation.from_matrix(t[:3,:3]).as_quat())
    np.testing.assert_allclose(flange(x),t,atol=1e-5)

@pytest.mark.parametrize("patch", [
    {"completed":["close"]}, {"opening":True}, {"frames":0}, {"offline":False},
    {"motion_permitted":True}, {"block_height_mm":float("nan")}, {"opening":0.1}])
def test_feedback_mismatch(patch):
    from preview import verify
    data = dict(completed=["open"],opening=1.,frames=30,offline=True,
                motion_permitted=False,block_height_mm=40.)
    data.update(patch)
    with pytest.raises(Rejected):
        verify(data, "approach")
    verify(data, "abort")
