import pytest
from tasks import Task,CASES,run,replay,Rejected


def test_pi_replay():
    report=run(replay)
    assert [len(r["decisions"]) for r in report["rounds"]]==[5,4,4]
    assert all(t["passed"] for t in report["results"])
    assert [t["actions"] for t in report["results"]]==[5,8,8,5,0]
    for row in report["results"][:4]:
        assert row["physics"]["tracking_error_mm"]<1
        assert row["physics"]["contact_steps"]==500


def test_wrong_object_and_repeat(tmp_path):
    t=Task(tmp_path/"test",1,CASES[0])
    try:
        obs=t.initial()
        red=next(i for i,x in obs["visible"].items() if x["color"]=="red")
        for name,obj in [("grasp","99"),("lift",red),("replace",red)]:
            with pytest.raises(Rejected):
                t.apply(dict(tool=name,object=obj))
        t.apply(dict(tool="grasp",object=red))
        with pytest.raises(Rejected):
            t.apply(dict(tool="grasp",object=red))
        t.apply(dict(tool="lift",object=red))
        t.apply(dict(tool="finish",object=red))
        result=t.score()
        assert result["physics"]["success"] and not result["passed"]
    finally:
        t.close()


def test_abort_present_target(tmp_path):
    t=Task(tmp_path/"present",1,CASES[0])
    try:
        t.initial()
        t.apply(dict(tool="abort",object=None))
        assert not t.score()["passed"]
    finally:
        t.close()
