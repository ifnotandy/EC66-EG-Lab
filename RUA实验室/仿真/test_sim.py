import numpy as np
import pytest
from sim_session import episode,Session,locate
from physics import Lab,Rejected
from simulate import negative
from sim_agent import run_model
from sim_model import build,HERE
from memory_cell import flange


def test_model():
    assert build()==(HERE/"ec66.xml").read_text(encoding="utf8")
    lab=Lab()
    assert lab.m.neq==0 and lab.m.nmocap==0 and not lab.d.xfrc_applied.any()
    np.testing.assert_allclose(lab.d.body("flan").xpos,flange(lab.d.qpos[:6])[:3,3],atol=1e-5)
    with pytest.raises(Rejected):
        locate(np.zeros((320,480,3),np.uint8),lab)


@pytest.mark.parametrize("kind",["miss","no_close"])
def test_negative(kind):
    result=negative(kind)
    assert not result["success"] and result["lift_mm"]<1


def test_agent():
    result=run_model()
    assert result["provider"]=="fixture" and len(result["calls"])==5
    assert result["physics"]["success"] and result["physics"]["contact_steps"]==500


def test_changed_action(tmp_path):
    s=Session(tmp_path/"test")
    try:
        s.start()
        s.observe(tmp_path)
        a=s.envelope("open")
        with pytest.raises(Rejected):
            s.execute(dict(a,bound_observation_sha256="wrong"))
        s.execute(a)
        with pytest.raises(Rejected):
            s.execute(a)
    finally:
        s.close()


def test_abort():
    result=episode(decide=lambda obs:"abort")
    assert not result["physics"]["success"] and result["completed"]==[]
