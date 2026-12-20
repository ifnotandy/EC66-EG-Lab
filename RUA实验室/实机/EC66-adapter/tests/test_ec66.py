from pathlib import Path
import numpy as np
import pytest
from ora.cell.config import load,check_against
from ora.cell.adapter import load_adapter
from ora.cell.errors import CellError
from ora.environment.backends.ec66.cell_adapter import reading
from ora.environment.backends.ec66.live import validate
from dataclasses import replace

def test_replay():
    c=load()
    a=load_adapter(c)
    assert a.replay and not check_against(c,a)
    r=a.open_reader({})
    f=a.frame()
    assert f["position"]==952 and f["index"]==122
    assert all(v.shape==(480,640,3) for v in f["rgb"].values())
    arm=r.read()["arm"]
    assert arm.gripper_opening is None and arm.gripper_raw==952
    np.testing.assert_allclose(arm.q,f["q_rad"])
    assert len(a.force()["values"])==6
    r.close()
    with pytest.raises(CellError): r.read()
    a.seek(60,999999)
    with pytest.raises(CellError): a.frame()

def test_mode():
    c=load()
    live=load_adapter(load(c.path.with_name("readonly.yaml")))
    assert not live.replay
    for a in (live,load_adapter(c)):
        for verb in (a.take_over,a.disable_all,a.kinematics,a.calibrate_grippers,
                     a.calibration_offsets,a.camera_driver.reset,a.bus.receivers):
            with pytest.raises(CellError): verb()
    with pytest.raises(CellError): load_adapter(replace(c,cameras={}))
    with pytest.raises(CellError): load_adapter(replace(c,operator_present_required=False))

def test_force():
    d=dict(values=[1]*6,state="live",age_ms=5,source="192.168.1.11:8010")
    assert validate(d)["units"] is None
    for change in [dict(age_ms=51),dict(values=[0]*5),dict(state="stale"),dict(source="unknown"),dict(values=[np.nan]*6)]:
        with pytest.raises(CellError): validate({**d,**change})

def test_range():
    arm=reading(np.zeros(6),1007,{"arm":[0,1000]})["arm"]
    assert arm.gripper_opening is None and arm.gripper_raw==1007
    assert reading(np.zeros(6),500,{"arm":[0,1000]})["arm"].gripper_opening==.5
    with pytest.raises(CellError): reading(np.zeros(5),0,{})

def test_all_episodes():
    a=load_adapter(load())
    for i in range(61):
        a.seek(i,0)
        assert a.open_reader({}).read()["arm"].q.shape==(6,)
        assert len(a.frame()["rgb"])==2
def test_live_double(monkeypatch):
    from ora.environment.backends.ec66 import live
    a=load_adapter(load(load().path.with_name("readonly.yaml")))
    monkeypatch.setattr(live,"sample",lambda:(np.zeros(6),dict(position=712,fault=3)))
    arm=a.open_reader({}).read()["arm"]
    assert arm.gripper_raw==712 and arm.faults=={"eg":"3"}
    with pytest.raises(CellError):a.frame()
    with pytest.raises(CellError):a.camera_driver.open("cam_high","wrong","fixed_world")

def test_camera_contract():
    from types import SimpleNamespace as NS
    from ora.environment.backends.ec66.live import Camera
    k=NS(fx=500,fy=501,ppx=320,ppy=240,model="test",coeffs=[0]*5)
    color=NS(get_data=lambda:np.zeros((2,2,3),np.uint8),profile=NS(as_video_stream_profile=lambda:NS(intrinsics=k)))
    depth=NS(get_data=lambda:np.full((2,2),500,np.uint16),get_units=lambda:.001)
    frames=NS(get_color_frame=lambda:color,get_depth_frame=lambda:depth)
    c=Camera.__new__(Camera)
    c.pipe=NS(wait_for_frames=lambda timeout:frames,stop=lambda:None)
    c.align=NS(process=lambda x:x)
    c.serial="test"
    c.mount="fixed_world"
    result=c.capture()
    assert np.allclose(result["depth"],.5) and result["distortion"]["coeffs"]==[0]*5
    c.close()
    with pytest.raises(CellError):c.capture()
