import base64
import json
from types import SimpleNamespace
import cv2
import numpy as np
import pytest
import station


def test_probe_transport(monkeypatch):
    def fake(cmd,**kwargs):
        assert "ubuntu20" in cmd and "StrictHostKeyChecking=yes" in cmd
        src=kwargs["input"].decode()
        compile(src,"station_probe.py","exec")
        assert src.count("allow_arm=False")==2
        assert not any(x in src for x in (".arm(", ".stop(", ".tt_put(", "DEEPSEEK", ".take_over("))
        return SimpleNamespace(returncode=0,stdout=b'EC66_REPORT={"motion_permitted":false}\n')
    monkeypatch.setattr(station.subprocess,"run",fake)
    assert station.query()["motion_permitted"] is False


def test_raw_images(tmp_path):
    def encode(im):
        return base64.b64encode(cv2.imencode(".png",im)[1]).decode()
    cam=dict(rgb=encode(np.zeros((480,640,3),np.uint8)),depth=encode(np.ones((480,640),np.uint16)*600),
             serial=station.SERIALS["cam_high"],low_depth=False)
    report=station.analyze(dict(motion_permitted=False,errors={},cam_high=cam),tmp_path)
    assert (tmp_path/"cam_high.png").is_file() and (tmp_path/"cam_high_depth_mm.png").is_file()
    assert "white_candidate" not in report and not (tmp_path/"candidate.png").exists()
    assert set(report["errors"])=={"arm","gripper","force","cam_wrist"}
    assert "rgb" not in report["cam_high"]


def test_reject(tmp_path):
    with pytest.raises(ValueError):
        station.analyze({"motion_permitted":True},tmp_path)
