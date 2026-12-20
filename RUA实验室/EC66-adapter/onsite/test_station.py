import base64
import json
from types import SimpleNamespace
import cv2
import numpy as np
import pytest
from geometry import DATA
from sim_model import HERE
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


def test_saved_image(tmp_path):
    with np.load(DATA/"validation.npz") as f:
        def encode(im):
            return base64.b64encode(cv2.imencode(".png",im)[1]).decode()
        cam=dict(rgb=encode(f["rgb"][0][:,:,::-1]),depth=encode(f["depth_mm"][0]),
                 serial=str(f["serial"]),K=f["K"].tolist(),distortion=[],low_depth=False)
    report=station.analyze(dict(motion_permitted=False,errors={},cam_high=cam),tmp_path)
    assert (tmp_path/"candidate.png").is_file()
    np.testing.assert_allclose(report["white_candidate"]["uv"],[367,161],atol=3)
    assert set(report["errors"])=={"arm","gripper","force","cam_wrist"}
    assert "rgb" not in report["cam_high"]


def test_reject(tmp_path):
    with pytest.raises(ValueError):
        station.analyze({"motion_permitted":True},tmp_path)


def test_direct_log():
    r=json.loads((HERE/"deepseek_results.json").read_text())
    assert r["provider"]=="DeepSeek direct" and len(r["batches"])==3
    assert len(r["results"])==5 and all(row["passed"] for row in r["results"])
