"""Local lab readers, imported only for an explicit live query."""
import json
import os
import subprocess
from contextlib import closing
from urllib.request import build_opener, ProxyHandler, HTTPRedirectHandler
import numpy as np
from ora.cell.errors import CellError
from .drivers.elite import EliteClient
from .drivers.gripper import Gripper

def sample():
    port="/dev/ttyUSB0"
    try:
        if not os.path.samefile("/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0",port):
            raise CellError("Serial adapter changed")
        chk=subprocess.run(["fuser",port],capture_output=True,timeout=3)
        if chk.returncode!=1 or chk.stderr:
            raise CellError("EG busy or occupancy unknown")
        with closing(EliteClient(ip="192.168.1.200",port=8055,timeout=2,allow_arm=False)) as robot:
            robot.connect()
            q=np.deg2rad(robot.joints())
        with closing(Gripper(port,1,timeout=.3,allow_arm=False)) as eg:
            return q,eg.state()
    except Exception as exc:
        raise CellError(f"EC66/EG read failed: {exc}") from exc

class NoRedirect(HTTPRedirectHandler):
    def redirect_request(self,*args,**kwargs):
        return None

def force():
    try:
        client=build_opener(ProxyHandler({}),NoRedirect())
        with client.open("http://127.0.0.1:8765/api/calibration/devices/force",timeout=2) as res:
            return validate(json.loads(res.read(65536)))
    except Exception as exc:
        raise CellError(f"FT unavailable: {exc}") from exc

def validate(s):
    values=np.asarray(s.get("values"),float)
    if (s.get("source")!="192.168.1.11:8010" or s.get("state")!="live" or
        values.shape!=(6,) or not np.isfinite(values).all() or
        not 0<=float(s["age_ms"])<=50 or s.get("error")):
        raise CellError("Stale, invalid or unexpected force source")
    return dict(values=values.tolist(),source=s["source"],age_ms=s["age_ms"],
                units=s.get("units") if s.get("units_confirmed") is True else None)

class Camera:
    def __init__(self,serial,mount):
        import pyrealsense2 as rs
        from ora.cell.occupancy import realsense_busy
        if realsense_busy([serial]):
            raise CellError("Camera occupied")
        self.serial,self.mount=serial,mount
        self.pipe=rs.pipeline()
        self.align=rs.align(rs.stream.color)
        cfg=rs.config()
        cfg.enable_device(serial)
        cfg.enable_stream(rs.stream.color,640,480,rs.format.rgb8,30)
        cfg.enable_stream(rs.stream.depth,640,480,rs.format.z16,30)
        try:
            self.pipe.start(cfg)
        except RuntimeError as e:
            raise CellError(f"Camera unavailable: {e}") from e

    def capture(self):
        from ora.cell.cameras.realsense import MIN_VALID_DEPTH_FRACTION
        if self.pipe is None:
            raise CellError("Closed camera")
        frames=self.align.process(self.pipe.wait_for_frames(3000))
        c,d=frames.get_color_frame(),frames.get_depth_frame()
        if not c or not d:
            raise CellError("Missing aligned RGB-D")
        k=c.profile.as_video_stream_profile().intrinsics
        depth=np.asanyarray(d.get_data()).astype(np.float32)*d.get_units()
        valid=float((depth>0).mean())
        return dict(rgb=np.asanyarray(c.get_data()).copy(),depth=depth,mount=self.mount,
            intrinsic_cv=[[k.fx,0,k.ppx],[0,k.fy,k.ppy],[0,0,1.]],
            source_camera="realsense:"+self.serial,distortion={"model":str(k.model),"coeffs":list(k.coeffs)},
            depth_valid_fraction=valid,depth_pipeline_restarted=False,
            depth_below_floor=valid<MIN_VALID_DEPTH_FRACTION[self.mount])
    def close(self):
        if self.pipe is not None:
            self.pipe.stop()
            self.pipe=None

