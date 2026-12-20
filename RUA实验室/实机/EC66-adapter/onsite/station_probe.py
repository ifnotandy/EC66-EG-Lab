"""Sent on stdin to Ubuntu. No motion, resets, persistent files or model credentials."""
import base64
from contextlib import closing
from datetime import datetime,timezone
import json
import os
from pathlib import Path
import subprocess
import time
import numpy as np
import cv2
from ora.cell.adapter import load_adapter
from ora.cell.config import load
from ora.environment.backends.ec66.drivers.elite import EliteClient
from ora.environment.backends.ec66.drivers.gripper import Gripper

def arm():
    with closing(EliteClient(ip="192.168.1.200",port=8055,timeout=2,allow_arm=False)) as client:
        client.connect()
        return client.snapshot()


def gripper():
    port="/dev/ttyUSB0"
    if not os.path.samefile(port,"/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0"):
        raise RuntimeError("serial adapter changed")
    chk=subprocess.run(["fuser",port],capture_output=True,timeout=3)
    if chk.returncode!=1 or chk.stderr or chk.stdout:
        raise RuntimeError("port occupied or uncertain")
    with closing(Gripper(port,1,timeout=.3,allow_arm=False)) as eg:
        return eg.state()


def camera(adapter,role):
    cfg=adapter.config.cameras[role]
    with closing(adapter.camera_driver.open(cfg.role,cfg.serial,cfg.mount)) as cam:
        for _ in range(16):
            frame=cam.capture()
        if frame["source_camera"]!="realsense:"+cfg.serial:
            raise RuntimeError("camera mismatch")
        def png(array):
            return base64.b64encode(cv2.imencode(".png",array)[1]).decode("ascii")
        return dict(serial=cfg.serial,rgb=png(frame["rgb"][:,:,::-1]),
                    depth=png(np.rint(frame["depth"]*1000).astype(np.uint16)),
                    fraction=frame["depth_valid_fraction"],low_depth=bool(frame["depth_below_floor"]),
                    K=frame["intrinsic_cv"],distortion=frame["distortion"]["coeffs"])


def main():
    c=load(Path(os.environ["RUA_ROOT"])/"ec66_adapter/configs/readonly.yaml")
    a=load_adapter(c)
    if a.replay or c.cell_id!="andy-ec66-readonly" or not c.operator_present_required:
        raise RuntimeError("wrong cell")
    out=dict(time=datetime.now(timezone.utc).isoformat(),motion_permitted=False,errors={})
    for name,read in [("arm",arm),("gripper",gripper),("force",a.force),
                      ("cam_high",lambda:camera(a,"cam_high")),("cam_wrist",lambda:camera(a,"cam_wrist"))]:
        try:
            row=read()
            if not isinstance(row,dict):
                raise TypeError("reader did not return an object")
            row=dict(row,captured_ns=time.time_ns())
            json.dumps(row,allow_nan=False)
            out[name]=row
        except Exception as exc:
            out["errors"][name]=str(exc)[:240]
    print("EC66_REPORT="+json.dumps(out,allow_nan=False))

if __name__=="__main__":
    main()
