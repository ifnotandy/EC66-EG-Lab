"""One short burst on cam_high. No robot/serial commands. Save only the tabletop view."""
import json,time,datetime,os
from pathlib import Path
from contextlib import closing
import numpy as np
from ora.cell.config import load
from ora.cell.adapter import load_adapter
ROOT=Path(__file__).resolve().parent
def run(name="burst"):
    os.umask(0o077)
    a=load_adapter(load(Path(os.environ['RUA_ROOT'])/'ec66_adapter/configs/readonly.yaml'))
    assert not a.replay
    c=a.config.cameras['cam_high']
    path=ROOT/(name+'.npz')
    if path.exists(): raise SystemExit('Burst already exists; do not overwrite')
    frames=[]; depth=[]; times=[]
    with closing(a.camera_driver.open(c.role,c.serial,c.mount)) as camera:
        for j in range(45):
            x=camera.capture()
            if j>=15 and j%2:
                frames.append(x['rgb'].copy())
                depth.append(np.rint(x['depth']*1000).astype(np.uint16))
                times.append(time.time_ns())
    assert len(frames)==15
    cal=Path.home()/'下载/ljk/Calibration/1213_d435i_view_you_calibration/eye_to_hand_result.json'
    info=json.loads(cal.read_text())
    if info['configuration']['camera_serial']!=c.serial or any(x['distortion']['coeffs']):
        raise ValueError('Camera mismatch or nonzero distortion')
    np.savez_compressed(path,rgb=frames,depth_mm=depth,host_ns=times,K=x['intrinsic_cv'],
        serial=c.serial,base_from_camera=info['base_to_camera_matrix'])
    print(len(frames),datetime.datetime.fromtimestamp(times[0]*1e-9).astimezone(),(times[-1]-times[0])/1e9,cal.parent.name)
if __name__=='__main__':
    import argparse
    parser=argparse.ArgumentParser()
    parser.add_argument('--name',choices=['burst','validation'],default='burst')
    run(parser.parse_args().name)

