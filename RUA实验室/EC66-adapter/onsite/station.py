"""Local only by default until invoked explicitly. SSH executes a read-only probe."""
import base64
from datetime import datetime
import json
from pathlib import Path
import subprocess
import sys
import cv2
import numpy as np
from geometry import vision
from sim_model import HERE

SERIALS={"cam_high":"036522071980","cam_wrist":"046122250226"}


def query():
    cmd=["ssh","-T","-o","BatchMode=yes","-o","StrictHostKeyChecking=yes",
         "-o","ConnectTimeout=6","-o","ClearAllForwardings=yes","ubuntu20",
         """bash -c 'set -e; source "$HOME/Andy/RUA/env.sh"; cd "$RUA_ROOT/ORA"; exec python -B -'"""]
    source=(HERE/"station_probe.py").read_text(encoding="utf-8-sig")
    r=subprocess.run(cmd,input=source.encode(),capture_output=True,timeout=90)
    rows=[x for x in r.stdout.splitlines() if x.startswith(b"EC66_REPORT=")]
    if r.returncode or len(rows)!=1:
        raise RuntimeError(r.stderr.decode("utf8","replace")[-550:] or "No unique station response")
    return json.loads(rows[0].split(b"=",1)[1])


def analyze(report,folder):
    if report.get("motion_permitted") is not False:
        raise ValueError("拒绝非只读响应")
    errors=report["errors"]
    for name in ("arm","gripper","force",*SERIALS):
        if name not in report:
            errors.setdefault(name,"未返回数据")
    arm=report.get("arm",{})
    q=np.asarray(arm.get("joints_deg",[]),dtype=float)
    if q.shape!=(6,) or not np.all(np.isfinite(q)) or arm.get("robot_state")!=0 or arm.get("collision_state")!=0:
        errors.setdefault("arm","关节读数异常、未停止或碰撞状态待核实")
    if report.get("gripper",{}).get("fault")!=0:
        errors.setdefault("gripper","夹爪故障或未知")
    if not report.get("force",{}).get("units"):
        errors.setdefault("force","力传感器单位未确认")
    for role,serial in SERIALS.items():
        if role not in report:
            continue
        cam=report[role]
        try:
            def decode(key):
                raw=base64.b64decode(cam.pop(key),validate=True)
                return cv2.imdecode(np.frombuffer(raw,np.uint8),cv2.IMREAD_UNCHANGED)
            bgr,z=decode("rgb"),decode("depth")
            if cam["serial"]!=serial or bgr.shape!=(480,640,3) or z.shape!=(480,640) or z.dtype!=np.uint16:
                raise ValueError("序列号、分辨率或深度格式异常")
            (folder/(role+"_depth_mm.png")).write_bytes(cv2.imencode(".png",z)[1].tobytes())
            (folder/(role+".png")).write_bytes(cv2.imencode(".png",bgr)[1].tobytes())
            if cam["low_depth"]:
                errors[role]="深度有效比例偏低"
            if role=="cam_high":
                if any(cam["distortion"]):
                    raise ValueError("未校正畸变")
                result=vision.localize(bgr[:,:,::-1],z,np.array(cam["K"]),np.eye(4))
                report["white_candidate"]={k:result[k] for k in ("uv","surface_above_table_mm","inner_valid")}
                cv2.drawMarker(bgr,tuple(np.rint(result["uv"]).astype(int)),(0,80,255),cv2.MARKER_CROSS,26,2)
                (folder/"candidate.png").write_bytes(cv2.imencode(".png",bgr)[1].tobytes())
        except Exception as e:
            errors[role]=str(e)[:200]
        finally:
            cam.pop("rgb",None)
            cam.pop("depth",None)
    report["pending"]=["实测夹爪 TCP、相机外参、夹爪开度及接触限制",
                       "控制权与独立停止验证","真机运动后端及现场监督空载测试"]
    (folder/"status.json").write_text(json.dumps(report,ensure_ascii=False,indent=2,allow_nan=False),encoding="utf8")
    return report


if __name__=="__main__":
    print("EC66 只读采集，不使能、不运动、不调用模型。")
    folder=HERE/"station_runs"/datetime.now().strftime("%Y%m%d-%H%M%S")
    folder.mkdir(parents=True,exist_ok=False)
    print(folder)
    try:
        report=analyze(query(),folder)
    except Exception as exc:
        (folder/"error.txt").write_text(str(exc),encoding="utf8")
        print("连接或采集失败，请核对实验室局域网和 Ubuntu 项目环境。",exc)
        sys.exit(1)
    print(json.dumps(report,ensure_ascii=False,indent=2))
    print("已结束采集。未授权运动。候选点不是抓取坐标。")
    sys.exit(2 if report["errors"] else 0)
