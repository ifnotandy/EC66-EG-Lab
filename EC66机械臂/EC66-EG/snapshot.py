"""Manual snapshot on the original EC66 station only. No motion or configuration."""
from pathlib import Path
import datetime, json, os, subprocess, sys
sys.path.insert(0,str(Path.home()/"下载/ljk/control_robot"))
from zwt_ec66.gripper import Gripper
from zwt_ec66.elite import EliteClient

def snapshot():
    out={"time":datetime.datetime.now().astimezone().isoformat()}
    port="/dev/ttyUSB0"
    try:
        name="/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0"
        if not os.path.samefile(name,port):raise RuntimeError("adapter changed")
        check=subprocess.run(["fuser",port],capture_output=True,timeout=3)
        if check.returncode!=1 or check.stderr:raise RuntimeError("busy or cannot check")
        g=Gripper(port,1,timeout=.3,allow_arm=False)
        try:
            out["position"]=g.position()
            out["gripper"]=g.state()
        finally:g.close()
    except Exception as e:out["gripper_error"]=str(e)
    robot=EliteClient(ip="192.168.1.200",port=8055,timeout=2,allow_arm=False)
    try:
        robot.connect()
        for name in ["robot_state","robot_mode","servo_status","motor_status","collision_state","tt_state","joints","flange_pose","robot_pose"]:
            out[name]=getattr(robot,name)()
    except Exception as e:out["controller_error"]=str(e)
    finally:robot.close()
    return out

if __name__=="__main__":
    print(json.dumps(snapshot(),ensure_ascii=False,indent=2))
