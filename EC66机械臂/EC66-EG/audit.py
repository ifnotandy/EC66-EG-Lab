"""Read existing lab recordings only. No device SDK or actuator access."""
from pathlib import Path
import json, sys
import h5py
import numpy as np

root = Path.home() / "下载/ljk/control_robot"
data = root / "save/1215_T_Cube"
streams = ["gripper/timestamp", "force_torque/packet_timestamp", "cam_high/timestamp", "cam_wrist/timestamp"]
values = ["elite_arm/joint","elite_arm/eef","gripper/position","gripper/opening","force_torque/raw","force_torque/compensated","elite_arm/action"]
def replay(path, i):
    with h5py.File(path,"r") as f:
        t = int(f["elite_arm/timestamp"][i])
        return dict(frame=i,unix_ns=t,values={k:f[k][i].tolist() for k in values},
                    age_ms={s:(t-int(f[s][i]))/1e6 for s in streams},
                    rgb_shapes={s:f[s+"/color"][i].shape for s in ("cam_high","cam_wrist")})
def audit():
    sessions, rows, ages, positions, joints, xyz = {}, [], {s:[] for s in streams}, [], [], []
    for path in sorted(data.glob("*.hdf5"), key=lambda p:int(p.stem)):
        with h5py.File(path,"r") as f:
            m=json.loads(f.attrs["metadata_json"])
            a=m["args"]
            run=a["run_id"]
            if run not in sessions:
                info={k:m.get(k) for k in ("state_source","eef_source","tool_xyz_m","sample_hz","joint_unit","command_joint_unit","pose_unit","pose_columns","wrench_unit","timestamp_unit","cameras","action_columns")}
                info["config"]={k:a.get(k) for k in ("ip","gripper_port","camera","config","tool_xyz_mm")}
                summary=root/"runs"/run/"summary.json"
                if summary.exists():
                    log=json.loads(summary.read_text())
                    info["gripper_log"]=log.get("gripper")
                    info["gripper_start"]=log.get("gripper_start")
                sessions[run]=info
            t=f["elite_arm/timestamp"][:]
            if not np.all(np.diff(t)>0): raise ValueError(path)
            for name in streams+values+["cam_high/color","cam_wrist/color"]:
                if len(f[name])!=len(t): raise ValueError((path,name))
            for name in values:
                if not np.isfinite(f[name][:]).all():raise ValueError((path,name))
            for s in streams: ages[s].append((t-f[s][:])/1e6)
            p=f["gripper/position"][:]
            positions.append(p)
            joints.append(f["elite_arm/joint"][:])
            xyz.append(f["elite_arm/eef"][:,:3])
            rows.append(dict(file=path.name,run=run,n=len(t),seconds=round((t[-1]-t[0])/1e9,3),
                position=[int(p.min()),int(p.max())],repeated_feedback=int((np.diff(f["gripper/timestamp"][:])==0).sum()),
                queue_drops=int(f.attrs.get("queue_drops",-1)),missed_ticks=int(f.attrs.get("missed_ticks",-1))))
    def bounds(items):
        v=np.concatenate(items)
        return [v.min(axis=0).tolist(),v.max(axis=0).tolist()]
    p=np.concatenate(positions)
    return dict(files=len(rows),frames=len(p),position=bounds(positions),outside_nominal=int(((p<0)|(p>1000)).sum()),
        historical_joint_rad=bounds(joints),historical_xyz_m=bounds(xyz),
        age_ms_p0_p50_p95_p100={s:np.percentile(np.concatenate(x),[0,50,95,100]).round(3).tolist() for s,x in ages.items()},
        sessions=sessions,episodes=rows)
if __name__=="__main__":
    print(json.dumps(replay(data/(str(int(sys.argv[1]))+".hdf5"),int(sys.argv[2])) if len(sys.argv)==3 else audit(),indent=2,allow_nan=False))
