"""Offline replay. No network, device SDK, or actuator calls."""
import argparse, csv, json
from pathlib import Path
import h5py
import numpy as np
from PIL import Image, ImageDraw

root=Path.home()/"下载/ljk/control_robot/save/1215_T_Cube"
def inspect(path, preview=False):
    with h5py.File(path,"r") as f:
        t=f["elite_arm/timestamp"][:]
        a=f["elite_arm/action"][:,-1]
        g=f["gripper/position"][:]
        gt=f["gripper/timestamp"][:]
        ft=f["force_torque/packet_timestamp"][:]
        w=f["force_torque/compensated"][:]
        xyz=f["elite_arm/eef"][:,:3]
        armed=False
        events=[]
        for i,v in enumerate(a):
            if v>=.8:
                armed=True
            if not armed or v>.2:
                continue
            armed=False
            end=next((j for j in range(i+1,len(t)) if a[j]>=.8),len(t))
            pre=max(0,int(np.searchsorted(t,t[i]-1000000000)))
            after=min(end-1,int(np.searchsorted(t,t[i]+1000000000)))
            idx=np.arange(pre,after+1)
            fresh=idx[(gt[idx]<=t[idx]) & (gt[idx]>=t[i]) & (g[idx]<=g[pre]-50)]
            valid=idx[(ft[idx]<=t[idx]) & ((t[idx]-ft[idx])<=50000000)]
            mag=np.linalg.norm(w[valid,:3],axis=1)
            e=dict(episode=int(path.stem),event=len(events)+1,pre=pre,close=i,post=after,
                time_s=round((int(t[i])-int(t[0]))/1e9,3),target=float(v),
                grip_pre=int(g[pre]),grip_close=int(g[i]),grip_post=int(g[after]),
                grip_age_ms=round((int(t[i])-int(gt[i]))/1e6,2),
                first_fresh_change_ms=round((int(t[fresh[0]])-int(t[i]))/1e6,2) if fresh.size else None,
                force_peak_N=round(float(mag.max()),4) if len(mag) else None,
                force_used=len(valid),window_frames=len(idx),
                dz_mm=round(float(xyz[after,2]-xyz[i,2])*1000,2))
            for cam in ("cam_high","cam_wrist"):
                e[cam+"_age_ms"]=round((int(t[i])-int(f[cam+"/timestamp"][i]))/1e6,2)
            events.append(e)
            if preview:
                canvas=Image.new("RGB",(1200,684),"#102335")
                draw=ImageDraw.Draw(canvas)
                for col,k in enumerate([pre,i,after]):
                    x=col*400
                    draw.text((x+6,7),f"Episode {path.stem}  frame {k}  {(int(t[k])-int(t[i]))/1e9:+.2f}s",fill="white")
                    for row,cam in enumerate(("cam_high","cam_wrist")):
                        canvas.paste(Image.fromarray(f[cam+"/color"][k]).resize((398,299)),(x,28+row*300))
                    draw.text((x+6,636),f"command {a[k]:.3f}   feedback {g[k]}   age {(int(t[k])-int(gt[k]))/1e6:.1f} ms",fill="white")
                    draw.text((x+6,656),f"Fxyz {w[k,:3].round(2)} N   z {xyz[k,2]*1000:.1f} mm",fill="white")
                canvas.save(Path(__file__).parent/f"episode_{path.stem}_{len(events)}.jpg",quality=90)
        return events

if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--preview",type=int)
    args=p.parse_args()
    if args.preview is not None:
        print(json.dumps(inspect(root/f"{args.preview}.hdf5",True),indent=2))
    else:
        paths=sorted(root.glob("*.hdf5"),key=lambda x:int(x.stem))
        rows=[e for path in paths for e in inspect(path)]
        if not rows:raise SystemExit("No closing events")
        with (Path(__file__).parent/"events.csv").open("w",newline="") as out:
            writer=csv.DictWriter(out,fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)
        print(len(paths),len(rows),len(set(e["episode"] for e in rows)))
