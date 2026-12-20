"""Render an archived episode. Never open a live device."""
from ora.cell.config import load
from ora.cell.adapter import load_adapter
from ora.cell.errors import CellError
from PIL import Image,ImageDraw,ImageFont
import subprocess,h5py,numpy as np
from pathlib import Path
a=load_adapter(load())
if not a.replay:raise CellError("Replay config required")
dest=Path(__file__).resolve().parent.parent/"experiments"/"episode60"
dest.mkdir(exist_ok=True)
font="/usr/share/fonts/opentype/noto/NotoSerifCJK-Bold.ttc"
fonts={n:ImageFont.truetype(font,n,index=2) for n in (16,20,24)}
with h5py.File(a.config.sim_state/"60.hdf5") as f:
    n=len(f["elite_arm/timestamp"])
    fps=float(__import__("json").loads(f.attrs["metadata_json"])["sample_hz"])
r=a.open_reader({})
def frame(i):
    a.seek(60,i)
    f=a.frame()
    joint=r.read()["arm"]
    assert np.allclose(joint.q,f["q_rad"]) and joint.gripper_raw==f["position"]
    return f
values=[]; times=[]
for i in range(n):
    a.seek(60,i)
    f=a.frame(False)
    times.append(f["unix_ns"])
    values.append([f["position"],f["eef_m_xyzw"][2]*1000,np.linalg.norm(f["force"]["values"][:3])])
values=np.array(values)
base=Image.new("RGB",(1280,720),"#101923")
d=ImageDraw.Draw(base)
white="#eff6ff"
def label(d,x,y,t,n=20,c=white):d.text((x,y),t,font=fonts[n],fill=c)
label(d,20,9,"EC66  /  EG     真实示教回放     60",24)
label(d,475,14,"全局  D435i",20)
label(d,660,14,"腕部  D455",20)
label(d,988,14,"历史记录 · 非实时控制",20,"#ffc889")
labels=["夹爪反馈  /  原始值","末端 Z  /  mm","补偿合力  /  N"]
colors=["#52dbc2","#83b9ff","#ffc889"]
points=[]
for j in range(3):
    x=20+425*j
    label(d,x,550,labels[j],16,colors[j])
    v=values[:,j]
    line=[(x+int(385*k/(n-1)),round(674-75*(z-v.min())/max(np.ptp(v),.001))) for k,z in enumerate(v)]
    points.append(line)
    d.line(line,fill="#536273",width=2)
proc=subprocess.Popen(["ffmpeg","-loglevel","error","-y","-f","rawvideo","-pix_fmt","rgb24","-s","1280x720","-r",str(fps),"-i","-","-c:v","libx264","-threads","2","-preset","veryfast","-crf","20","-pix_fmt","yuv420p","-movflags","+faststart",str(dest/"EC66-replay.mp4")],stdin=subprocess.PIPE)
try:
    for i in range(n):
        f=frame(i)
        im=base.copy()
        for j,role in enumerate(("cam_high","cam_wrist")):
            im.paste(Image.fromarray(f["rgb"][role]),(640*j,56))
        d=ImageDraw.Draw(im)
        for j,line in enumerate(points):
            x,y=line[i]
            label(d,270+425*j,543,format(values[i,j],[".0f",".1f",".2f"][j]),24)
            if i:d.line(line[:i+1],fill=colors[j],width=3)
            d.ellipse((x-5,y-5,x+5,y+5),fill=colors[j])
        label(d,20,685,f"Frame {i:03d}    /    {(times[i]-times[0])/1e9:05.2f} s",16)
        label(d,826,685,"按记录帧回放    |    各传感器异步采样",16)
        if i==210: im.save(dest/"preview.jpg",quality=92)
        proc.stdin.write(im.tobytes())
finally:
    proc.stdin.close()
    r.close()
    if proc.wait():raise RuntimeError("video encoding failed")
print(n,fps,values[:,0].min(),values[:,0].max(),values[210,1]-values[122,1])
