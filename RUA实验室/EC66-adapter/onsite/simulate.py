"""Render and verify the local simulated experiment."""
import cv2
import numpy as np
import imageio_ffmpeg as ff
import mujoco as mj
import json
from sim_model import HERE
from sim_session import episode
from physics import Lab, STEPS, XY

class Video:
    def __init__(self, name='grasp', still='lift'):
        self.name, self.still = name,still
        self.r = self.writer = None
        self.n = 0

    def __call__(self, lab):
        if self.r is None:
            self.r=mj.Renderer(lab.m,height=400,width=600)
            self.writer=ff.write_frames(str(HERE/(self.name+".mp4")),(1200,512),fps=25,
                                        codec="libx264",quality=8,macro_block_size=1)
            self.writer.send(None)
        img=np.full((512,1200,3),[13,25,39],dtype=np.uint8)
        for i,cam in enumerate(("wide","near")):
            self.r.update_scene(lab.d,camera=cam)
            img[56:456,i*600:i*600+600] = self.r.render()
        img[56:456,598:602]=[13,25,39]
        def label(x,y,s,size=.56,color=(225,240,246)):
            cv2.putText(img,s,(x,y),cv2.FONT_HERSHEY_SIMPLEX,size,color,1,cv2.LINE_AA)
        mint=(85,221,195)
        label(22,35,"EC66    /    MUJOCO",.67,mint)
        label(355,35,"01    WORKCELL" if lab.target=="cube" else "PICK RED / RETURN")
        label(625,35,"02    FINGER CONTACT")
        label(960,35,"SIM   %5.2f s"%lab.d.time,.56,mint)
        label(23,491,lab.phase.upper(),.68,mint)
        label(317,491,"LIFT   %5.1f mm"%((lab.d.body(lab.target).xpos[2]-lab.z0)*1000))
        f,_=lab.touch()
        label(625,491,"PAD A   %5.1f N"%f[0])
        label(932,491,"PAD B   %5.1f N"%f[1])
        self.writer.send(img)
        self.n+=1
        if self.n==151:
            (HERE/(self.still+".jpg")).write_bytes(cv2.imencode(".jpg",img[:,:,::-1])[1].tobytes())

    def close(self):
        if self.writer:
            self.writer.close()
        if self.r:
            self.r.close()


def negative(kind):
    lab=Lab()
    for step in STEPS:
        if kind=="no_close" and step=="close":
            continue
        lab.step(step,[XY[0]+.085,XY[1]] if kind=="miss" else XY)
    return lab.verdict()


def benchmark():
    trials=[]
    for offset in [(0,0),*np.random.default_rng(66).uniform(-.025,.025,(9,2))]:
        result=episode(offset)
        err=np.linalg.norm(np.array(result["detected_xy"])-XY-offset)
        trials.append(dict(offset_mm=(np.array(offset)*1000).round(3).tolist(),
                           error_mm=round(float(err*1000),3),**result["physics"]))
    report=dict(provider="rule_policy",mujoco=mj.__version__,seed=66,
                passed=sum(r["success"] for r in trials),trials=trials,
                controls={k:negative(k) for k in ("no_close","miss")})
    (HERE/"benchmark.json").write_text(json.dumps(report,indent=2),encoding="utf8")
    print(report["passed"],report["controls"])


if __name__=="__main__":
    import sys
    if "--benchmark" in sys.argv:
        benchmark()
    else:
        video=Video()
        try:
            print(episode(capture=video))
        finally:
            video.close()

