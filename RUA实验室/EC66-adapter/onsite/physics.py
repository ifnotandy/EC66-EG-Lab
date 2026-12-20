"""Self-contained dynamics. Never connects to hardware or modifies the cube during a run."""
import numpy as np
import mujoco as mj
from scipy.spatial.transform import Rotation as R
from geometry import seed, solve
from memory_cell import Rejected
from sim_model import HERE

ROT = R.from_euler("xyz",[np.pi,0,np.pi/2]).as_quat().tolist()
XY = [-.366,.107]
STEPS = ("open","approach","descend","close","lift")


class Lab:
    def __init__(self, offset=(0,0), *, model=None, target="cube"):
        m = self.m = model if model is not None else mj.MjModel.from_xml_path(str(HERE/"ec66.xml"))
        self.target = target
        self.block = "block" if target=="cube" else "red_block"
        d = self.d = mj.MjData(m)
        if m.neq or m.nmocap or m.nexclude or m.body(self.target).dofnum[0]!=6:
            raise Rejected("expected independent free body")
        self.q = solve(seed(),[-.30,.16,.35],ROT)
        d.qpos[:6] = self.q
        self.gap = .03
        d.qpos[6:8] = self.gap
        d.qpos[8:10] += offset
        self.tick = 0
        self.capture = None
        self.history = []
        self.phase = "settle"
        mj.mj_forward(m,d)
        self.move(self.q,self.gap,.3)
        self.z0 = d.body(self.target).xpos[2]
        self.pre = None

    def touch(self):
        m,d = self.m,self.d
        forces = np.zeros(2)
        normals = np.zeros((2,3))
        other = False
        for i,c in enumerate(d.contact):
            ids = [m.geom(g).name for g in c.geom]
            if self.block not in ids:
                continue
            pad = ids[1-ids.index(self.block)]
            if pad not in ("pad_a","pad_b"):
                other = True
                continue
            f = np.zeros(6)
            mj.mj_contactForce(m,d,i,f)
            j = int(pad=="pad_b")
            forces[j] += f[0]
            normals[j] += c.frame[:3]*f[0]*(1 if ids[0]=="block" else -1)
        opposite = normals[0]@normals[1] < -.8*np.prod(forces)
        return forces, bool(opposite and not other and min(forces)>.01)

    def move(self,q,gap,duration):
        m,d = self.m,self.d
        n = round(duration/m.opt.timestep)
        for k in range(1,n+1):
            u = k/n
            a = u*u*(3-2*u)
            d.ctrl[:6] = self.q + a*(q-self.q) + d.qfrc_bias[:6]/m.actuator_gainprm[:6,0]
            d.ctrl[6:] = self.gap + a*(gap-self.gap)
            mj.mj_step(m,d)
            self.tick += 1
            if self.capture and self.tick%20==0:
                self.capture(self)
            if self.phase=="hold":
                f,both = self.touch()
                p = d.body(self.target).xpos.copy()
                self.history.append((p[2],both,f,p-d.site("tcp").xpos,d.body(self.target).xquat.copy()))
        self.q, self.gap = q,gap

    def step(self,tool,xy=XY):
        self.phase = tool
        if tool in ("open","close"):
            self.move(self.q,.038 if tool=="open" else .008,.45)
        else:
            z = {"approach":.318,"descend":.218,"lift":.328}[tool]
            target = solve(self.q,[*xy,z],ROT)
            if tool=="lift":
                self.pre = (self.d.body(self.target).xpos[2], self.d.site("tcp").xpos[2])
            self.move(target,self.gap,1.2)
        self.move(self.q,self.gap,.24)
        if tool=="lift":
            self.phase="hold"
            self.move(self.q,self.gap,1.)
            self.hold_tcp_z = float(self.d.site("tcp").xpos[2])

    def verdict(self):
        if len(self.history)!=500:
            return {"success":False,"reason":"incomplete"}
        heights,both,forces,rel,quat = map(np.asarray,zip(*self.history))
        drift = np.linalg.norm(rel-rel[0],axis=1).max()
        angle = np.degrees(2*np.arccos(np.clip(abs(quat@quat[0]),0,1))).max()
        err = abs((heights[-1]-self.pre[0])-(self.hold_tcp_z-self.pre[1]))
        lift = heights.min()-self.z0
        return dict(success=bool(lift>=.1 and both.all() and drift<.005 and angle<5 and err<.01),
                    lift_mm=round(float(lift*1000),2), contact_steps=int(both.sum()),
                    min_pad_N=forces.min(axis=0).round(3).tolist(),
                    drift_mm=round(float(drift*1000),3),rotation_deg=round(float(angle),3),
                    tracking_error_mm=round(float(err*1000),3))


if __name__=="__main__":
    lab=Lab()
    print("initial contacts",lab.d.ncon)
    for tool in STEPS:
        lab.step(tool)
        print(tool,lab.d.site("tcp").xpos,lab.d.body("cube").xpos,lab.touch())
    print(lab.verdict())
