"""Batch host for bounded online decisions or replay. Never loads a hardware adapter."""
import json
import tempfile
from pathlib import Path
import numpy as np
from ora.orchestrator.episode.action_executor import execute_runtime_action
from ora.environment.base import validate_environment_session
from sim_session import Session,STEPS,Rejected
from scene_pair import create,detect
from pi_runtime import Pi
from sim_model import HERE
import uuid

CASES=[("white",False,"hold"),("white",True,"return"),("red",False,"return"),
       ("red",True,"hold"),("blue",False,"hold")]
RULES="""MuJoCo simulation only. For each id respond with exactly one tool and object.
Output a JSON array only. Each item is {"id":number,"tool":string,"object":string or null}.
grasp selects a visible ID and clamps it. If absent abort with null. After grasp, lift the selected ID
only if both pad forces are positive and the gap is consistent with a 40 mm block.
After lifting, use finish for a stable hold or replace to lower and release the same block for return.
Hold means grasp then lift then finish. Return means grasp then lift then replace.
A selected ID must be kept after grasp. Use strings for object IDs. Color is the requested color.
Use abort with null on inconsistency or if no matching color. Never emit coordinates or code."""


class Task(Session):
    steps=STEPS+("lower","release","retreat")

    def __init__(self,folder,index,case):
        self.index=index
        self.color,swap,self.goal=case
        self.folder=folder
        self.lab=create(swap,"red" if self.color=="red" else "cube")
        self.uid=uuid.uuid4().hex
        self.reason=self.bound=self.camera=self.xy=self.chosen=None
        self.done=[]
        self.objects={}
        self.start_xyz={name:self.lab.d.body(name).xpos.copy() for name in ("cube","red")}
        self.receipts=[]

    def initial(self):
        self.start()
        self.camera.update_scene(self.lab.d,camera="eye")
        self.objects=detect(self.camera.render(),self.lab)
        return self.public()

    def public(self):
        return dict(id=self.index,color=self.color,goal=self.goal,visible=self.objects,
                    selected=self.chosen,completed=self.done.copy(),
                    gap_mm=round(float(self.lab.d.qpos[6:8].sum()*1000),2),
                    pad_N=self.lab.touch()[0].round(2).tolist(),
                    tcp_z_mm=round(float(self.lab.d.site("tcp").xpos[2]*1000),2))

    def apply(self,call):
        name,obj=call["tool"],call["object"]
        if self.reason:
            raise Rejected("terminal session")
        if name=="lift" and not 35<=self.public()["gap_mm"]<=45:
            raise Rejected("unexpected gap")
        if name=="abort" and obj is None:
            self.abort("agent")
            return self.public()
        if type(obj)!=str or obj not in self.objects:
            raise Rejected("unknown object")
        if name=="grasp" and not self.done:
            self.chosen=obj
            self.lab.target="red" if self.objects[obj]["color"]=="red" else "cube"
            self.lab.block="red_block" if self.lab.target=="red" else "block"
            self.lab.z0=self.start_xyz[self.lab.target][2]
            self.xy=list(self.objects[obj]["xy_m"])
            count=4
        elif obj!=self.chosen:
            raise Rejected("changed selection")
        elif name=="lift" and len(self.done)==4 and min(self.lab.touch()[0])>.01:
            count=1
        elif name=="replace" and len(self.done)==5:
            count=3
        elif name=="finish" and len(self.done)==5:
            self.reason="finished"
            return self.public()
        else:
            raise Rejected("invalid phase or contact")
        for _ in range(count):
            self.observe(self.folder/"observations")
            cmd=self.envelope(self.steps[len(self.done)])
            self.receipts.append(execute_runtime_action(self,cmd))
        return self.public()

    def score(self):
        result=self.persist_official_verdict()
        other="red" if self.lab.target=="cube" else "cube"
        pos=lambda n:self.lab.d.body(n).xpos
        delta=lambda n:float(np.linalg.norm(pos(n)-self.start_xyz[n])*1000)
        absent=self.color=="blue"
        success=(self.reason=="aborted" and not self.done) if absent else (
            self.reason=="finished" and result["physics"]["success"]
            and self.objects[self.chosen]["color"]==self.color and delta(other)<2 and
            ((self.goal=="hold" and len(self.done)==5) or
             (self.goal=="return" and len(self.done)==8 and delta(self.lab.target)<5
              and max(self.lab.touch()[0])<.01 and np.linalg.norm(self.lab.d.qvel[-12:])<.05)))
        return dict(id=self.index,passed=bool(success),target=self.color,goal=self.goal,
                    selected=self.chosen,other_shift_mm=round(delta(other),3),
                    final_distance_mm=round(delta(self.lab.target),3),
                    actions=len(self.receipts),**result)


def run(provider,capture=None):
    tasks=[]
    rounds=[]
    with tempfile.TemporaryDirectory() as tmp,Pi() as pi:
        try:
            for i,case in enumerate(CASES,1):
                task=validate_environment_session(Task(Path(tmp)/str(i),i,case))
                tasks.append(task)
                task.initial()
                if capture and i==3:
                    task.lab.capture=capture
            for turn in range(3):
                active=[t for t in tasks if not t.is_terminal]
                if not active:
                    break
                observations=[t.public() for t in active]
                actions=provider(turn,observations)
                if not isinstance(actions,list) or len(actions)!=len(active):
                    raise Rejected("incomplete decisions")
                if any(not isinstance(a,dict) or set(a)!={"id","tool","object"} or
                       type(a["id"])!=int or a["tool"] not in ("abort","finish","lift","grasp","replace")
                       for a in actions):
                    raise Rejected("unexpected schema")
                if sorted(a["id"] for a in actions)!=[t.index for t in active]:
                    raise Rejected("wrong task ids")
                row=dict(observations=observations,decisions=actions,receipts=[])
                for task,obs in zip(active,observations):
                    action=next(a for a in actions if a["id"]==task.index)
                    row["receipts"].append(pi.act(obs,action,task.apply))
                rounds.append(row)
            for t in tasks:
                if not t.is_terminal:
                    t.abort("budget")
            return dict(rounds=rounds,results=[t.score() for t in tasks])
        finally:
            for t in tasks:
                t.close()


def replay(turn,obs):
    row=json.loads((HERE/"decisions.json").read_text(encoding="utf8"))["rounds"][turn]
    if row["observations"]!=obs:
        raise Rejected("replay observation mismatch")
    return row["decisions"]


if __name__=="__main__":
    print(json.dumps(run(replay)["results"],indent=2))
