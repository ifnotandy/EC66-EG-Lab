"""Image-first policy. Only an in-process MuJoCo scene is available."""
import base64
import getpass
import json
import os
import cv2
import httpx
import numpy as np
import mujoco as mj
from ik import solve
from physics import ROT,Rejected
from scene_pair import create
from sim_model import HERE

MODEL="deepseek-flash"
PROMPT="""你操控纯仿真双指夹爪。根据两张最新画面和传感器自主决定下一次动作。
第一张为俯视相机，第二张为侧视。第一张像素坐标用左上(0,0)到右下(1000,1000)归一化。
桌面为0mm高度。方块边长40mm。TCP为指垫夹持中心，指尖比它低10mm，夹爪竖直向下。
每轮只输出一个JSON对象，不要输出计划列表。可用命令为
{"tool":"point","u":数值,"v":数值,"height":数值} 由你选第一张图的像素，读取该像素表面深度得到水平位置，移动TCP到该处指定离桌高度mm。若被遮挡，请注意深度可能是夹爪自身。
{"tool":"shift","dx":数值,"dy":数值,"dz":数值} 以mm相对移动，+z向上，+x约向画面上，+y约向左。
{"tool":"grip","gap":数值} 设置双指内侧目标间距0到80mm，接触物体时实际间距可能更大。
{"tool":"finish"} 宣告任务已完成，或 {"tool":"abort"} 无法完成时停止。
每轮根据图像和反馈判断，最多9轮。目标是把红色方块从初始位置向上移动至少100mm并保持，不要动其他物体。height_mm是指垫中心离桌的绝对高度，不能当作物体抬升量。contact_delta_z_mm 是双指持续接触之后的末端高度变化，允许留余量。"""


def view(renderer,lab):
    images=[]
    for cam in ("eye","near"):
        renderer.update_scene(lab.d,camera=cam)
        rgb=renderer.render()
        images.append(cv2.imencode(".png",rgb[:,:,::-1])[1].tobytes())
        if cam=="eye":
            renderer.enable_depth_rendering()
            try:
                depth=renderer.render().copy()
            finally:
                renderer.disable_depth_rendering()
    return images,depth


def request(images,state):
    blocks=[dict(type="text",text=json.dumps(state,allow_nan=False))]
    for data in images:
        url="data:image/png;base64,"+base64.b64encode(data).decode("ascii")
        blocks.append(dict(type="image_url",image_url={"url":url}))
    return dict(model=MODEL,thinking={"type":"disabled"},max_tokens=200,
                response_format={"type":"json_object"},
                messages=[dict(role="system",content=PROMPT),dict(role="user",content=blocks)])


def feedback(lab):
    # Contact readings aggregate all objects. No target identity used here.
    force=[0.,0.]
    for i,c in enumerate(lab.d.contact):
        for j,pad in enumerate(("pad_a","pad_b")):
            if lab.m.geom(pad).id in c.geom:
                f=np.zeros(6)
                mj.mj_contactForce(lab.m,lab.d,i,f)
                force[j]+=float(f[0])
    return dict(height_mm=round(float(lab.d.site("tcp").xpos[2]*1000+32),2),
                gap_mm=round(float(lab.d.qpos[6:8].sum()*1000),2),pad_N=np.round(force,2).tolist())


def act(lab,depth,cmd):
    if not isinstance(cmd,dict):
        raise Rejected("expected object")
    t=cmd.get("tool")
    fields={"point":{"u","v","height"},"shift":{"dx","dy","dz"},"grip":{"gap"},"finish":set(),"abort":set()}
    if not isinstance(t,str) or t not in fields or set(cmd)!=fields[t]|{"tool"}:
        raise Rejected("unknown command or fields")
    if any(type(cmd[k]) not in (int,float) or not np.isfinite(cmd[k]) for k in fields[t]):
        raise Rejected("invalid numbers")
    if t in ("finish","abort"):
        return t
    if t=="grip":
        if not 0<=cmd["gap"]<=80:
            raise Rejected("gap out of range")
        lab.move(lab.q,cmd["gap"]/2000,.5)
    else:
        if t=="point":
            h,w=depth.shape
            u,v=cmd["u"],cmd["v"]
            if not 0<=u<=1000 or not 0<=v<=1000:
                raise Rejected("outside image")
            i,j=round((w-1)*u/1000),round((h-1)*v/1000)
            f=h/2/np.tan(np.deg2rad(lab.m.camera("eye").fovy[0])/2)
            cam=lab.d.camera("eye")
            pos=cam.xpos+cam.xmat.reshape(3,3)@np.array([(i+.5-w/2)/f,(h/2-j-.5)/f,-1])*depth[j,i]
            pos[2]=cmd["height"]/1000-.032
        else:
            pos=lab.d.site("tcp").xpos+np.array([cmd["dx"],cmd["dy"],cmd["dz"]])/1000
        if not (-.55<=pos[0]<=-.22 and -.08<=pos[1]<=.30 and -.021<=pos[2]<=.25):
            raise Rejected("outside simulation workspace")
        lab.move(solve(lab.q,pos+[0,0,.23],ROT),lab.gap,1.2)
    lab.move(lab.q,lab.gap,.25)
    return "ok"


def run(choose):
    lab=create(False,"red")
    history=[]
    contact_height=None
    with mj.Renderer(lab.m,height=480,width=720) as renderer:
        for i in range(9):
            images,depth=view(renderer,lab)
            state=feedback(lab)
            if min(state["pad_N"])<=0:
                contact_height=None
            elif contact_height is None:
                contact_height=state["height_mm"]
            state["contact_delta_z_mm"]=None if contact_height is None else round(state["height_mm"]-contact_height,2)
            obs=dict(turn=i+1,history=list(history),**state)
            cmd=choose(request(images,obs))
            try:
                status=act(lab,depth,cmd)
            except Rejected as e:
                status=str(e)
            history.append(dict(command=cmd,status=status,**feedback(lab)))
            print(history[-1],flush=True)
            if status in ("finish","abort"):
                break
    # Only the evaluator reads privileged simulator state.
    z0=lab.z0
    lab.phase="hold"
    lab.move(lab.q,lab.gap,1.)
    lift=min(h[0] for h in lab.history)-z0
    both=all(h[1] for h in lab.history)
    return dict(history=history,lift_mm=round(float(lift*1000),2),bilateral=both,
                success=bool(status=="finish" and lift>=.1 and both))


def main():
    key=os.environ.pop("DEEPSEEK_API_KEY","") or getpass.getpass("DeepSeek API key (hidden): ").strip()
    calls=[]
    with httpx.Client(timeout=45,trust_env=False,follow_redirects=False) as client:
        def choose(payload):
            res=client.post("https://api.deepseek.com/chat/completions",json=payload,
                            headers={"Authorization":"Bearer "+key})
            res.raise_for_status()
            data=res.json()
            calls.append(dict(model=data["model"],tokens=data["usage"]["total_tokens"]))
            return json.loads(data["choices"][0]["message"]["content"])
        result=run(choose)
    result["calls"]=calls
    (HERE/"flash_result.json").write_text(json.dumps(result,indent=2,ensure_ascii=False),encoding="utf8")
    print(result["success"],result["lift_mm"],calls)


def replay():
    saved=json.loads((HERE/"flash_result.json").read_text(encoding="utf8"))
    steps=iter(saved["history"])
    result=run(lambda _:next(steps)["command"])
    if (result["success"]!=saved["success"] or abs(result["lift_mm"]-saved["lift_mm"])>.5
            or len(result["history"])!=len(saved["history"])):
        raise RuntimeError("replay mismatch")
    print("Offline replay OK. Physical grasp success:",result["success"],"lift mm:",result["lift_mm"])
    return result


if __name__=="__main__":
    import argparse
    parser=argparse.ArgumentParser()
    parser.add_argument("--replay",action="store_true")
    if parser.parse_args().replay:
        replay()
    else:
        main()
