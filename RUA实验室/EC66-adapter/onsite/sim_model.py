"""Build the EC66 using URDF inertias and frames, with primitive collision shapes."""
import xml.etree.ElementTree as ET
import numpy as np
from memory_cell import MODEL, CHAIN
from scipy.spatial.transform import Rotation
from pathlib import Path

HERE = Path(__file__).resolve().parent
def nums(values):
    return " ".join(map(str, values))


def build():
    root = ET.fromstring("""<mujoco model="EC66 offline lab">
    <compiler angle="radian" autolimits="true"/>
    <option timestep=".002" integrator="implicitfast" cone="elliptic" impratio="8"/>
    <visual><global offwidth="960" offheight="640"/><quality shadowsize="2048"/>
    <headlight ambient=".36 .36 .38" diffuse=".55 .55 .55"/></visual>
    <default><geom condim="4" friction="1 .003 .0001" solref=".006 1" rgba=".86 .90 .94 1"/></default>
    <asset>
    <texture type="skybox" builtin="gradient" rgb1=".14 .22 .33" rgb2=".035 .06 .12" width="256" height="256"/>
    <texture type="2d" name="grid" builtin="checker" rgb1=".15 .29 .34" rgb2=".17 .32 .37" width="512" height="512"/>
    <material name="mat" texture="grid" texrepeat="8 6" reflectance=".05"/>
    </asset>
    <worldbody>
    <light pos="-.3 -.5 1.6" dir=".1 .25 -1" diffuse=".65 .63 .60"/>
    <geom type="plane" pos="0 0 -.65" size="3 3 .1" rgba=".08 .12 .18 1"/>
    <geom name="table" type="box" size=".64 .48 .035" pos="-.32 .05 -.067" material="mat"/>
    <geom type="cylinder" size=".094 .016" pos="0 0 -.016" rgba=".16 .22 .3 1"/>
    <geom type="cylinder" size=".073 .020" pos="0 0 .020"/>
    <body name="focus" pos="-.23 .04 .31"/>
    <camera name="wide" mode="targetbody" target="focus" pos="-1.32 -1.47 .96" fovy="35"/>
    <body name="detail" pos="-.366 .107 .065"/>
    <camera name="eye" pos="-.64 .065 .63" mode="targetbody" target="target" fovy="38"/><body name="target" pos="-.366 .107 -.012"/><camera name="near" mode="targetbody" target="detail" pos="-.59 -.34 .19" fovy="32"/>
    </worldbody><actuator/></mujoco>""")
    world = root.find("worldbody")
    body = world
    act = root.find("actuator")
    add = ET.SubElement
    for i,j in enumerate(CHAIN+[MODEL.find("joint[@name='flan_joint']")]):
        name = j.find("child").get("link")
        origin = j.find("origin")
        quat = Rotation.from_euler("xyz",np.fromstring(origin.get("rpy"),sep=" ")).as_quat()
        body = add(body,"body",name=name,pos=origin.get("xyz"),quat=nums(np.roll(quat,1)))
        if i==6:
            break
        inertia = MODEL.find(f"link[@name='{name}']/inertial")
        tensor = inertia.find("inertia")
        add(body,"inertial",mass=inertia.find("mass").get("value"),pos=inertia.find("origin").get("xyz"),
            fullinertia=nums(tensor.get(k) for k in "ixx iyy izz ixy ixz iyz".split()))
        lim = j.find("limit")
        axis = j.find("axis").get("xyz")
        torque = lim.get("effort")
        add(body,"joint",name=j.get("name"),axis=axis,range=lim.get("lower")+" "+lim.get("upper"),
            armature=".06",damping="1")
        add(act,"position",joint=j.get("name"),kp=str([1500,2400,2000,600,500,400][i]),
            kv=str([90,120,95,25,20,15][i]),forcerange="-"+torque+" "+torque)
        end=["0 .122 0","0 -.122 .418","0 0 .398","0 .122 0","0 0 .098","0 -.089 0"][i]
        radius=[.049,.046,.042,.036,.032,.029][i]
        add(body,"geom",type="capsule",size=str(radius),fromto="0 0 0 "+end)
        v=np.fromstring(axis,sep=" ")*radius*1.12
        add(body,"geom",type="cylinder",size=str(radius*1.18),fromto=nums(np.r_[-v,v]),
            rgba=".31 .43 .54 1")
    add(body,"geom",type="cylinder",mass=".25",size=".032 .062",pos="0 0 .062",rgba=".115 .15 .2 1")
    add(body,"geom",type="box",mass=".18",size=".058 .024 .022",pos="0 0 .145",rgba=".15 .21 .29 1")
    add(body,"site",name="tcp",pos="0 0 .23",size=".001",rgba="0 0 0 0")
    for side, sign in [("a",1),("b",-1)]:
        finger=add(body,"body",name=side,pos=nums([.006*sign,0,.203]))
        add(finger,"joint",name=side,type="slide",axis=f"{sign} 0 0",range="0 .04",damping="2")
        add(finger,"geom",name="pad_"+side,type="box",size=".006 .016 .037",mass=".07",
            friction="1.3 .004 .0001",rgba=".94 .47 .12 1")
        add(act,"position",joint=side,kp="900",kv="14",forcerange="-14 14")
    cube=add(world,"body",name="cube",pos="-.366 .107 -.0118")
    add(cube,"freejoint")
    add(cube,"geom",type="box",name="block",size=".02 .02 .02",mass=".05",rgba="1 1 1 1")
    ET.indent(root)
    return ET.tostring(root,encoding="unicode")


if __name__=="__main__":
    (HERE/"ec66.xml").write_text(build(),encoding="utf8")


