"""Two free objects. Object IDs are assigned in camera order."""
import xml.etree.ElementTree as ET
import cv2
import mujoco as mj
import numpy as np
from physics import Lab, XY, Rejected
from sim_model import build, nums


def create(swap=False, target="cube"):
    root=ET.fromstring(build())
    world=root.find("worldbody")
    red=ET.SubElement(world,"body",name="red")
    ET.SubElement(red,"freejoint")
    ET.SubElement(red,"geom",type="box",name="red_block",size=".02 .02 .02",
                  mass=".05",rgba=".85 .055 .06 1")
    d=-.064 if swap else .064
    for body,y in [(red,d),(world.find("body[@name='cube']"),-d)]:
        body.set("pos",nums([XY[0],XY[1]+y,-.0118]))
    return Lab(model=mj.MjModel.from_xml_string(ET.tostring(root,encoding="unicode")),target=target)


def detect(rgb,lab):
    h,w=rgb.shape[:2]
    cam=lab.d.camera("eye")
    focal=h/2/np.tan(np.deg2rad(lab.m.camera("eye").fovy[0])/2)
    r,g,b=cv2.split(rgb)
    found=[]
    for color,mask in [("white",rgb.min(axis=2)>224),("red",(r>180)&(g<65)&(b<65))]:
        _,_,stats,centers=cv2.connectedComponentsWithStats(mask.astype("uint8"))
        for i,(_,_,width,height,area) in enumerate(stats):
            if not i or not 280<area<1400 or not .5<width/height<1.8:
                continue
            u,v=centers[i]
            ray=cam.xmat.reshape(3,3) @ np.array([(u+.5-w/2)/focal,(h/2-v-.5)/focal,-1])
            pt=cam.xpos+ray*((.008-cam.xpos[2])/ray[2])
            found.append((u,dict(color=color,xy_m=pt[:2].round(5).tolist())))
    return {str(i):obj for i,(_,obj) in enumerate(sorted(found,key=lambda x:x[0]))}
