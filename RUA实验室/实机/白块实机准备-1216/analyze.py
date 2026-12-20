"""EC66 scene diagnostics only. Offline, no device access, no robot commands."""
from pathlib import Path
import json,datetime
import numpy as np
import cv2
from PIL import Image,ImageDraw,ImageFont
from scipy.spatial.transform import Rotation
ROOT=Path(__file__).resolve().parent
def select(rgb):
    r,g,b=cv2.split(rgb.astype(np.int16))
    mask=((b>182)&(g>138)&(b-r>25)).astype('uint8')
    n,labels,stats,centers=cv2.connectedComponentsWithStats(mask)
    ids=[]
    for i in range(1,n):
        x,y,w,h,size=stats[i]
        if (8<x and 8<y and x+w<rgb.shape[1]-8 and y+h<rgb.shape[0]-8
            and 800<=size<=9000 and size/(w*h)>.32):
            ids.append(i)
    if len(ids)!=1:raise ValueError(f"expected one white block; found {len(ids)}")
    return labels==ids[0]
def fit(points):
    # Deterministic RANSAC on a sparse set followed by least squares on table inliers.
    if len(points)<500:raise ValueError('insufficient table depth')
    rng=np.random.default_rng(12); best=0
    for _ in range(80):
        a,b,c=points[rng.choice(len(points),3,replace=False)]
        normal=np.cross(b-a,c-a)
        if np.linalg.norm(normal)<1e-8:continue
        normal/=np.linalg.norm(normal)
        if abs(normal[2])<.7:continue
        inliers=np.abs(np.sum((points-a)*normal,axis=1))<4.
        if inliers.sum()>best:best=int(inliers.sum()); cloud=points[inliers]
    if best<.6*len(points):raise ValueError('unreliable table plane')
    origin=cloud.mean(0)
    n=np.linalg.svd(cloud-origin,full_matrices=False)[2][-1]
    if n[2]>0:n=-n
    return origin,n,best/len(points)
def localize(rgb,z,K,T):
    m=select(rgb)
    y,x=np.indices(z.shape)
    valid=(z>0)&(z<1800)
    include=(x>110)&(x<580)&(y>100)&(y<390)&valid&(~m)&(x%5==0)&(y%5==0)
    def xyz(mask):
        u,v=x[mask],y[mask]
        return np.column_stack(((u-K[0,2])/K[0,0],(v-K[1,2])/K[1,1],np.ones(len(u))))*z[mask,None]
    o,n,ratio=fit(xyz(include))
    inner=cv2.erode(m.astype(np.uint8),np.ones((11,11),np.uint8))>0
    if not inner.any() or valid[inner].mean()<.8:raise ValueError('insufficient target depth')
    pts=xyz(inner&valid)
    heights=(pts-o)@n
    if not 10<np.median(heights)<120:raise ValueError("target not distinct from tabletop")
    top=pts[heights>=np.percentile(heights,50)]
    # A surface reference on the ray through the silhouette centre.
    # It is not necessarily the object's geometric centre or a grasp point.
    yx=np.argwhere(m).mean(axis=0)
    ray=np.linalg.solve(K,np.array([yx[1],yx[0],1.]))
    med=ray*((np.median((top-o)@n)+n@o)/(n@ray))
    uv=(K@med)[:2]/med[2]
    return dict(uv=uv.tolist(),baseline_mm=np.median(top,axis=0).tolist(),sample_camera_mm=med.tolist(),surface_above_table_mm=float(np.median((top-o)@n)),
        inner_valid=float(valid[inner].mean()),plane_inliers=ratio,
        plane_vs_prior_base_deg=float(np.degrees(np.arccos(np.clip((T[:3,:3]@n)[2],-1,1)))),
        median_depth_mm=float(np.median(pts[:,2])))
def negative_cases(rgb,z,k,t):
    mask=select(rgb)
    rows,cols=np.where(mask)
    tile=rgb[rows.min():rows.max()+1,cols.min():cols.max()+1]
    double=rgb.copy()
    double[260:260+tile.shape[0],160:160+tile.shape[1]]=tile
    for tag,img,depth in [('empty',np.zeros_like(rgb),z),('duplicate',double,z),('no-depth',rgb,np.zeros_like(z))]:
        try:localize(img,depth,k,t)
        except ValueError as exc: print(tag,'rejected:',exc)
        else:raise AssertionError(tag)
def main(name):
    data=np.load(ROOT/(name+'.npz'),allow_pickle=False)
    k,t=data['K'],data['base_from_camera']
    samples=[]
    for img,z in zip(data['rgb'],data['depth_mm']):
        samples.append(localize(img,z,k,t))
    negative_cases(img,z,k,t)
    pts=np.array([s['sample_camera_mm'] for s in samples])
    med=np.median(pts,axis=0)
    old=np.array([s['baseline_mm'] for s in samples])
    stats={key:float(np.median([s[key] for s in samples])) for key in ('surface_above_table_mm','inner_valid','plane_inliers','median_depth_mm','plane_vs_prior_base_deg')}
    stats.update(legacy_radius_p95_mm=float(np.percentile(np.linalg.norm(old-np.median(old,axis=0),axis=1),95)),n=len(samples),serial=str(data['serial']),camera_median_mm=med.tolist(),
        radius_p95_mm=float(np.percentile(np.linalg.norm(pts-med,axis=1),95)),
        first_host_time=datetime.datetime.fromtimestamp(data['host_ns'][0]/1e9).astimezone().isoformat(),
        observation_only=True, motion_permitted=False)
    status=json.loads((ROOT/'status.json').read_text())
    pose=status['robot']['controller_pose_mm_rad']
    tip=np.array(pose[:3])+Rotation.from_euler('xyz',pose[3:]).apply([0,0,230])
    u=k@(np.linalg.inv(t)@np.r_[tip,1])[:3]
    stats['prior_tcp_projection_on_earlier_still_px']=(u[:2]/u[2]).tolist()
    print(json.dumps(stats,indent=2))
    (ROOT/(name+'_measurements.json')).write_text(json.dumps(dict(summary=stats,samples=samples),indent=2))
if __name__=='__main__':
    for name in ('burst','validation'):
        if (ROOT/(name+'.npz')).is_file():main(name)

