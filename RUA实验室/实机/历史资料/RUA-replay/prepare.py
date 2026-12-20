"""Build a two-view request in memory. Never transmit or print image data."""
from replay import root, inspect, Image, h5py, np
import json,base64,io,sys

def build(path,cut):
    content=[{"type":"text","text":"The two views show a tabletop and a wrist camera. Is the white block visible? Reply only with JSON using visibility VISIBLE, ABSENT or UNCERTAIN and a short reason. Do not provide motion commands."}]
    with h5py.File(path,"r") as f:
        t=int(f['elite_arm/timestamp'][cut])
        ages=[]
        for cam in ('cam_high','cam_wrist'):
            ts=f[cam+'/timestamp'][:cut+1]
            ids=np.flatnonzero((ts<=t)&(ts>=t-100000000))
            if not ids.size:raise ValueError('missing fresh view')
            i=int(ids[-1])
            ages.append((t-int(ts[i]))/1e6)
            buf=io.BytesIO()
            Image.fromarray(f[cam+'/color'][i]).save(buf,format='JPEG',quality=88)
            url='data:image/jpeg;base64,'+base64.b64encode(buf.getvalue()).decode()
            content.append(dict(type='image_url',image_url=dict(url=url)))
    return dict(model="deepseek-flash",messages=[dict(role='user',content=content)]),ages

if __name__=='__main__':
    for n in map(int,sys.argv[1:]):
        path=root/f'{n}.hdf5'
        events=inspect(path)
        cut=events[0]['pre'] if events else 0
        if not events:
            with h5py.File(path) as f:cut=len(f['elite_arm/timestamp'])//2
        try:
            req,ages=build(path,cut)
            print(json.dumps(dict(episode=n,cut=cut,ages_ms=ages,bytes=len(json.dumps(req)),sent=False)))
        except ValueError as exc:print(json.dumps(dict(episode=n,error=str(exc))))
