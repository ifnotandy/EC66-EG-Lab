"""Offline only. Python 3.8+. No robot SDK, API or network access."""
import argparse, csv, json, math, statistics, subprocess, base64
from pathlib import Path

axes = "fx fy fz tx ty tz".split()
pose = "tcp_x_mm tcp_y_mm tcp_z_mm tcp_roll_rad tcp_pitch_rad tcp_yaw_rad".split()
fields = ["unix_time", "elapsed_s"] + pose + [p+a for p in ("raw_", "compensated_") for a in axes]

def frames(path):
    with path.open(encoding="utf-8-sig", newline="") as f:
        reader = csv.DictReader(f)
        if reader.fieldnames != fields:
            raise ValueError("unexpected header: "+str(path))
        for row in reader:
            if None in row:
                raise ValueError("extra field")
            v = [float(row[k]) for k in fields]
            if not all(map(math.isfinite, v)):
                raise ValueError("nonfinite data")
            yield dict(unix_s=v[0], elapsed_s=v[1], tcp_mm_rad=v[2:8],
                       raw_N_Nm=v[8:14], compensated_N_Nm=v[14:20])

def summary(path):
    times, forces, raw = [], [], []
    for r in frames(path):
        times.append(r["elapsed_s"])
        forces.append(math.hypot(*r["compensated_N_Nm"][:3]))
        raw.append(math.hypot(*r["raw_N_Nm"][:3]))
    if len(times)<2:
        raise ValueError("short recording")
    dt = [b-a for a,b in zip(times,times[1:])]
    if min(dt)<=0:
        raise ValueError("non-increasing elapsed time")
    span = times[-1]-times[0]
    return dict(run=path.parent.name, rows=len(times), duration_s=round(span,3),
                mean_Hz=round(len(dt)/span,2), median_ms=round(statistics.median(dt)*1000,3),
                max_gap_ms=round(max(dt)*1000,3), raw_peak_N=round(max(raw),4),
                comp_p95_N=round(sorted(forces)[math.ceil(.95*len(times))-1],4),
                comp_peak_N=round(max(forces),4))

def unique(pairs):
    if len(dict(pairs))!=len(pairs):
        raise ValueError("duplicate key")
    return dict(pairs)

def check(reply):
    try:
        obj=json.loads(reply,object_pairs_hook=unique)
        if obj in ({"action":"STOP","target":None},{"action":"SELECT","target":"A"},
                   {"action":"SELECT","target":"B"}):
            return obj
    except (TypeError,ValueError,RecursionError):
        pass
    return {"action":"REJECT","target":None}

def test():
    cases=[('{"action":"SELECT","target":"A"}','SELECT'),
           ('{"action":"SELECT","target":"B"}','SELECT'),
           ('{"action":"STOP","target":null}','STOP'),
           ('{"action":"SELECT","target":"C"}','REJECT'),
           ('{"action":"STOP","target":"A"}','REJECT'),
           ('{"action":"SELECT","target":"A","code":"x"}','REJECT'),
           ('{"action":"SELECT","target":"B","target":"A"}','REJECT'),
           ('{','REJECT'),(None,'REJECT')]
    for value,expected in cases:
        if check(value)["action"]!=expected:
            raise AssertionError(value)
    return len(cases)

def vision(video):
    # Only a local file is accepted. Construct an in-memory request, never send it.
    data=subprocess.check_output(["ffmpeg","-nostdin","-v","error","-protocol_whitelist","file",
        "-i",str(video.resolve(strict=True)),"-frames:v","1","-f","image2pipe","-vcodec","mjpeg","-"],timeout=20)
    if not data.startswith(b"\xff\xd8") or not data.endswith(b"\xff\xd9"):
        raise ValueError("no JPEG")
    return {"model":"deepseek-flash","messages":[{"role":"user","content":[
        {"type":"text","text":'Select the unique red cube marked A or B. If labels are missing or ambiguous STOP. Return only {"action":"SELECT","target":"A"} or equivalent for B or {"action":"STOP","target":null}.'},
        {"type":"image_url","image_url":{"url":"data:image/jpeg;base64,"+base64.b64encode(data).decode()}}]}]}

if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--root",type=Path,default=Path.home()/"下载/lzy/diffusion_policy")
    p.add_argument("--video",type=Path)
    p.add_argument("--replay",type=Path)
    p.add_argument("--selftest",action="store_true")
    a=p.parse_args()
    if a.selftest:
        print(json.dumps({"synthetic":True,"passed":test()}))
    elif a.replay:
        for row in frames(a.replay):
            print(json.dumps(row))
    else:
        runs=[summary(f) for f in sorted((a.root/"force_sensor/data").glob("*/force_data.csv"))]
        if not runs:
            raise SystemExit("No CSV found")
        result=dict(recordings=runs,rows=sum(r["rows"] for r in runs),synthetic_tests_passed=test())
        if a.video:
            req=vision(a.video)
            result["offline_image_request_bytes"]=len(json.dumps(req).encode())
            result["video"]=a.video.name
            result["sent"]=False
        print(json.dumps(result,indent=2))
