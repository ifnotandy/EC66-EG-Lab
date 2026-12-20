import json,time,datetime,urllib.request
def read():
 with urllib.request.urlopen('http://127.0.0.1:8765/api/calibration/devices/force',timeout=3) as r:
  s=json.load(r)
 return dict(time=datetime.datetime.now().astimezone().isoformat(),**{k:s.get(k) for k in ('state','values','units_confirmed','source','age_ms','valid_packets','invalid_packets','ignored_packets','error','host_received_utc')})
for i in range(3):
 if i:time.sleep(1)
 print(json.dumps(read()))
