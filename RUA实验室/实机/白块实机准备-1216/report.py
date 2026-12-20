"""Build the offline report from the saved files. Standard library only."""
import base64,json,math,statistics
from pathlib import Path
root=Path(__file__).resolve().parent
def read(name):return json.loads((root/name).read_text(encoding='utf-8-sig'))
a,b=[read(f+'_measurements.json') for f in ('burst','validation')]
r=read('status.json')
def photo(n):
    return 'data:image/jpeg;base64,'+base64.b64encode((root/(n+'.jpg')).read_bytes()).decode()
def p95(d):return d['summary']['radius_p95_mm']
def median_uv(d):
    return [statistics.median(s['uv'][i] for s in d['samples']) for i in (0,1)]
x,y=median_uv(b)
tx,ty=b['summary']['prior_tcp_projection_on_earlier_still_px']
dist=math.dist(a['summary']['camera_median_mm'],b['summary']['camera_median_mm'])
def plots(d):
    traces=[]
    for key,color in [('baseline_mm','#a39585'),('sample_camera_mm','#08766b')]:
        pts=[s[key] for s in d['samples']]
        ctr=[statistics.median(v) for v in zip(*pts)]
        coords=' '.join(f'{26+i*31},{128-6*math.dist(v,ctr):.2f}' for i,v in enumerate(pts))
        traces.append(f'<polyline fill="none" stroke="{color}" stroke-width="3" points="{coords}"/>')
    return '<svg viewBox="0 0 490 155" role="img" aria-label="15 帧组内偏移，单位毫米">'+''.join(f'<path stroke="#d8dedb" d="M26 {128-i*6}h434"/><text x="1" y="{132-i*6}" font-size="13">{i}</text>' for i in (0,5,10,15,20))+''.join(traces)+'<text x="21" y="148" font-size="13">1</text><text x="436" y="148" font-size="13">15 帧</text></svg>'
def card(d,title):
    s=d['summary']
    return f"""<section><h3>{title} · {s['first_host_time'][11:19]}</h3><p>组内 P95 偏移　{s['legacy_radius_p95_mm']:.2f} → <b>{p95(d):.2f} mm</b></p>{plots(d)}<small>表面高于桌面约 {s['surface_above_table_mm']:.1f} mm　·　目标区深度中位数 {s['median_depth_mm']:.0f} mm</small></section>"""
out=f"""<!doctype html><html lang="zh"><meta charset="UTF-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>EC66 白块抓取准备 | 现场观测</title>
<style>body{{max-width:1120px;margin:0 auto;font:16px/1.7 "Microsoft YaHei",sans-serif;color:#142f39;background:#f2f5f4;padding:24px}}header{{background:#102f3a;color:white;padding:24px 30px;border-radius:12px}}h1,h2,h3,p{{margin:6px 0}}h2{{margin:24px 0 8px}}.grid{{display:grid;grid-template-columns:1fr 1fr;gap:16px}}section{{background:white;padding:16px;border-radius:10px}}small{{color:#4b6169}}.badge{{color:#ffdb91}}svg,img{{width:100%;vertical-align:top}}b{{color:#08766b}}button{{border:1px solid #10796f;background:white;border-radius:6px;padding:6px 14px;color:#075750;cursor:pointer}}@media(max-width:740px){{.grid{{grid-template-columns:1fr}}body{{padding:10px}}}}@media print{{button{{display:none}}section{{break-inside:avoid}}}}</style>
<header>ANDY　/　RUA　 ·　2026-12-16　 ·　EC66 + EG<h1>白块抓取准备　|　现场观测</h1><div class="badge">只读采集　·　未使能、未移动、未抓取　·　未调用模型</div></header>
<h2>01　相机实拍　<button onclick="let g=document.getElementById('marks');g.style.display=g.style.display==='none'?'':'none'">显示或隐藏标注</button></h2>
<div class="grid"><section><h3>全局 D435i　·　有效深度 {100*read('cam_high.json')['depth_valid_fraction']:.1f}%</h3>
<svg viewBox="0 0 640 480"><image href="{photo('cam_high')}" width="640" height="480"/><g id="marks" stroke-width="2"><circle cx="{x}" cy="{y}" r="7" fill="none" stroke="#00494f"/><path d="M{x+7} {y} L450 199H610" fill="none" stroke="#00494f"/><text x="454" y="193" fill="#003235" font-size="17">白块参考点</text><circle cx="{tx}" cy="{ty}" r="6" fill="none" stroke="#ffb52e"/><path d="M{tx-6} {ty}L240 87H100" stroke="#ffb52e" fill="none"/><text x="104" y="80" fill="#fff1b1" font-size="16">旧工具偏移投影</text></g></svg>
<small>白块标记取后续复测的像素中位数。黄色圈是根据旧工具偏移推算的投影，未用作运动目标。</small></section><section><h3>腕部 D455　·　有效深度 {100*read('cam_wrist.json')['depth_valid_fraction']:.1f}%</h3><img src="{photo('cam_wrist')}" alt="腕部相机所见的白块与夹爪"><small>白块可见，中心附近的 21 × 21 像素窗口无有效深度。本次只用全局相机估计表面。两张照片依次采集。</small></section></div>
<h2>02　两次独立采样，同一静止场景</h2><p><span style="color:#806750">灰色为按高度选点</span>　·　<b>绿色为轮廓中心结合平面</b>　·　纵轴为相对各组中位点的三维距离，单位 mm。</p>
<div class="grid">{card(a,'首组')}{card(b,'复测')}</div>
<section><p>两组中位点相距 <b>{dist:.2f} mm</b>。该差异反映短时重复性，不能当作绝对定位误差。全局图分割基于本次光照和白块外观，空场景、复制目标、深度清空是合成拒绝测试。未测试其他物体、移动场景或抓取成功率。</p></section>
<h2>03　自主动作仍未就绪</h2><section><ol><li>现场平台报告 commissioned=false，ORA 适配器只有观测功能。先由实验室操作员验证独立停止、控制权、工作区、碰撞和力限制。</li><li>控制柜工具 0 偏移为零，旧程序另加 230 mm。需独立复测夹持中心、实际开口、相机外参和工作台位置，不叠加两个偏移。</li><li>腕部深度不可靠。力数据在线，单位和当前夹爪重力补偿尚未核实。需要验证目标与周边可用空间，先独立验收空载运动后再评估抓取。</li></ol><small>档案对应抓取准备时的现场状态，不能作为当前状态或启动授权。旧标定取自 1213_d435i_view_you_calibration。采样时未改动控制柜、示教器和其他采集服务。</small></section></html>"""
(root/'report.html').write_text(out,encoding='utf-8')
print(round(x,1),round(y,1),len(out))
