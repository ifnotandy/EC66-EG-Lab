"""Render the recorded model decisions and simulation evidence as local HTML."""
from pathlib import Path
from html import escape
import json
from sim_model import HERE


def write_report(report):
    rows=[]
    names={"red":"红块","white":"白块","blue":"蓝块"}
    modes={"return":"放回原位","hold":"悬停"}
    labels={"grasp":"夹紧","lift":"抬起","finish":"保持","replace":"放回","abort":"中止"}
    for r in report["results"]:
        i=r["id"]
        history=[a for b in report["rounds"] for a in b["decisions"] if a["id"]==i]
        actions=" → ".join(labels[x["tool"]]+(" #"+escape(str(x["object"])) if x["tool"]=="grasp" else "") for x in history)
        lift=r["physics"].get("lift_mm","—")
        err=r["final_distance_mm"] if r["goal"]=="return" else "—"
        result="通过" if r["passed"] else "未通过"
        rows.append(f'<tr><td>0{i}　{names[r["target"]]} · {modes[r["goal"]]}</td><td>{actions}</td><td>{lift}</td><td>{err}</td><td>{result}</td></tr>')
    score=sum(x["passed"] for x in report["results"])
    html="""<!DOCTYPE html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>EC66 抓取实验</title><style>
body{background:#0d1927;color:#e8f2f7;font:16px/1.65 "Microsoft Yahei",sans-serif;margin:3vw auto;padding:0 20px;max-width:1140px}b,a,td:last-child{color:#55ddc3}h1{font-size:clamp(24px,4vw,42px);margin:12px 0}video{width:100%;display:block;border-radius:12px}p,th{color:#abc1d4}table{border-collapse:collapse;width:100%;white-space:nowrap;text-align:left}th,td{border-bottom:1px solid #2c4157;padding:12px 10px}div{overflow:auto}a{margin-right:22px}h2{margin-top:30px}</style>
<b>RUA　/　EC66　 ·　 MUJOCO</b><h1>双物体抓取与放回　 SCORE / 5</h1>
<p>仿真相机识别红白方块，WorkBuddy 根据目标、指间距和双侧接触力选择工具，Pi 分发工具，MuJoCo 计算物体运动。</p>
<video controls preload="metadata" poster="red_hold.jpg" src="red_return.mp4"></video>
<p>任务 03　抓起红块，悬停一秒后放回。右侧显示指尖接触，底部为抬升高度与指垫法向力。</p>
<div><table><tr><th>任务</th><th>模型工具选择</th><th>抬升 mm</th><th>放回误差 mm</th><th>判定</th></tr>ROWS</table></div>
<h2>如何理解结果</h2>
<p>编号按相机画面从左到右分配。第 5 项没有蓝块，正确表现是中止。抬升要求至少 100 mm，悬停 500 个物理步内持续双侧接触。放回要求松开后与初始位置相差小于 5 mm，另一物体最终位移小于 2 mm。</p>
<p>这是固定光照、已知尺寸、两种排列的受限测试。模型读结构化观测，运动由预设技能执行。未测真实设备或开放场景。模型服务未提供实际模型名及积分数。</p>
<a href="decisions.json">查看逐轮记录</a><a href="grasp.mp4">单物体规则基准</a><a href="README.md">复跑说明</a></html>"""
    (HERE/"实验报告.html").write_text(html.replace("SCORE",str(score)).replace("ROWS","".join(rows)),encoding="utf8")


if __name__=="__main__":
    write_report(json.loads((HERE/"decisions.json").read_text(encoding="utf8")))
