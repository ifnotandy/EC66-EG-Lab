"""Explicit opt-in WorkBuddy inference or deterministic offline replay."""
import argparse
import json
import subprocess
from tasks import RULES,run,replay,HERE
from simulate import Video


class WorkBuddy:
    def __init__(self):
        self.batches=[]

    def __call__(self,turn,obs):
        prompt=RULES+"\nObservations: "+json.dumps(obs,allow_nan=False)
        if len(prompt)>30000:
            raise ValueError("prompt too long")
        script=r"""
$OutputEncoding=[Text.UTF8Encoding]::new($false)
[Console]::InputEncoding=$OutputEncoding
[Console]::OutputEncoding=$OutputEncoding
$task=[Console]::In.ReadToEnd()
$task | node "$HOME\.agents\skills\workbuddy-deepseek\scripts\ask.cjs"
exit $LASTEXITCODE
"""
        print(f"WorkBuddy batch {turn+1}: {len(obs)} simulation observations",flush=True)
        proc=subprocess.run(["powershell.exe","-NoProfile","-Command",script],
            input=prompt,text=True,encoding="utf8",capture_output=True,timeout=135)
        if proc.returncode:
            raise RuntimeError(proc.stderr[:450] or "WorkBuddy failed")
        reply=json.loads(proc.stdout.strip().lstrip("\ufeff"))
        self.batches.append(dict(models=reply.get("models"),credits=reply.get("credits")))
        print("Returned",self.batches[-1],flush=True)
        return json.loads(reply["result"])


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("--workbuddy",action="store_true",help="use shared credits for up to 3 model batches")
    parser.add_argument("--video",action="store_true")
    args=parser.parse_args()
    provider=WorkBuddy() if args.workbuddy else replay
    video=Video("red_return","red_hold") if args.video else None
    try:
        report=run(provider,video)
    finally:
        if video:
            video.close()
    if args.workbuddy:
        report.update(provider="WorkBuddy/ask.cjs",batches=provider.batches,prompt=RULES)
        path=HERE/"decisions.json"
        if not all(r["passed"] for r in report["results"]):
            path=HERE/"failed_episode.json"
        path.write_text(json.dumps(report,indent=2,ensure_ascii=False),encoding="utf8")
    if args.video and all(t["passed"] for t in report["results"]):
        from task_report import write_report
        write_report(report)
    for x in report["results"]:
        print(x["id"],x["target"],x["goal"],"PASS" if x["passed"] else "FAIL",
              x["actions"],"actions",x["physics"].get("lift_mm"),"mm lift")
    if not all(x["passed"] for x in report["results"]):
        raise SystemExit(1)


if __name__=="__main__":
    main()
