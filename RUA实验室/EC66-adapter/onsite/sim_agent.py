"""Model tool interface. No paid calls without the explicit model option."""
import argparse
from contextlib import nullcontext
import json
import os
import httpx
from preview import fixture, parse, TOOLS
from sim_session import episode, policy

PROMPT = """你在 MuJoCo 中控制简化 EC66 抓取白块。根据 completed、target_xy_m、gap_mm、pad_N 选择一个无参数工具。
只允许在 simulation_only 为真且有目标时继续。按 open、approach、descend、close、lift 顺序执行。
夹爪张开间隙应大于 40 mm，闭合后两个力值均应为正才允许 lift。不一致或不确定就 abort。"""


def run_model(model=None):
    headers = {}
    if model:
        headers["Authorization"]="Bearer "+os.environ["DEEPSEEK_API_KEY"]
    calls=[]
    with (nullcontext("https://api.deepseek.com/chat/completions") if model else fixture()) as url,             httpx.Client(timeout=35,trust_env=False,follow_redirects=False) as client:
        def choose(obs):
            if policy(obs)=="abort" or len(calls)>=5:
                return "abort"
            state={k:obs[k] for k in ("simulation_only","completed","target_xy_m","gap_mm","pad_N")}
            response=client.post(url,headers=headers,json=dict(model=model or "fixture",tools=TOOLS,
                max_tokens=512,messages=[dict(role="system",content=PROMPT),
                dict(role="user",content=json.dumps(state))]))
            response.raise_for_status()
            tool=parse(response.json())
            calls.append(tool)
            return tool if tool==policy(obs) else "abort"
        result=episode(decide=choose)
        return dict(provider=model or "fixture",calls=calls,**result)


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("--deepseek-model",help="opt into up to five paid calls")
    print(json.dumps(run_model(parser.parse_args().deepseek_model),indent=2))
