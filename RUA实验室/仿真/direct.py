"""Direct DeepSeek policy for simulation only. No API key passed to Pi or written to disk."""
import getpass
import json
import os
import sys
import httpx
from tasks import RULES, run, HERE


class DeepSeek:
    def __init__(self,key):
        self.key=key
        self.calls=[]

    def __call__(self, turn, observations):
        if turn!=len(self.calls) or turn>=3:
            raise ValueError("unexpected batch")
        request=dict(model="deepseek-flash",thinking={"type":"disabled"},max_tokens=512,
            response_format={"type":"json_object"},
            messages=[dict(role="system",content=RULES.replace("Output a JSON array only.",
                'Output a JSON object with the sole key "actions" containing a JSON array.')),
                dict(role="user",content=json.dumps(observations,allow_nan=False))])
        with httpx.Client(timeout=35,trust_env=False,follow_redirects=False) as client:
            response=client.post("https://api.deepseek.com/chat/completions",
                headers={"Authorization":"Bearer "+self.key},json=request)
        response.raise_for_status()
        data=response.json()
        usage=data.get("usage",{})
        self.calls.append(dict(model=data.get("model"),tokens=usage.get("total_tokens")))
        print("DeepSeek",turn+1,self.calls[-1],flush=True)
        answer=json.loads(data["choices"][0]["message"]["content"])
        if set(answer)!={"actions"}:
            raise ValueError("unexpected response")
        return answer["actions"]


def main():
    key=os.environ.pop("DEEPSEEK_API_KEY","") or getpass.getpass("DeepSeek API key (hidden): ").strip()
    if not key or not key.isascii() or not key.isprintable():
        raise SystemExit("Invalid key")
    policy=DeepSeek(key)
    try:
        report=run(policy)
    except httpx.HTTPStatusError as e:
        raise SystemExit("DeepSeek HTTP "+str(e.response.status_code)) from None
    except httpx.HTTPError as e:
        raise SystemExit("DeepSeek connection failed: "+type(e).__name__) from None
    report.update(provider="DeepSeek direct",batches=policy.calls)
    (HERE/"deepseek_results.json").write_text(json.dumps(report,indent=2),encoding="utf8")
    for x in report["results"]:
        print(x["id"],x["target"],x["goal"],x["passed"])
    return int(not all(x["passed"] for x in report["results"]))


if __name__=="__main__":
    sys.exit(main())
