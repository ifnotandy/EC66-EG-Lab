"""Tool calling via Chat Completions. Default is a local deterministic fixture."""
import argparse
import json
import os
import tempfile
import threading
from contextlib import contextmanager
from http.server import BaseHTTPRequestHandler, HTTPServer
from pathlib import Path
import httpx
from ora.environment.base import validate_environment_session
from archive_session import ArchiveSession, dump
from memory_cell import Rejected

HERE = Path(__file__).resolve().parent
NAMES = ("open", "approach", "descend", "close", "lift", "abort")
TOOLS = [dict(type="function", function=dict(name=name, description=desc,
         parameters=dict(type="object", properties={}, additionalProperties=False)))
         for name, desc in zip(NAMES, ("模拟张开","预览接近","预览下降","模拟闭合","预览抬起","中止预演"))]


def verify(public, tool):
    if tool == "abort":
        return
    history = public["completed"]
    if (not isinstance(history, list) or len(history)>=5 or history != list(NAMES[:len(history)])
            or tool != NAMES[len(history)] or public["offline"] is not True
            or public["motion_permitted"] is not False or public["frames"] != 30
            or not 20 < public["block_height_mm"] < 70
            or type(public["opening"]) not in (float, int)
            or public["opening"] != (0.5 if not history else 0.0 if history[-1]=="close" else 1.0)):
        raise Rejected("invalid policy state or sequence")


def parse(response):
    choices = response["choices"]
    if len(choices) != 1:
        raise Rejected("expected one choice")
    calls = choices[0]["message"]["tool_calls"]
    if len(calls)!=1 or calls[0]["type"]!="function":
        raise Rejected("expected one tool")
    fn = calls[0]["function"]
    if fn["name"] not in NAMES or json.loads(fn["arguments"]) != {}:
        raise Rejected("tool or arguments rejected")
    return fn["name"]


@contextmanager
def fixture():
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def do_POST(self):
            payload = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
            obs = json.loads(payload["messages"][-1]["content"])
            history = obs["completed"]
            name = NAMES[len(history)] if history == list(NAMES[:len(history)]) else "abort"
            call = dict(id="fixture", type="function", function=dict(name=name, arguments="{}"))
            body = json.dumps(dict(choices=[dict(message=dict(tool_calls=[call]))])).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
    with HTTPServer(("127.0.0.1",0), Handler) as server:
        t = threading.Thread(target=server.serve_forever, daemon=True)
        t.start()
        try:
            yield f"http://127.0.0.1:{server.server_port}/v1/chat/completions"
        finally:
            server.shutdown()
            t.join()


def run(folder, model=None):
    from contextlib import nullcontext
    live = bool(model)
    headers = {}
    if live:
        headers["Authorization"] = "Bearer " + os.environ["DEEPSEEK_API_KEY"]
    prompt = (HERE/"prompt.txt").read_text(encoding="utf-8-sig")
    session = validate_environment_session(ArchiveSession(folder))
    session.start()
    try:
        with (nullcontext("https://api.deepseek.com/chat/completions") if live else fixture()) as url, \
                httpx.Client(timeout=35, trust_env=False, follow_redirects=False) as client:
            for i in range(5):
                obs, _ = session.observe(folder/"observations")
                public = dict(completed=obs["completed"], opening=obs["state"]["opening"],
                              offline=True, motion_permitted=False, frames=obs["archive"]["frames"],
                              block_height_mm=round(obs["archive"]["height_m"]*1000,1))
                payload = dict(model=model or "local-fixture", tools=TOOLS, tool_choice="auto",
                               max_tokens=512, messages=[dict(role="system",content=prompt),
                               dict(role="user",content=json.dumps(public))])
                response = client.post(url, headers=headers, json=payload)
                response.raise_for_status()
                tool = parse(response.json())
                verify(public, tool)
                dump(folder/f"decision-{i}.json", dict(model=payload["model"], tool=tool, input=public))
                if tool == "abort":
                    session.abort("policy")
                    break
                session.execute(session.envelope(tool))
                if session.is_terminal:
                    break
        return session.persist_official_verdict()
    except Exception:
        session.abort("failure")
        session.persist_official_verdict()
        raise
    finally:
        session.close()


if __name__=="__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--deepseek-model", help="Explicit opt-in to up to five paid requests")
    opt = parser.parse_args()
    with tempfile.TemporaryDirectory() as temp:
        print(json.dumps(run(Path(temp)/"episode", opt.deepseek_model), indent=2))
