"""Local JSON-lines bridge to the pinned upstream ORA Pi runtime."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile
from sim_model import HERE

class Pi:
    def __enter__(self):
        v=Path(sys.prefix)
        self.tmp=tempfile.TemporaryDirectory()
        self.proc=subprocess.Popen([v/"node24/node_modules/node-win-x64/bin/node.exe",
                    HERE/"bridge.mjs",v/"ora-pi/src/core/pi_bridge.ts"],
                    text=True,encoding="utf8",stdin=subprocess.PIPE,stdout=subprocess.PIPE,cwd=self.tmp.name)
        try:
            self.receive("ready")
        except BaseException:
            self.__exit__(True,None,None)
            raise
        return self

    def receive(self,kind):
        line=self.proc.stdout.readline()
        if not line:
            raise RuntimeError("Pi exited early")
        message=json.loads(line)
        if message["type"]!=kind:
            raise RuntimeError(message)
        return message

    def send(self,data):
        self.proc.stdin.write(json.dumps(data,allow_nan=False)+"\n")
        self.proc.stdin.flush()

    def act(self,obs,action,execute):
        self.send(dict(observation=obs,action=action))
        call=self.receive("invoke")
        if (call["tool"],call["object"])!=(action["tool"],action["object"]):
            raise RuntimeError("unexpected Pi tool")
        receipt=execute(call)
        self.send(receipt)
        if self.receive("settled")["id"]!=call["id"]:
            raise RuntimeError("receipt mismatch")
        return receipt

    def __exit__(self,typ,*args):
        try:
            if not typ and self.proc.poll() is None:
                self.send({"quit":True})
                self.proc.wait(timeout=8)
        finally:
            if self.proc.poll() is None:
                self.proc.kill()
                self.proc.wait()
            self.proc.stdin.close()
            self.proc.stdout.close()
            self.tmp.cleanup()
