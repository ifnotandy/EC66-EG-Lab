"""EC66 操作台 Web 服务（标准库，无第三方依赖）。

用法：
    python server.py                          # 模拟后端，http://127.0.0.1:8000
    python server.py --port 8080 --host 0.0.0.0
    python server.py --backend ec66           # 实验室 Ubuntu 上运行，默认只读
    python server.py --backend ec66 --enable-motion   # 真机运动（未验证，需现场监督）

接口：
    GET  /                   操作界面
    GET  /api/state          当前状态 JSON（界面每 200 ms 轮询）
    POST /api/action         {"action": "x+"|"x-"|"y+"|"y-"|"z+"|"z-"|"yaw+"|"yaw-"|"grip_close"|"grip_open"|"stop"|"reset"}
    POST /api/step           {"step_mm": 5..100}
    POST /api/speed          {"speed_mm_s": 5..100}
    POST /api/gripper        {"percent": 0..100}
    GET  /api/cam/<role>.jpg 相机快照（真机后端 high / wrist）
"""
from __future__ import annotations

import argparse
import json
import sys
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlparse

HERE = Path(__file__).resolve().parent
STATIC = HERE / "static"
MIME = {".html": "text/html; charset=utf-8", ".css": "text/css; charset=utf-8",
        ".js": "application/javascript; charset=utf-8", ".svg": "image/svg+xml",
        ".png": "image/png", ".ico": "image/x-icon"}


class Handler(BaseHTTPRequestHandler):
    server_version = "EC66Console/1.0"

    def log_message(self, fmt, *args):
        # 轮询和相机请求太吵，只记录动作与错误
        if "/api/state" in (args[0] if args else "") or "/api/cam/" in (args[0] if args else ""):
            return
        sys.stderr.write("[%s] %s\n" % (self.log_date_time_string(), fmt % args))

    # ---------- 响应工具 ----------
    def _send(self, code: int, body: bytes, ctype: str, extra=None):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        for k, v in (extra or {}).items():
            self.send_header(k, v)
        self.end_headers()
        try:
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
            pass

    def _json(self, code: int, obj):
        self._send(code, json.dumps(obj, ensure_ascii=False).encode("utf-8"),
                   "application/json; charset=utf-8")

    def _read_json(self):
        try:
            n = int(self.headers.get("Content-Length") or 0)
            if n <= 0 or n > 65536:
                return None
            return json.loads(self.rfile.read(n).decode("utf-8"))
        except Exception:
            return None

    # ---------- 路由 ----------
    def do_GET(self):
        path = urlparse(self.path).path
        backend = self.server.backend
        if path in ("/", "/index.html"):
            return self._static("index.html")
        if path.startswith("/static/"):
            return self._static(path[len("/static/"):])
        if path == "/api/state":
            return self._json(200, backend.state())
        if path.startswith("/api/cam/") and path.endswith(".jpg"):
            role = path[len("/api/cam/"):-4]
            if role not in ("high", "wrist"):
                return self._json(404, {"ok": False, "message": "未知相机"})
            try:
                res = backend.camera(role)
                if res is None:
                    return self._json(404, {"ok": False, "message": "当前后端没有真实相机"})
                data, ctype = res
                return self._send(200, data, ctype)
            except Exception as exc:
                return self._json(503, {"ok": False, "message": str(exc)})
        return self._json(404, {"ok": False, "message": "not found"})

    def do_POST(self):
        path = urlparse(self.path).path
        backend = self.server.backend
        body = self._read_json()
        if body is None or not isinstance(body, dict):
            return self._json(400, {"ok": False, "message": "请求体须为 JSON 对象"})
        if path == "/api/action":
            action = str(body.get("action", ""))
            ok, msg = backend.action(action)
            return self._json(200, {"ok": bool(ok), "message": msg, "state": backend.state()})
        if path == "/api/step":
            ok = bool(backend.set_step(body.get("step_mm")))
            st = backend.state()
            msg = f"步长 {st.get('step_mm', '?')} mm" if ok else "步长须为 5–100 mm（且真机 SSH 需已连接）"
            return self._json(200, {"ok": ok, "message": msg, "state": st})
        if path == "/api/speed":
            ok = bool(backend.set_speed(body.get("speed_mm_s")))
            st = backend.state()
            msg = f"速度 {st.get('speed_mm_s', '?')} mm/s" if ok else "速度须为 5–100 mm/s（且真机 SSH 需已连接）"
            return self._json(200, {"ok": ok, "message": msg, "state": st})
        if path == "/api/gripper":
            ok, msg = backend.gripper_set(body.get("percent"))
            return self._json(200, {"ok": bool(ok), "message": msg, "state": backend.state()})
        return self._json(404, {"ok": False, "message": "not found"})

    def _static(self, rel: str):
        rel = rel.split("?")[0].lstrip("/")
        target = (STATIC / rel).resolve()
        if not str(target).startswith(str(STATIC.resolve())) or not target.is_file():
            return self._json(404, {"ok": False, "message": "not found"})
        self._send(200, target.read_bytes(), MIME.get(target.suffix, "application/octet-stream"))


def build_backend(args):
    if args.backend == "mock":
        from mock_backend import MockBackend
        return MockBackend()
    if args.backend == "ec66":
        from remote_backend import RemoteBackend
        hosts = [h.strip() for h in args.ssh_host.split(",") if h.strip()]
        tool = tuple(float(v) for v in args.tool_xyz.split(","))
        if len(tool) != 3:
            raise SystemExit("--tool-xyz 需要 3 个数：x,y,z（米）")
        return RemoteBackend(ssh_hosts=hosts, robot_ip=args.robot_ip, robot_port=args.robot_port,
                             gripper_port=args.gripper_port, gripper_id=args.gripper_id,
                             tool_xyz=tool, speed_mm_s=args.speed,
                             enable_cameras=not args.no_cameras, lib_path=args.lib)
    raise SystemExit(f"未知后端：{args.backend}")


def main():
    ap = argparse.ArgumentParser(description="EC66 机械臂操作台（供人与 Skydive 点击）")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8000)
    ap.add_argument("--backend", choices=("mock", "ec66"), default="mock",
                    help="mock=本机模拟；ec66=经 SSH 操控实验室 Ubuntu 上的真机桥接")
    ap.add_argument("--ssh-host", default="ubuntu20,ubuntu20-remote",
                    help="ec66 后端使用的 SSH 别名，逗号分隔按顺序尝试")
    ap.add_argument("--robot-ip", default="192.168.1.200")
    ap.add_argument("--robot-port", type=int, default=8055)
    ap.add_argument("--gripper-port", default="/dev/ttyUSB0")
    ap.add_argument("--gripper-id", type=int, default=1)
    ap.add_argument("--tool-xyz", default="0,0,0", help="工具偏移（米），默认 0 表示用控制柜法兰坐标，未标定勿乱填")
    ap.add_argument("--speed", type=float, default=30.0, help="真机点动速度 mm/s（仅 ec66）")
    ap.add_argument("--no-cameras", action="store_true", help="真机后端不打开 RealSense")
    ap.add_argument("--lib", default=None,
                    help="本机 EC66-Library 路径（打包成只读副本上传到 Ubuntu 桥接，默认取相邻目录）")
    args = ap.parse_args()

    backend = build_backend(args)
    httpd = ThreadingHTTPServer((args.host, args.port), Handler)
    httpd.daemon_threads = True
    httpd.backend = backend
    extra = ""
    if args.backend == "ec66":
        extra = f"；SSH 目标 {', '.join(backend.hosts)}"
    print(f"EC66 操作台已启动：http://{args.host}:{args.port}  （后端 {backend.name}{extra}）")
    if args.backend == "ec66":
        print("⚠ 真机动作链路未现场验证：请操作员在场，手边备好实体急停。")
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        print("\n正在退出…")
    finally:
        httpd.server_close()
        try:
            backend.close()
        except Exception:
            pass


if __name__ == "__main__":
    main()
