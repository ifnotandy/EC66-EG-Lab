"""本机（Windows / 任意有 ssh 客户端的机器）所用后端：经 SSH 遥控实验室 Ubuntu 上的 EC66 桥接进程。

流程：
  1. 把 ec66_backend.py / bridge_main.py / mock_backend.py / 只读副本的 zwt_ec66 驱动与 URDF / config.json
     打成 zip（内存中），用 `ssh <host> "cat > /tmp/skydive_bridge.zip"` 上传。
  2. 长驻 `ssh -T <host> bash -c 'source ~/Andy/RUA/env.sh ...; exec python -B -c <解压并运行 bridge_main>'`，
     stdin/stdout 走 JSON 行协议：状态推送、动作回执、相机 JPEG(base64)。
  3. SSH 断开自动重连，依次尝试 hosts（默认先局域网别名 ubuntu20，再 Tailscale 别名 ubuntu20-remote）。

与 MockBackend / Ec66Backend 接口一致：state() / set_step() / action() / camera() / close()。
在 Ubuntu 本机运行 server.py 时不需要它；它只负责传输，不包含任何运动学或驱动逻辑。
"""
from __future__ import annotations

import base64
import copy
import io
import json
import subprocess
import threading
import time
import zipfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
DEFAULT_LIB = HERE.parent / "EC66机械臂" / "EC66-Library"
SSH_OPTS = ["-T", "-o", "BatchMode=yes", "-o", "ConnectTimeout=6",
            "-o", "ServerAliveInterval=5", "-o", "ServerAliveCountMax=2",
            "-o", "ClearAllForwardings=yes"]
REMOTE_ZIP = "/tmp/skydive_bridge.zip"
REMOTE_DIR = "/tmp/skydive_bridge"

LABELS = {
    "x+": "前进 +X", "x-": "后退 −X",
    "y+": "左移 +Y", "y-": "右移 −Y",
    "z+": "上升 +Z", "z-": "下降 −Z",
    "yaw+": "左转 +Yaw", "yaw-": "右转 −Yaw",
    "grip_close": "夹取（闭合夹爪）", "grip_open": "松开（张开夹爪）",
    "stop": "急停停止",
}

_BOOT_PY = ('import zipfile;zipfile.ZipFile("' + REMOTE_ZIP + '").extractall("' + REMOTE_DIR + '");'
            'p="' + REMOTE_DIR + '/bridge_main.py";'
            'exec(compile(open(p,"rb").read(),p,"exec"),{"__file__":p,"__name__":"__main__"})')
_BOOT_ESC = _BOOT_PY.replace('"', '\\"')
_REMOTE_CMD = ("bash -c 'source \"$HOME/Andy/RUA/env.sh\" >/dev/null 2>&1 || true; "
               "PY=python; command -v python >/dev/null 2>&1 || PY=python3; "
               "exec \"$PY\" -B -c \"" + _BOOT_ESC + "\"'")


class RemoteBackend:
    name = "ec66"
    label = "EC66 真机 · SSH"

    def __init__(self, ssh_hosts=("ubuntu20", "ubuntu20-remote"),
                 robot_ip="192.168.1.200", robot_port=8055, gripper_port="/dev/ttyUSB0",
                 gripper_id=1, tool_xyz=(0.0, 0.0, 0.0), speed_mm_s=30.0, enable_cameras=True,
                 lib_path=None, ssh_cmd=None, driver="ec66"):
        self.hosts = [h.strip() for h in ssh_hosts if h and h.strip()]
        self.ssh_cmd = list(ssh_cmd) if ssh_cmd else ["ssh"]
        self.enable_cameras = bool(enable_cameras)
        self.driver = driver
        self.robot_ip, self.robot_port = robot_ip, int(robot_port)
        self.gripper_port, self.gripper_id = gripper_port, int(gripper_id)
        self.tool_xyz = tuple(float(v) for v in tool_xyz)
        self.speed_mm_s = max(5.0, float(speed_mm_s))
        self.lib_path = Path(lib_path) if lib_path else DEFAULT_LIB

        self._lock = threading.RLock()
        self._req_lock = threading.Lock()
        self._proc = None
        self._pending = None
        self._req_id = 0
        self._last_rx = 0.0
        self._stderr_tail = ""
        self._local_step = 40
        self._local_speed = float(speed_mm_s)
        self._state = self._offline_state("正在通过 SSH 连接实验室 Ubuntu…")
        self._cams = {"high": (None, 0.0), "wrist": (None, 0.0)}
        self._stop = threading.Event()
        self._supervisor = threading.Thread(target=self._supervise, name="remote-ssh", daemon=True)
        self._supervisor.start()

    # ---------------- 对外接口 ----------------
    def capabilities(self):
        return {"motion": True, "gripper": True, "cameras": "snapshot"}

    def warning(self):
        return "真机 SSH：运动未现场验证，需操作员在场，优先使用实体急停"

    def _offline_state(self, message):
        return {
            "backend": "ec66", "backend_label": "EC66 真机 · SSH",
            "capabilities": self.capabilities(), "warning": self.warning(),
            "connected": False, "busy": False, "phase": "空闲",
            "tcp_mm": None, "rpy_deg": None, "yaw_deg": None, "yaw_step_deg": 15,
            "joints_deg": None,
            "gripper": {"raw": None, "percent": None, "text": "—"},
            "held": None, "object_mm": None, "step_mm": self._local_step,
            "speed_mm_s": self._local_speed,
            "message": message, "read_error": message,
            "last_action": None, "log": [],
            "server_time": time.strftime("%H:%M:%S"),
            "robot_state_text": "未连接", "robot_mode_text": "—", "servo_on": None, "collision": None,
            "readonly": False,
            "cams_ok": {"high": False, "wrist": False},
            "cams_error": {"high": "SSH 未连接", "wrist": "SSH 未连接"},
        }

    def state(self):
        now = time.time()
        with self._lock:
            s = copy.deepcopy(self._state)
            stale = s.get("connected") and now - self._last_rx > 4.0
            if stale:
                s["connected"] = False
                s["message"] = "远端状态超时，正在重连…"
                s["cams_ok"] = {"high": False, "wrist": False}
            if s.get("connected"):
                for role in ("high", "wrist"):
                    data, ts = self._cams[role]
                    fresh = bool(data) and now - ts < 3.5
                    s.setdefault("cams_ok", {})[role] = bool(s.get("cams_ok", {}).get(role) and fresh)
            s["server_time"] = time.strftime("%H:%M:%S")
            return s

    def set_step(self, step_mm) -> bool:
        try:
            v = int(round(float(step_mm)))
        except (TypeError, ValueError):
            return False
        if not 5 <= v <= 100:
            return False
        ok, _ = self._request({"cmd": "step", "step_mm": v}, timeout=1.5)
        if ok:
            with self._lock:
                self._local_step = v
                self._state["step_mm"] = v
        return ok

    def set_speed(self, speed_mm_s) -> bool:
        try:
            v = float(speed_mm_s)
        except (TypeError, ValueError):
            return False
        if not 5 <= v <= 100:
            return False
        ok, _ = self._request({"cmd": "speed", "speed_mm_s": v}, timeout=1.5)
        if ok:
            with self._lock:
                self._local_speed = v
                self._state["speed_mm_s"] = v
        return ok

    def gripper_set(self, percent):
        """把夹爪开到指定百分比（0=夹紧，100=完全张开），返回 (ok, message)。"""
        try:
            p = float(percent)
        except (TypeError, ValueError):
            return False, "夹爪开度须为 0–100 的数字"
        if not 0 <= p <= 100:
            return False, "夹爪开度须在 0–100 之间"
        return self._request({"cmd": "gripper", "percent": p}, timeout=2.0)

    def action(self, name: str):
        if name not in LABELS:
            return False, f"未知动作：{name}"
        if name == "stop":
            return self.stop()
        return self._request({"cmd": "action", "action": name}, timeout=2.5)

    def stop(self):
        return self._request({"cmd": "action", "action": "stop"}, timeout=1.5)

    def camera(self, role: str):
        if role not in self._cams:
            raise KeyError("没有该相机")
        with self._lock:
            data, ts = self._cams[role]
        if not data:
            raise LookupError("相机暂无画面（SSH 未连接或相机未出图）")
        if time.time() - ts > 5.0:
            raise LookupError("相机画面已过期")
        return data, "image/jpeg"

    def close(self):
        self._stop.set()
        self._kill_proc()
        self._supervisor.join(timeout=2.0)

    # ---------------- 请求 / 回执 ----------------
    def _request(self, obj, timeout):
        with self._req_lock:
            with self._lock:
                proc = self._proc
                # 以最近收到远端消息的时间判断存活（不依赖 ssh 进程句柄状态）
                if proc is None or time.time() - self._last_rx > 4.0:
                    return False, "SSH 未连接或远端未就绪，请稍候"
                self._req_id += 1
                rid = self._req_id
                ev = threading.Event()
                self._pending = {"id": rid, "event": ev, "result": None}
            try:
                payload = (json.dumps(dict(obj, id=rid), ensure_ascii=False) + "\n").encode("utf-8")
                proc.stdin.write(payload)
                proc.stdin.flush()
            except Exception as exc:
                with self._lock:
                    self._pending = None
                return False, f"发送失败：{exc}"
            if not ev.wait(timeout):
                with self._lock:
                    self._pending = None
                return False, "远端响应超时"
            with self._lock:
                res = self._pending["result"] if self._pending else None
                self._pending = None
            if not res:
                return False, "远端无结果"
            return bool(res[0]), str(res[1])

    # ---------------- SSH 生命周期 ----------------
    def _supervise(self):
        payload = None
        while not self._stop.is_set():
            for host in self.hosts:
                if self._stop.is_set():
                    break
                try:
                    if payload is None:
                        payload = self._build_payload()
                    self._set_connecting(f"正在通过 SSH 连接 {host}…")
                    self._stage(host, payload)
                    self._run_session(host)
                except Exception as exc:
                    if not self._stop.is_set():
                        self._mark_offline(f"SSH 失败（{host}）：{exc}")
                finally:
                    self._kill_proc()
                if not self._stop.is_set():
                    self._stop.wait(1.0)
            self._stop.wait(2.0)

    def _set_connecting(self, message):
        with self._lock:
            if self._state.get("connected"):
                return
            self._state["message"] = message
            self._state["read_error"] = message

    def _mark_offline(self, message):
        with self._lock:
            keep_step = self._local_step
            st = self._offline_state(message)
            st["step_mm"] = keep_step
            self._state = st
            self._cams = {"high": (None, 0.0), "wrist": (None, 0.0)}
            if self._pending:
                self._pending["result"] = (False, message)
                self._pending["event"].set()

    def _kill_proc(self):
        with self._lock:
            proc, self._proc = self._proc, None
        if proc is not None:
            try:
                if proc.poll() is None:
                    proc.terminate()
                proc.wait(timeout=2)
            except Exception:
                try:
                    proc.kill()
                except Exception:
                    pass
        for stream in ("stdin", "stdout", "stderr"):
            try:
                f = getattr(proc, stream, None)
                if f:
                    f.close()
            except Exception:
                pass

    def _build_payload(self) -> bytes:
        lib = self.lib_path
        need = [HERE / "ec66_backend.py", HERE / "bridge_main.py", HERE / "mock_backend.py",
                lib / "zwt_ec66" / "__init__.py", lib / "zwt_ec66" / "elite.py",
                lib / "zwt_ec66" / "gripper.py", lib / "zwt_ec66" / "kin.py",
                lib / "assets" / "ec66_description.urdf"]
        missing = [str(p) for p in need if not p.is_file()]
        if missing:
            raise RuntimeError("本地缺少桥接文件：" + "; ".join(missing))
        cfg = {"driver": self.driver, "robot_ip": self.robot_ip, "robot_port": self.robot_port,
               "gripper_port": self.gripper_port, "gripper_id": self.gripper_id,
               "tool_xyz": list(self.tool_xyz), "speed_mm_s": self._local_speed,
               "enable_cameras": self.enable_cameras}
        buf = io.BytesIO()
        with zipfile.ZipFile(buf, "w", zipfile.ZIP_DEFLATED) as z:
            z.write(HERE / "ec66_backend.py", "ec66_backend.py")
            z.write(HERE / "bridge_main.py", "bridge_main.py")
            z.write(HERE / "mock_backend.py", "mock_backend.py")
            z.writestr("config.json", json.dumps(cfg, ensure_ascii=False, indent=1))
            z.write(lib / "zwt_ec66" / "__init__.py", "EC66-Library/zwt_ec66/__init__.py")
            z.write(lib / "zwt_ec66" / "elite.py", "EC66-Library/zwt_ec66/elite.py")
            z.write(lib / "zwt_ec66" / "gripper.py", "EC66-Library/zwt_ec66/gripper.py")
            z.write(lib / "zwt_ec66" / "kin.py", "EC66-Library/zwt_ec66/kin.py")
            z.write(lib / "assets" / "ec66_description.urdf", "EC66-Library/assets/ec66_description.urdf")
        return buf.getvalue()

    def _stage(self, host, payload: bytes):
        cmd = self.ssh_cmd + SSH_OPTS + [host, f"cat > {REMOTE_ZIP}"]
        try:
            res = subprocess.run(cmd, input=payload, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                 timeout=25, creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
        except subprocess.TimeoutExpired:
            raise RuntimeError("上传超时（25 s）")
        if res.returncode != 0:
            err = res.stderr.decode("utf-8", "replace").strip()[-280:]
            raise RuntimeError(err or f"ssh 返回 {res.returncode}")

    def _run_session(self, host):
        cmd = self.ssh_cmd + SSH_OPTS + [host, _REMOTE_CMD]
        proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
        with self._lock:
            self._proc = proc
            self._last_rx = 0.0
            self._stderr_tail = ""
        threading.Thread(target=self._drain_stderr, args=(proc,), name="remote-stderr", daemon=True).start()
        try:
            for raw in proc.stdout:
                if self._stop.is_set():
                    break
                line = raw.decode("utf-8", "replace").strip()
                if line:
                    self._handle_line(line)
        finally:
            self._kill_proc()
        if self._stop.is_set():
            return
        tail = (self._stderr_tail or "").strip()[-400:]
        raise RuntimeError(tail or "远端桥接进程已退出")

    def _drain_stderr(self, proc):
        buf = ""
        try:
            while True:
                chunk = proc.stderr.read(512)
                if not chunk:
                    break
                buf = (buf + chunk.decode("utf-8", "replace"))[-1200:]
                self._stderr_tail = buf
        except Exception:
            pass

    # ---------------- 线路消息 ----------------
    def _handle_line(self, line: str):
        try:
            msg = json.loads(line)
        except Exception:
            return
        now = time.time()
        with self._lock:
            self._last_rx = now
        t = msg.get("type")
        if t == "state":
            rs = msg.get("state")
            if not isinstance(rs, dict):
                return
            merged = self._offline_state("")
            merged.update(rs)
            merged["backend"] = "ec66"   # 对外统一视为真机后端；测试 mock 仅看 label
            merged["backend_label"] = ("模拟远端（测试）" if rs.get("backend") == "mock"
                                       else "EC66 真机 · SSH")
            merged["capabilities"] = self.capabilities()
            merged["connected"] = True
            merged["readonly"] = False
            merged["warning"] = self.warning()
            merged["step_mm"] = int(merged.get("step_mm") or self._local_step)
            merged["speed_mm_s"] = float(merged.get("speed_mm_s") or self._local_speed)
            merged["cams_error"] = rs.get("cams_error") or {}
            with self._lock:
                self._state = merged
                self._local_step = int(merged["step_mm"])
                self._local_speed = float(merged["speed_mm_s"])
        elif t == "cam":
            role, b64 = msg.get("role"), msg.get("jpeg")
            if role in self._cams and isinstance(b64, str) and b64:
                try:
                    data = base64.b64decode(b64)
                except Exception:
                    return
                with self._lock:
                    self._cams[role] = (data, now)
        elif t == "result":
            rid, ok, text = msg.get("id"), bool(msg.get("ok")), str(msg.get("message", ""))
            with self._lock:
                p = self._pending
                if p and p["id"] == rid:
                    p["result"] = (ok, text)
                    p["event"].set()
        elif t == "hello":
            with self._lock:
                self._state["message"] = f"SSH 已连接，远端 Python {msg.get('python', '?')} 已启动"


if __name__ == "__main__":
    # 本机快速自检（只连接并读取状态，不发送动作）：python remote_backend.py [host ...]
    import sys
    hosts = [a for a in sys.argv[1:] if not a.startswith("--")] or ["ubuntu20", "ubuntu20-remote"]
    b = RemoteBackend(ssh_hosts=hosts)
    try:
        for _ in range(12):
            time.sleep(1.0)
            s = b.state()
            print(json.dumps({k: s.get(k) for k in ("connected", "message", "robot_state_text",
                                                    "tcp_mm", "joints_deg", "gripper", "step_mm")},
                             ensure_ascii=False))
            if s.get("connected") and s.get("read_error") is None and s.get("tcp_mm"):
                break
    finally:
        b.close()
