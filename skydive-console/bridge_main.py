"""远端桥接进程（在实验室 Ubuntu 上运行）。

由 remote_backend.py 把整套文件（含本文件、ec66_backend.py、EC66-Library）经 SSH 上传到
/tmp/skydive_bridge/ 后，用 `python -B -c exec(...)` 启动。不写其他文件、不读密钥。

协议（每行一个 JSON，UTF-8）：
  本机 -> 远端 (stdin)
    {"id":1,"cmd":"action","action":"x+"}      动作，回 result
    {"id":2,"cmd":"step","step_mm":20}         步长，回 result
    {"id":3,"cmd":"speed","speed_mm_s":30}     点动速度，回 result
    {"id":4,"cmd":"gripper","percent":50}      夹爪开度 0–100，回 result
    {"id":5,"cmd":"ping"}                      探活，回 result
  远端 -> 本机 (stdout)
    {"type":"hello","python":"3.x","driver":"ec66"}
    {"type":"state","state":{...}}             约 4 Hz 推送完整状态
    {"type":"cam","role":"high","jpeg":"<b64>"} 有新帧时推送
    {"type":"result","id":1,"ok":true,"message":"..."}
    {"type":"fatal","message":"..."}
stdin 收到 EOF 即清理退出。
"""
from __future__ import annotations

import base64
import json
import os
import sys
import threading
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent


def _emit(out_lock, obj):
    data = (json.dumps(obj, ensure_ascii=False, separators=(",", ":")) + "\n").encode("utf-8")
    with out_lock:
        try:
            sys.stdout.buffer.write(data)
            sys.stdout.buffer.flush()
        except (BrokenPipeError, OSError, ValueError):
            os._exit(0)


def _error_state(message):
    return {
        "backend": "ec66", "backend_label": "EC66 真机 · SSH",
        "capabilities": {"motion": True, "gripper": True, "cameras": "snapshot"},
        "warning": "远端桥接启动失败",
        "connected": False, "busy": False, "phase": "空闲",
        "tcp_mm": None, "rpy_deg": None, "yaw_deg": None, "yaw_step_deg": 15,
        "joints_deg": None,
        "gripper": {"raw": None, "percent": None, "text": "—"},
        "held": None, "object_mm": None, "step_mm": 40, "speed_mm_s": 30,
        "message": message, "read_error": message,
        "last_action": None, "log": [],
        "server_time": time.strftime("%H:%M:%S"),
        "robot_state_text": "未连接", "robot_mode_text": "—", "servo_on": None, "collision": None,
        "readonly": False, "cams_ok": {"high": False, "wrist": False}, "cams_error": {},
    }


def main():
    if str(HERE) not in sys.path:
        sys.path.insert(0, str(HERE))
    out_lock = threading.Lock()
    cfg = json.loads((HERE / "config.json").read_text(encoding="utf-8"))
    driver = cfg.get("driver", "ec66")

    try:
        if driver == "mock":
            from mock_backend import MockBackend
            backend = MockBackend()
        else:
            from ec66_backend import Ec66Backend
            backend = Ec66Backend(
                HERE / "EC66-Library",
                robot_ip=cfg.get("robot_ip", "192.168.1.200"),
                robot_port=int(cfg.get("robot_port", 8055)),
                gripper_port=cfg.get("gripper_port", "/dev/ttyUSB0"),
                gripper_id=int(cfg.get("gripper_id", 1)),
                tool_xyz=tuple(cfg.get("tool_xyz", [0.0, 0.0, 0.0])),
                speed_mm_s=float(cfg.get("speed_mm_s", 30.0)),
                enable_cameras=bool(cfg.get("enable_cameras", True)),
            )
    except Exception as exc:
        msg = (f"远端启动失败（python {sys.version.split()[0]}，{HERE}）：{exc!r}。"
               "请检查 ~/Andy/RUA/env.sh 的虚拟环境是否含 numpy / pyserial / pyrealsense2 / opencv")
        while True:
            _emit(out_lock, {"type": "state", "state": _error_state(msg)})
            time.sleep(1.0)

    stop = threading.Event()

    def state_loop():
        while not stop.is_set():
            try:
                s = backend.state()
                if driver == "mock":
                    s["backend_label"] = "模拟远端（测试）"
                else:
                    s["backend_label"] = "EC66 真机 · SSH"
                _emit(out_lock, {"type": "state", "state": s})
            except Exception as exc:
                _emit(out_lock, {"type": "fatal", "message": f"状态读取异常：{exc!r}"})
            stop.wait(0.25)

    def cam_loop():
        last = {}
        while not stop.is_set():
            for role in ("high", "wrist"):
                if stop.is_set():
                    break
                try:
                    res = backend.camera(role)
                    if not res or not res[0]:
                        continue
                    jpeg = res[0]
                    if jpeg != last.get(role):
                        last[role] = jpeg
                        _emit(out_lock, {"type": "cam", "role": role,
                                         "jpeg": base64.b64encode(jpeg).decode("ascii")})
                except Exception:
                    pass
            stop.wait(0.35)

    threading.Thread(target=state_loop, name="bridge-state", daemon=True).start()
    threading.Thread(target=cam_loop, name="bridge-cam", daemon=True).start()
    _emit(out_lock, {"type": "hello", "python": sys.version.split()[0], "driver": driver})

    try:
        for raw in sys.stdin:
            raw = raw.strip()
            if not raw:
                continue
            try:
                msg = json.loads(raw)
            except Exception:
                continue
            cmd, rid = msg.get("cmd"), msg.get("id")
            if cmd == "action":
                try:
                    ok, text = backend.action(str(msg.get("action", "")))
                except Exception as exc:
                    ok, text = False, f"远端异常：{exc!r}"
                _emit(out_lock, {"type": "result", "id": rid, "ok": bool(ok), "message": str(text)})
            elif cmd == "step":
                try:
                    ok = bool(backend.set_step(msg.get("step_mm")))
                    text = f"步长 {backend.state()['step_mm']} mm" if ok else "步长须为 5–100 mm"
                except Exception as exc:
                    ok, text = False, f"远端异常：{exc!r}"
                _emit(out_lock, {"type": "result", "id": rid, "ok": ok, "message": text})
            elif cmd == "speed":
                try:
                    ok = bool(backend.set_speed(msg.get("speed_mm_s")))
                    text = f"速度 {backend.state()['speed_mm_s']:g} mm/s" if ok else "速度须为 5–100 mm/s"
                except Exception as exc:
                    ok, text = False, f"远端异常：{exc!r}"
                _emit(out_lock, {"type": "result", "id": rid, "ok": ok, "message": text})
            elif cmd == "gripper":
                try:
                    ok, text = backend.gripper_set(msg.get("percent"))
                except Exception as exc:
                    ok, text = False, f"远端异常：{exc!r}"
                _emit(out_lock, {"type": "result", "id": rid, "ok": bool(ok), "message": str(text)})
            elif cmd == "ping":
                _emit(out_lock, {"type": "result", "id": rid, "ok": True, "message": "pong"})
    except (KeyboardInterrupt, ValueError, OSError):
        pass
    finally:
        stop.set()
        try:
            backend.close()
        except Exception:
            pass
        os._exit(0)


if __name__ == "__main__":
    main()
