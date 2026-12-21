"""模拟 EC66 + 方块场景的后端，纯标准库，无硬件依赖。

世界坐标（基座系，mm）：+X 向前（远离底座），+Y 向左，+Z 向上，桌面 z=0。
一个 30 mm 方块放在桌面上；夹爪降到方块附近并闭合即可夹住，再张开即放下。
真实机械臂的运动学/夹爪开度未标定，这里只做界面与流程演练，数值不代表真机精度。
"""
from __future__ import annotations

import queue
import threading
import time
from collections import deque

TCP_START = (320.0, 0.0, 260.0)
CUBE_START = (450.0, 120.0, 15.0)
CUBE_SIZE = 30.0
BOUNDS = {"x": (120.0, 640.0), "y": (-320.0, 320.0), "z": (40.0, 480.0)}
DEFAULT_SPEED_MM_S = 60.0
SPEED_LIMITS = (5.0, 100.0)
YAW_STEP_DEG = 15.0
GRIPPER_TIME_S = 0.40
OPEN_RAW, CLOSED_RAW = 1000, 0

LABELS = {
    "x+": "前进 +X", "x-": "后退 −X",
    "y+": "左移 +Y", "y-": "右移 −Y",
    "z+": "上升 +Z", "z-": "下降 −Z",
    "yaw+": "左转 +Yaw", "yaw-": "右转 −Yaw",
    "grip_close": "夹取（闭合夹爪）", "grip_open": "松开（张开夹爪）",
    "grip_set": "夹爪开度设定",
    "stop": "急停停止", "reset": "复位（模拟）",
}


def _now() -> str:
    return time.strftime("%H:%M:%S")


class MockBackend:
    name = "mock"
    label = "模拟 / Mock"

    def __init__(self):
        self._lock = threading.RLock()
        self._step_mm = 40
        self.speed_mm_s = DEFAULT_SPEED_MM_S
        self._busy = False
        self._phase = "空闲"
        self._message = "就绪（模拟后端，不连接硬件）"
        self._log: deque = deque(maxlen=40)
        self._last_action = None
        self._halt = threading.Event()
        self._queue: "queue.Queue[tuple[str, float]]" = queue.Queue()
        self._reset_world()
        self._worker = threading.Thread(target=self._run, name="mock-worker", daemon=True)
        self._worker.start()

    # ---------------- 世界状态 ----------------
    def _reset_world(self):
        self.tcp = list(TCP_START)
        self.cube = list(CUBE_START)
        self.held = False
        self._grab_dz = 0.0
        self.gripper_raw = float(OPEN_RAW)
        self.yaw_deg = 0.0

    def _reset_all(self):
        self._reset_world()
        self._message = "已复位到初始位姿"
        entry = {"t": _now(), "label": LABELS["reset"], "ok": True, "detail": "初始位姿"}
        self._log.append(entry)
        self._last_action = entry

    # ---------------- 对外接口 ----------------
    def capabilities(self):
        return {"motion": True, "gripper": True, "cameras": "synthetic"}

    def warning(self):
        return "模拟后端：画面为合成示意，位置与开度不代表真机"

    def state(self):
        with self._lock:
            x, y, z = self.tcp
            raw = self.gripper_raw
            return {
                "backend": self.name,
                "backend_label": self.label,
                "capabilities": self.capabilities(),
                "warning": self.warning(),
                "connected": True,
                "busy": self._busy,
                "phase": self._phase if self._busy else "空闲",
                "tcp_mm": [round(x, 1), round(y, 1), round(z, 1)],
                "rpy_deg": [180.0, 0.0, round(self.yaw_deg, 1)],
                "yaw_deg": round(self.yaw_deg, 1),
                "yaw_step_deg": YAW_STEP_DEG,
                "joints_deg": None,
                "gripper": {
                    "raw": int(round(raw)),
                    "percent": int(round(raw / 10.0)),
                    "text": "张开" if raw >= 950 else ("夹紧" if raw <= 50 else "半开"),
                },
                "held": self.held,
                "object_mm": [round(v, 1) for v in self.cube],
                "step_mm": self._step_mm,
                "speed_mm_s": self.speed_mm_s,
                "message": self._message,
                "last_action": self._last_action,
                "log": list(self._log)[-8:][::-1],
                "server_time": _now(),
                "robot_state_text": "模拟",
                "robot_mode_text": "模拟",
                "servo_on": True,
                "collision": 0,
                "readonly": False,
            }

    def set_step(self, step_mm) -> bool:
        try:
            v = int(round(float(step_mm)))
        except (TypeError, ValueError):
            return False
        if not 5 <= v <= 100:
            return False
        with self._lock:
            self._step_mm = v
        return True

    def set_speed(self, speed_mm_s) -> bool:
        try:
            v = float(speed_mm_s)
        except (TypeError, ValueError):
            return False
        if not SPEED_LIMITS[0] <= v <= SPEED_LIMITS[1]:
            return False
        with self._lock:
            self.speed_mm_s = v
        return True

    def gripper_set(self, percent):
        """把夹爪开到指定百分比（0=夹紧，100=完全张开），返回 (ok, message)。"""
        try:
            p = float(percent)
        except (TypeError, ValueError):
            return False, "夹爪开度须为 0–100 的数字"
        if not 0 <= p <= 100:
            return False, "夹爪开度须在 0–100 之间"
        with self._lock:
            if self._busy:
                return False, "正在执行上一步，请稍候再点"
            self._busy = True
            self._halt.clear()
            self._phase = "夹爪动作中"
            self._message = f"执行中：夹爪开度 → {p:.0f}%"
        self._queue.put(("grip_set", p))
        return True, f"夹爪开度 → {p:.0f}%"

    def action(self, name: str):
        """发起动作。立即返回 (accepted, message)，实际运动在后台线程执行。"""
        if name not in LABELS:
            return False, f"未知动作：{name}"
        if name == "stop":
            return self.stop()
        with self._lock:
            if self._busy:
                return False, "正在执行上一步，请稍候再点"
            if name == "reset":
                self._reset_all()
                return True, "已复位"
            self._busy = True
            self._halt.clear()
            step = self._step_mm
            grip = name.startswith("grip")
            yaw = name.startswith("yaw")
            self._phase = "夹爪动作中" if grip else "运动中"
            if yaw:
                self._message = f"执行中：{LABELS[name]} {YAW_STEP_DEG:g}°"
            elif grip:
                self._message = f"执行中：{LABELS[name]}"
            else:
                self._message = f"执行中：{LABELS[name]} {step:g} mm"
        self._queue.put((name, 0.0 if (grip or yaw) else float(step)))
        return True, self._message.replace("执行中：", "")

    def stop(self):
        with self._lock:
            busy = self._busy
            if not busy:
                self._message = "当前无运动"
                return True, "当前无运动"
            self._halt.set()
            self._message = "急停：运动已中止"
        return True, "已发送停止"

    def camera(self, role: str):
        return None  # 模拟后端由浏览器端 canvas 合成画面

    def close(self):
        self._halt.set()

    # ---------------- 后台执行 ----------------
    def _run(self):
        while True:
            name, value = self._queue.get()
            detail, ok = "", True
            try:
                if name == "grip_set":
                    detail, ok = self._do_grip_to(int(round(value * 10.0)))
                elif name == "grip_close":
                    detail, ok = self._do_grip_to(CLOSED_RAW)
                elif name == "grip_open":
                    detail, ok = self._do_grip_to(OPEN_RAW)
                elif name == "yaw+":
                    detail, ok = self._do_yaw(1.0)
                elif name == "yaw-":
                    detail, ok = self._do_yaw(-1.0)
                else:
                    detail, ok = self._do_move(name, value)
            except Exception as exc:  # 不让工作线程死掉
                detail, ok = f"内部错误：{exc}", False
            with self._lock:
                self._busy = False
                self._halt.clear()
                self._phase = "空闲"
                label = LABELS.get(name, name)
                if ok:
                    self._message = detail
                else:
                    self._message = f"{label} 未完成：{detail}"
                entry = {"t": _now(), "label": label, "ok": ok, "detail": detail}
                self._log.append(entry)
                self._last_action = entry

    def _bounds_for(self):
        b = {k: list(v) for k, v in BOUNDS.items()}
        if self.held:
            b["z"][0] = max(b["z"][0], 15.0 + self._grab_dz)
        return b

    def _do_move(self, name: str, step: float):
        axis = name[0]
        sign = 1.0 if name[1] == "+" else -1.0
        idx = {"x": 0, "y": 1, "z": 2}[axis]
        b = self._bounds_for()
        lo, hi = b[axis]
        with self._lock:
            start = list(self.tcp)
            speed = self.speed_mm_s
        target = list(start)
        want = start[idx] + sign * step
        clamped = min(max(want, lo), hi)
        target[idx] = clamped
        dist = abs(clamped - start[idx])
        label = LABELS[name]
        if dist < 1e-6:
            bound = "上限位" if sign > 0 else "下限位"
            return f"已到{bound}（{axis.upper()}={start[idx]:.0f} mm），未移动", False
        dur = max(0.25, dist / speed)
        t0 = time.monotonic()
        while True:
            if self._halt.is_set():
                break
            frac = min(1.0, (time.monotonic() - t0) / dur)
            ease = frac * frac * (3 - 2 * frac)
            with self._lock:
                pos = [start[i] + (target[i] - start[i]) * ease for i in range(3)]
                self.tcp = pos
                if self.held:
                    self.cube = [pos[0], pos[1], pos[2] - self._grab_dz]
            if frac >= 1.0:
                break
            time.sleep(0.02)
        if self._halt.is_set():
            return "被急停中止", True
        note = ""
        if abs(clamped - want) > 1e-6:
            note = "（已到限位）"
        return f"{axis.upper()} {start[idx]:.0f} → {target[idx]:.0f} mm{note}", True

    def _do_yaw(self, sign: float):
        with self._lock:
            start = self.yaw_deg
        target = ((start + sign * YAW_STEP_DEG + 180.0) % 360.0) - 180.0
        t0 = time.monotonic()
        dur = 0.45
        while True:
            if self._halt.is_set():
                break
            frac = min(1.0, (time.monotonic() - t0) / dur)
            ease = frac * frac * (3 - 2 * frac)
            with self._lock:
                self.yaw_deg = start + (target - start) * ease
            if frac >= 1.0:
                break
            time.sleep(0.02)
        if self._halt.is_set():
            return "被急停中止", True
        return f"Yaw {start:.0f}° → {target:.0f}°", True

    def _do_grip_to(self, target_raw: int):
        target_raw = int(target_raw)
        with self._lock:
            start_raw = self.gripper_raw
        pct = round(target_raw / 10.0)
        if abs(target_raw - start_raw) < 0.5:
            return f"夹爪开度保持 {pct:.0f}%", True
        closing = target_raw <= start_raw
        t0 = time.monotonic()
        was_held = self.held
        released = False
        while True:
            if self._halt.is_set():
                return "被急停中止", True
            frac = min(1.0, (time.monotonic() - t0) / GRIPPER_TIME_S)
            ease = frac * frac * (3 - 2 * frac)
            raw = start_raw + (target_raw - start_raw) * ease
            with self._lock:
                self.gripper_raw = raw
                x, y, z = self.tcp
                if closing and not self.held and raw <= 350:
                    cx, cy, _ = self.cube
                    if abs(x - cx) <= 24 and abs(y - cy) <= 24 and 25 <= z <= 48:
                        self.held = True
                        self._grab_dz = z - self.cube[2]
                if (not closing) and self.held and raw >= 520:
                    self.held = False
                    self.cube[2] = 15.0
                    self.cube[0], self.cube[1] = x, y
                    released = True
            if frac >= 1.0:
                break
            time.sleep(0.02)
        with self._lock:
            self.gripper_raw = float(target_raw)
        if closing:
            if self.held and not was_held:
                return f"夹爪闭合到 {pct:.0f}%，已夹住方块", True
            return f"夹爪闭合到 {pct:.0f}%（未夹到物体）", True
        if released:
            return f"夹爪张开到 {pct:.0f}%，方块已放下", True
        return f"夹爪张开到 {pct:.0f}%", True


if __name__ == "__main__":
    b = MockBackend()
    print(b.state())
    time.sleep(0.1)
    b.close()
