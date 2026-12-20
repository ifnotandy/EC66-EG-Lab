# 因时 EG 电动夹爪（2026-11-06）。串口 115200，下行帧 EB 90 | ID | 长度 | 命令 | 数据… | 校验（ID 起累加取低 8 位）；
# 上行帧 EE 16 | ID | 长度 | 命令 | 数据… | 校验。位置 0–1000。
# 安全设计：只读命令 0xD9（读位置）、0x41（读状态）随时可用；0x54（移动到位置）必须先 arm()；
#   0x12（写开口限位）、0x04（改 ID）等任何其他命令一律拒绝；构造时不扫描、不写任何东西
#   （实验室 GripperController 构造时会对 ID 1–254 逐个发 0x12，所以不用它）。
# 0x41 回包按探针原始回包 ee1601084102001e17036400e8 核过：长度 0x08 = 命令 1 + 数据 7，
#   数据依次为 运动状态 1B、故障 1B、温度 1B（℃）、当前位置 2B（低字节在前）、设定力 2B（低字节在前），
#   即 状态 0x02、故障 0x00、30 ℃、位置 0x0317=791（与 0xD9 读到的 791 一致）、设定力 0x0064=100；校验 0xE8 正确。
from __future__ import annotations

import time

READ_CMDS = {0xD9: 8, 0x41: 13}      # 命令 -> 回包总长
ARMED_CMDS = {0x54: 7}
FORBIDDEN_CMDS = {0x12, 0x04}         # 写限位、改 ID：任何情况都不发
# 运动状态码含义（因时 EG 协议，推定，待手册核）
MOTION_STATE = {0: "松开到位（最大开口）", 1: "闭合到位（最小开口）", 2: "停止（中间位置）",
                3: "闭合中", 4: "松开中", 5: "闭合中遇物停止"}


class GripperError(RuntimeError):
    pass


def checksum(b) -> int:
    return sum(b[2:]) & 0xFF


def build_frame(gid: int, cmd: int, data: bytes = b"") -> bytes:
    if cmd in FORBIDDEN_CMDS:
        raise GripperError(f"命令 0x{cmd:02X} 被禁止（写限位/改 ID）")
    if not 1 <= gid <= 254:
        raise GripperError("ID 须在 1–254")
    b = [0xEB, 0x90, gid, len(data) + 1, cmd] + list(data)
    b.append(checksum(b))
    return bytes(b)


def check_reply(r: bytes, gid: int, cmd: int, n: int) -> bytes:
    if len(r) != n:
        raise GripperError(f"0x{cmd:02X} 回包长度 {len(r)} ≠ {n}：{r.hex()}")
    if r[0] != 0xEE or r[1] != 0x16 or r[2] != gid or r[4] != cmd:
        raise GripperError(f"0x{cmd:02X} 回包头/ID/命令不符：{r.hex()}")
    if r[3] != n - 5:
        raise GripperError(f"0x{cmd:02X} 回包长度字段 {r[3]} 不符：{r.hex()}")
    if checksum(r[:-1]) != r[-1]:
        raise GripperError(f"0x{cmd:02X} 回包校验错：{r.hex()}")
    return r[5:-1]


def parse_state(r: bytes, gid: int = 1) -> dict:
    d = check_reply(r, gid, 0x41, 13)
    return {"motion_state": d[0], "motion_state_text": MOTION_STATE.get(d[0], "未知"),
            "fault": d[1], "temperature_C": d[2], "position": d[3] | (d[4] << 8),
            "force_setting": d[5] | (d[6] << 8)}


def parse_position(r: bytes, gid: int = 1) -> int:
    d = check_reply(r, gid, 0xD9, 8)
    return d[0] | (d[1] << 8)


class Gripper:
    def __init__(self, port: str = "/dev/ttyUSB0", gid: int = 1, timeout: float = 0.05, allow_arm: bool = False):
        import serial
        self.gid, self.allow_arm, self._armed = gid, allow_arm, False
        self.ser = serial.Serial(port, 115200, timeout=timeout)

    def close(self):
        if self.ser.is_open:
            self.ser.close()

    def arm(self):
        if not self.allow_arm:
            raise GripperError("此夹爪对象以只读方式构造，不能 arm()")
        self._armed = True

    def disarm(self):
        self._armed = False

    def _ask(self, cmd: int, data: bytes = b"") -> bytes:
        if cmd in READ_CMDS:
            n = READ_CMDS[cmd]
        elif cmd in ARMED_CMDS:
            if not self._armed:
                raise GripperError(f"未 arm()，拒绝发送 0x{cmd:02X}")
            n = ARMED_CMDS[cmd]
        else:
            raise GripperError(f"命令 0x{cmd:02X} 不在白名单")
        self.ser.reset_input_buffer()
        self.ser.write(build_frame(self.gid, cmd, data))
        return self.ser.read(n)

    def position(self) -> int:
        return parse_position(self._ask(0xD9), self.gid)

    def state(self) -> dict:
        raw = self._ask(0x41)
        s = parse_state(raw, self.gid)
        s["raw_hex"] = raw.hex()
        return s

    def move(self, target: int):
        """移动到 0–1000（需 arm）。回包 7 字节，按通用格式只核头与校验。"""
        target = int(target)
        if not 0 <= target <= 1000:
            raise GripperError("目标位置须在 0–1000")
        r = self._ask(0x54, bytes([target & 0xFF, (target >> 8) & 0xFF]))
        check_reply(r, self.gid, 0x54, 7)
        return True


def main():
    import argparse, json
    ap = argparse.ArgumentParser(description="夹爪只读：读位置与状态")
    ap.add_argument("--port", default="/dev/ttyUSB0"); ap.add_argument("--id", type=int, default=1)
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    g = Gripper(a.port, a.id)
    try:
        out = {"time": time.strftime("%Y-%m-%d %H:%M:%S"), "port": a.port, "id": a.id,
               "position": g.position(), "state": g.state()}
    finally:
        g.close()
    s = json.dumps(out, ensure_ascii=False, indent=1)
    print(s)
    if a.out:
        open(a.out, "w").write(s)



# ---------------- 遥操用：后台线程 + 扳机映射（11-07） ----------------
import threading  # noqa: E402

OPEN, CLOSED = 1000, 0


def trigger_to_target(trigger: float) -> int:
    """扳机 0（松）→ 全开 1000；扳机 1（按到底）→ 全闭 0；中间按比例。"""
    x = min(1.0, max(0.0, float(trigger)))
    return int(round(OPEN * (1.0 - x)))


class GripperWorker(threading.Thread):
    """后台线程：按 rate_hz 把最新目标发给夹爪（与上次发出的差 < deadband 不发；端点 0/1000 一定发），
    每 pos_every_s 读一次位置；全部记日志。串口读写都在这里，主循环只调 set_target()，不阻塞 100 Hz 透传。
    gripper 须已 arm()。"""

    def __init__(self, gripper, rate_hz=25.0, deadband=20, pos_every_s=0.2, clock=time.perf_counter, resend_enabled=False, resend_interval_s=1.0):
        super().__init__(daemon=True)
        self.g, self.dt, self.db, self.pos_every = gripper, 1.0 / rate_hz, deadband, pos_every_s
        import math
        if not math.isfinite(resend_interval_s) or resend_interval_s <= 0:
            raise ValueError("resend_interval_s must be finite and positive")
        self.resend_enabled = bool(resend_enabled)
        self.resend_interval_s = float(resend_interval_s)
        self.last_send_time = None
        self.clock = clock
        self._target = None
        self._lock = threading.Lock()
        self._halt = threading.Event()
        self.last_sent = None
        self.position_snapshot = None
        self.last_pos = -1
        self.log = []          # (t, target 或 -1, sent 或 -1, pos 或 -1)
        self.n_fail = 0
        self.last_error = None

    def set_target(self, x):
        with self._lock:
            self._target = None if x is None else int(min(OPEN, max(CLOSED, round(x))))

    def run(self):
        t_pos = -1e9
        while not self._halt.is_set():
            t = self.clock()
            with self._lock:
                tgt = self._target
            sent = -1
            if tgt is not None and (self.last_sent is None or abs(tgt - self.last_sent) >= self.db
                                    or (tgt in (OPEN, CLOSED) and tgt != self.last_sent)
                                    or (self.resend_enabled and self.last_send_time is not None
                                        and t - self.last_send_time >= self.resend_interval_s)):
                try:
                    self.g.move(tgt); self.last_sent = sent = tgt; self.last_send_time = self.clock()
                except Exception as e:
                    self.n_fail += 1; self.last_error = repr(e)
            pos = -1
            if t - t_pos >= self.pos_every:
                t_pos = t
                try:
                    pos = self.g.position(); self.last_pos = pos
                    self.position_snapshot = (pos, time.time_ns(), self.clock())
                except Exception as e:
                    self.last_error = repr(e)
            self.log.append((t, -1 if tgt is None else tgt, sent, pos))
            rem = self.dt - (self.clock() - t)
            if rem > 0:
                self._halt.wait(rem)

    def stop(self):
        self._halt.set()
        if self.is_alive():
            self.join(timeout=1.0)

    def log_array(self):
        import numpy as np
        return np.asarray(self.log, float).reshape(-1, 4)


if __name__ == "__main__":
    main()
