from __future__ import annotations
import os, select, threading, time

KEYS = {b"\x1b[A": "start", b"\x1bOA": "start", b"\x1b[C": "save", b"\x1bOC": "save",
        b"\x1b[D": "discard", b"\x1bOD": "discard", b"q": "stop", b"Q": "stop"}


def parse_keys(buf: bytes):
    """把读到的字节切成命令；返回 (命令列表, 剩下的不完整前缀)。不认识的字节丢掉。"""
    cmds = []; i = 0
    while i < len(buf):
        if buf[i:i + 1] == b"\x1b":
            seq = buf[i:i + 3]
            if len(seq) < 3:
                return cmds, buf[i:]
            if seq in KEYS:
                cmds.append(KEYS[seq])
            i += 3
            continue
        ch = buf[i:i + 1]
        if ch in KEYS:
            cmds.append(KEYS[ch])
        i += 1
    return cmds, b""


class Controls(threading.Thread):
    """50 Hz：终端按键（stdin，有终端时切 cbreak，Ctrl-C 照常生效）+ Quest 右手柄 A（下标 2）/B（下标 3）上升沿。
    A：没在录 = 开录，在录 = 保存；B：在录 = 作废，没在录无作用。同一按钮两次触发至少隔 0.3 s。"""

    def __init__(self, rec, quest=None, hand="right", stdin_fd=None, poll_hz=50.0, min_gap_s=0.3,
                 max_age_s=0.5, clock=time.perf_counter):
        super().__init__(daemon=True, name="rec-controls")
        self.rec, self.quest, self.hand = rec, quest, hand
        self.fd = stdin_fd
        self.period, self.min_gap, self.max_age, self.clock = 1.0 / poll_hz, min_gap_s, max_age_s, clock
        self._halt = threading.Event()
        self._tty_old = None
        self._prev = {2: None, 3: None}
        self._last_fire = {2: -1e9, 3: -1e9}
        self.n_events = {"key": 0, "quest_A": 0, "quest_B": 0}

    def _setup_tty(self):
        if self.fd is None:
            return
        try:
            if os.isatty(self.fd):
                import termios
                import tty
                self._tty_old = termios.tcgetattr(self.fd)
                tty.setcbreak(self.fd)              # 保留 ISIG：Ctrl-C 仍发 SIGINT
        except Exception:
            self._tty_old = None

    def restore_tty(self):
        if self._tty_old is not None:
            import termios
            try:
                termios.tcsetattr(self.fd, termios.TCSADRAIN, self._tty_old)
            except Exception:
                pass
            self._tty_old = None

    def poll_quest(self):
        if self.quest is None:
            return
        s = self.quest.read(self.hand)
        if s is None or s[4] is None or s[4] > self.max_age:
            return
        b = s[2]
        for idx, name in ((2, "A"), (3, "B")):
            pressed = len(b) > idx and float(b[idx]) > 0.5
            prev = self._prev[idx]; self._prev[idx] = pressed
            if prev is None or not pressed or prev:
                continue
            t = self.clock()
            if t - self._last_fire[idx] < self.min_gap:
                continue
            self._last_fire[idx] = t
            self.n_events[f"quest_{name}"] += 1
            if idx == 2:
                self.rec.command("toggle", "Quest A")
            elif self.rec.recording():
                print("手柄 B：已请求作废当前录制。", flush=True)
                self.rec.command("discard", "Quest B")
            else:
                print("手柄 B：当前没有正在录制的回合。", flush=True)

    def run(self):
        self._setup_tty()
        pend = b""
        try:
            while not self._halt.is_set():
                t = self.clock()
                if self.fd is not None:
                    try:
                        r, _, _ = select.select([self.fd], [], [], 0)
                        if r:
                            data = os.read(self.fd, 64)
                            if data:
                                cmds, pend = parse_keys(pend + data)
                                for c in cmds:
                                    self.n_events["key"] += 1; self.rec.command(c, "终端按键")
                            else:
                                self.fd = None          # stdin 关闭
                    except (OSError, ValueError):
                        self.fd = None
                try:
                    self.poll_quest()
                except Exception:
                    pass
                rem = self.period - (self.clock() - t)
                if rem > 0:
                    self._halt.wait(rem)
        finally:
            self.restore_tty()

    def stop(self):
        self._halt.set()
        if self.is_alive():
            self.join(timeout=1.0)
        self.restore_tty()
