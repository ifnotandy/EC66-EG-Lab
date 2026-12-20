# 艾利特 EC66 控制柜 JSON-RPC 客户端（2026-11-06）。端口 8055，一行一条 JSON。
# 安全设计：
#   1. 方法分三类：READ（只读，随时可调）、ARMED（会让臂动或改状态，必须先 arm()）、其余一律拒绝（move*/setSpeed/cmd_set_* 等本包不暴露）。
#   2. arm() 本身还要构造时 allow_arm=True 才能用；演练（dry-run）构造时不给，arm() 直接抛异常。
#   3. 按请求 id 配对回包，超时迟到的旧回包丢弃，避免把旧回包当成新指令的结果。
# 不调用实验室 EliteRobot.connect()（它会自动上使能）。
from __future__ import annotations

import json
import socket
import time

READ_METHODS = frozenset({
    "getSoftVersion", "getRobotState", "getRobotMode", "getServoStatus", "getMotorStatus",
    "getRobotPos", "getRobotPose", "getMotorSpeed", "getRobotTorques", "getCollisionState",
    "getCurrentCoord", "get_base_flange_pose", "get_transparent_transmission_state",
    "getTcpPos", "getPayload", "getCentreMass", "getJointVersion",
    "positiveKinematic",   # 纯计算（关节角→位姿），不改状态
})
ARMED_METHODS = frozenset({
    "set_servo_status", "syncMotorStatus", "clearAlarm",
    "transparent_transmission_init", "tt_set_current_servo_joint",
    "tt_put_servo_joint_to_buf", "tt_clear_servo_joint_buf", "stop",
})
# getRobotState 取值（艾利特文档）：0 停止 1 暂停 2 急停 3 运行 4 报警 5 碰撞
ROBOT_STATE = {0: "停止", 1: "暂停", 2: "急停", 3: "运行", 4: "报警", 5: "碰撞"}
BAD_ROBOT_STATES = frozenset({2, 4, 5})
ROBOT_MODE = {0: "示教", 1: "运行", 2: "远程"}
N_PROTO = 8   # 协议里关节数组固定 8 个，6 轴补 0


class EliteError(RuntimeError):
    pass


class NotArmedError(EliteError):
    pass


class EliteClient:
    def __init__(self, ip: str = "192.168.1.200", port: int = 8055, timeout: float = 1.0, allow_arm: bool = False):
        self.ip, self.port, self.timeout = ip, port, timeout
        self.allow_arm = allow_arm
        self._armed = False
        self._sock = None
        self._buf = b""
        self._id = 0
        self.calls = []          # (method, t) 记录：测试和事后核对用

    # ---- 连接 ----
    def connect(self):
        if self._sock is None:
            self._sock = socket.create_connection((self.ip, self.port), timeout=self.timeout)
            self._sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        return self

    def close(self):
        if self._sock is not None:
            try:
                self._sock.close()
            finally:
                self._sock = None

    def __enter__(self):
        return self.connect()

    def __exit__(self, *exc):
        self.disarm(); self.close()

    # ---- 上锁 / 解锁 ----
    @property
    def armed(self) -> bool:
        return self._armed

    def arm(self):
        if not self.allow_arm:
            raise NotArmedError("此客户端以只读方式构造（allow_arm=False），不能 arm()")
        self._armed = True

    def disarm(self):
        self._armed = False

    # ---- 底层 ----
    def call(self, method: str, params=None, timeout: float | None = None):
        if method in ARMED_METHODS:
            if not self._armed:
                raise NotArmedError(f"未 arm()，拒绝发送 {method}")
        elif method not in READ_METHODS:
            raise EliteError(f"{method} 不在本客户端白名单内（只读或已列出的透传指令）")
        if self._sock is None:
            raise EliteError("未连接")
        self._id += 1
        rid = self._id
        req = {"jsonrpc": "2.0", "method": method, "params": params if params else [], "id": rid}
        self.calls.append((method, time.monotonic()))
        self._sock.settimeout(timeout if timeout is not None else self.timeout)
        self._sock.sendall((json.dumps(req) + "\n").encode())
        while True:
            line = self._readline()
            j = json.loads(line)
            if j.get("id") == rid:
                break
            # 其他 id：前面超时请求的迟到回包，丢弃
        if "error" in j:
            raise EliteError(f"{method} 控制柜返回错误：{j['error']}")
        r = j.get("result")
        if isinstance(r, str):
            try:
                r = json.loads(r)
            except ValueError:
                pass
        return r

    def _readline(self) -> bytes:
        while b"\n" not in self._buf:
            chunk = self._sock.recv(65536)   # 超时抛 socket.timeout
            if not chunk:
                raise EliteError("控制柜断开")
            self._buf += chunk
        line, self._buf = self._buf.split(b"\n", 1)
        return line

    # ---- 只读 ----
    def joints(self, timeout: float | None = None):
        """当前关节角（度，控制柜读数，6 个）。"""
        r = self.call("getRobotPos", timeout=timeout)
        if not isinstance(r, list) or len(r) < 6:
            raise EliteError(f"getRobotPos 回包异常：{r!r}")
        return [float(v) for v in r[:6]]

    def robot_state(self) -> int:
        return int(self.call("getRobotState"))

    def robot_mode(self) -> int:
        return int(self.call("getRobotMode"))

    def servo_status(self) -> bool:
        return bool(self.call("getServoStatus"))

    def motor_status(self) -> bool:
        return bool(self.call("getMotorStatus"))

    def collision_state(self) -> int:
        return int(self.call("getCollisionState"))

    def tt_state(self) -> int:
        return int(self.call("get_transparent_transmission_state"))

    def flange_pose(self):
        """法兰在基座系的位姿 [x,y,z(mm), rx,ry,rz(rad)]，与当前工具号无关。"""
        return self.call("get_base_flange_pose")

    def robot_pose(self):
        """当前工具号 TCP 在当前坐标系的位姿（受工具号影响）。"""
        return self.call("getRobotPose")

    def tcp(self, tool_num: int):
        return self.call("getTcpPos", {"tool_num": int(tool_num)})

    def fk_controller(self, q_deg):
        q = list(map(float, q_deg))[:6] + [0.0] * (N_PROTO - 6)
        return self.call("positiveKinematic", {"targetPos": q})

    def snapshot(self) -> dict:
        """只读状态快照（演练前后各一次，核对没被改）。单项出错（如非远程模式下查透传状态）记成字符串，不中断。"""
        out = {"t": time.strftime("%Y-%m-%d %H:%M:%S")}
        for k, f in (("robot_state", self.robot_state), ("robot_mode", self.robot_mode),
                     ("servo_status", self.servo_status), ("motor_status", self.motor_status),
                     ("collision_state", self.collision_state), ("tt_state", self.tt_state),
                     ("joints_deg", self.joints), ("flange_pose", self.flange_pose), ("robot_pose", self.robot_pose)):
            try:
                out[k] = f()
            except EliteError as e:
                out[k] = f"err: {e}"
        if isinstance(out["joints_deg"], str):
            raise EliteError(f"读不到关节角：{out['joints_deg']}")
        return out

    # ---- 需要 arm() 的（本任务不调用）----
    def tt_init(self, lookahead_ms: float, sample_time_ms: float, smoothness: float):
        if not (10 <= lookahead_ms <= 1000 and 2 <= sample_time_ms <= 100 and 0 <= smoothness <= 1):
            raise EliteError("透传参数越界：lookahead 10–1000 ms，t 2–100 ms，smoothness 0–1")
        return bool(self.call("transparent_transmission_init",
                              {"lookahead": float(lookahead_ms), "t": float(sample_time_ms), "smoothness": float(smoothness)}))

    def tt_set_current(self, q_deg):
        q = list(map(float, q_deg))[:6] + [0.0] * (N_PROTO - 6)
        return bool(self.call("tt_set_current_servo_joint", {"targetPos": q}))

    def tt_put(self, q_deg):
        q = list(map(float, q_deg))[:6] + [0.0] * (N_PROTO - 6)
        return bool(self.call("tt_put_servo_joint_to_buf", {"targetPos": q}))

    def tt_clear(self):
        return bool(self.call("tt_clear_servo_joint_buf", {"clear": 0}, timeout=1.0))

    def stop(self):
        return bool(self.call("stop", timeout=1.0))
