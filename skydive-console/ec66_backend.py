"""EC66 + EG 真机后端（实验室 Ubuntu 上运行，由 bridge_main.py 加载）。

依赖实验室环境：numpy、pyserial、zwt_ec66（EC66-Library/zwt_ec66）、可选 pyrealsense2 + opencv。
动作：
  - 夹爪 0x54 移动到 0–1000（0 夹紧 / 1000 张开），也支持任意开度百分比
  - 机械臂笛卡尔点动与绕 Z 偏航：控制柜读数 -> IK -> 透明传输（tt_*）逐点下发

⚠️ 未现场验证：透明传输时序、关节角与 URDF 的符号/零位对应、工具偏移、限位与速度都未经实机确认。
   必须在实验室由熟悉 EC66 的操作员监督下先空载低速验证。急停请优先使用实体急停按钮。
"""
from __future__ import annotations

import math
import sys
import threading
import time
from collections import deque
from pathlib import Path

LABELS = {
    "x+": "前进 +X", "x-": "后退 −X",
    "y+": "左移 +Y", "y-": "右移 −Y",
    "z+": "上升 +Z", "z-": "下降 −Z",
    "yaw+": "左转 +Yaw", "yaw-": "右转 −Yaw",
    "grip_close": "夹取（闭合夹爪）", "grip_open": "松开（张开夹爪）",
    "grip_set": "夹爪开度设定",
    "stop": "急停停止",
}

SERIALS = {"high": "036522071980", "wrist": "046122250226"}
OPEN_RAW, CLOSED_RAW = 1000, 0  # 实测：0=夹紧闭合，1000=张开
YAW_STEP_DEG = 15.0
SPEED_LIMITS = (5.0, 100.0)


def _now() -> str:
    return time.strftime("%H:%M:%S")


def _rotvec_from_R(R):
    """3x3 旋转矩阵 -> 旋转向量（numpy 版）。"""
    import numpy as np
    tr = float(R[0, 0] + R[1, 1] + R[2, 2])
    c = max(-1.0, min(1.0, (tr - 1.0) / 2.0))
    theta = math.acos(c)
    vee = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]], float)
    if theta < 1e-6:
        return 0.5 * vee
    if math.pi - theta < 1e-4:
        # 接近 180°：取对角元素求轴
        axis = np.sqrt(np.maximum((np.diag(R) + 1.0) / 2.0, 0.0))
        return axis * theta
    return vee / (2.0 * math.sin(theta)) * theta


def _rpy_to_R(rx, ry, rz):
    """控制柜常见 ZYX 欧拉（yaw-pitch-roll）假设，仅用于把工具偏移转到基座系；未现场核对。"""
    import numpy as np
    cx, sx = math.cos(rx), math.sin(rx)
    cy, sy = math.cos(ry), math.sin(ry)
    cz, sz = math.cos(rz), math.sin(rz)
    Rx = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])
    Ry = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
    Rz = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


class _RsCamera(threading.Thread):
    """单路 RealSense 彩色流 -> 最新 JPEG 快照。失败时记录 error。"""

    def __init__(self, serial: str):
        super().__init__(daemon=True, name=f"cam-{serial[-4:]}")
        self.serial = serial
        self._lock = threading.Lock()
        self._jpeg = None
        self._stamp = 0.0
        self.error = None
        self._stop = threading.Event()

    def run(self):
        try:
            import cv2
            import numpy as np
            import pyrealsense2 as rs
        except Exception as exc:  # 缺依赖
            self.error = f"缺少相机依赖：{exc}"
            return
        pipe = None
        try:
            cfg = rs.config()
            cfg.enable_device(self.serial)
            cfg.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 15)
            pipe = rs.pipeline()
            pipe.start(cfg)
            self.error = None
            while not self._stop.is_set():
                frames = pipe.wait_for_frames(2000)
                color = frames.get_color_frame()
                if not color:
                    continue
                img = np.asanyarray(color.get_data())
                ok, buf = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
                if ok:
                    with self._lock:
                        self._jpeg = buf.tobytes()
                        self._stamp = time.time()
                self._stop.wait(0.02)
        except Exception as exc:
            self.error = f"相机打开/取流失败：{exc}"
        finally:
            if pipe is not None:
                try:
                    pipe.stop()
                except Exception:
                    pass

    def jpeg(self):
        with self._lock:
            return self._jpeg, self._stamp

    def alive(self) -> bool:
        return self.error is None and time.time() - self._stamp < 3.0

    def close(self):
        self._stop.set()


class Ec66Backend:
    name = "ec66"
    label = "EC66 真机"

    def __init__(self, lib_path, robot_ip="192.168.1.200", robot_port=8055,
                 gripper_port="/dev/ttyUSB0", gripper_id=1,
                 tool_xyz=(0.0, 0.0, 0.0), speed_mm_s=30.0, enable_cameras=True):
        lib_path = str(Path(lib_path).resolve())
        if lib_path not in sys.path:
            sys.path.insert(0, lib_path)
        import numpy as np  # noqa: F401  缺依赖时尽早报错
        from zwt_ec66.elite import EliteClient
        from zwt_ec66.kin import Kin

        self.elite_cls = EliteClient
        self.kin = Kin(use_pinocchio=False)
        self.robot_ip, self.robot_port = robot_ip, robot_port
        self.gripper_port, self.gripper_id = gripper_port, gripper_id
        self.tool_xyz = tuple(float(v) for v in tool_xyz)
        self.speed_mm_s = min(max(float(speed_mm_s), SPEED_LIMITS[0]), SPEED_LIMITS[1])

        self._arm_lock = threading.RLock()   # 保护控制柜 socket（非线程安全）
        self._lock = threading.RLock()       # 保护本对象状态字段
        self.elite = None
        self.gripper = None
        self.gripper_error = None
        self._stop_evt = threading.Event()
        self._halt = threading.Event()
        self._busy = False
        self._phase = "空闲"
        self._step_mm = 40
        self._message = "正在连接控制柜…"
        self._log: deque = deque(maxlen=40)
        self._last_action = None
        self._cache = {"joints_deg": None, "tcp_mm": None, "rpys_deg": None, "robot_state": None,
                       "robot_mode": None, "servo": None, "collision": None}
        self._connected = False
        self._read_error = None

        self._cams = {}
        if enable_cameras:
            for role, serial in SERIALS.items():
                cam = _RsCamera(serial)
                cam.start()
                self._cams[role] = cam

        self._connect_arm()
        self._last_grip_try = 0.0
        self._connect_gripper()
        self._queue: "list[tuple[str, float]]" = []
        self._queue_lock = threading.Lock()
        self._reader = threading.Thread(target=self._read_loop, name="ec66-reader", daemon=True)
        self._reader.start()
        self._queue_thread = threading.Thread(target=self._queue_loop, name="ec66-queue", daemon=True)
        self._queue_thread.start()

    # ---------------- 连接 ----------------
    def _connect_arm(self):
        try:
            c = self.elite_cls(self.robot_ip, self.robot_port, timeout=0.8, allow_arm=True)
            c.connect()
            c.arm()
            with self._arm_lock:
                self.elite = c
            return True
        except Exception as exc:
            self._read_error = f"控制柜连接失败：{exc}"
            return False

    def _connect_gripper(self):
        try:
            from zwt_ec66.gripper import Gripper
            g = Gripper(self.gripper_port, self.gripper_id, allow_arm=True)
            g.arm()
            self.gripper = g
            self.gripper_error = None
        except Exception as exc:
            self.gripper = None
            self.gripper_error = f"夹爪连接失败：{exc}"

    # ---------------- 读取循环 ----------------
    def _read_loop(self):
        while not self._stop_evt.is_set():
            try:
                with self._arm_lock:
                    if self.elite is None:
                        if not self._connect_arm():
                            time.sleep(0.8)
                            continue
                    e = self.elite
                    joints = e.joints()
                    pose = e.flange_pose()
                    state = e.robot_state()
                    mode = e.robot_mode()
                    servo = e.servo_status()
                    coll = e.collision_state()
                pose = self._pose_list(pose)
                tcp = self._flange_to_tcp(pose)
                rpy = [math.degrees(pose[3]), math.degrees(pose[4]), math.degrees(pose[5])]
                with self._lock:
                    self._cache = {"joints_deg": joints, "tcp_mm": tcp, "rpys_deg": rpy,
                                   "robot_state": state, "robot_mode": mode, "servo": servo,
                                   "collision": coll}
                    self._connected = True
                    self._read_error = None
                if self.gripper is None and time.monotonic() - self._last_grip_try > 2.0:
                    self._last_grip_try = time.monotonic()
                    self._connect_gripper()
                if self.gripper is not None:
                    try:
                        gs = self.gripper.state()
                        with self._lock:
                            self._cache["gripper_state"] = gs
                            self.gripper_error = None
                    except Exception as exc:
                        with self._lock:
                            self.gripper_error = f"夹爪读取失败：{exc}"
            except Exception as exc:
                with self._lock:
                    self._connected = False
                    self._read_error = f"读取失败：{exc}"
                with self._arm_lock:
                    if self.elite is not None:
                        try:
                            self.elite.close()
                        except Exception:
                            pass
                        self.elite = None
                time.sleep(0.5)
            self._stop_evt.wait(0.15)

    @staticmethod
    def _pose_list(pose):
        if isinstance(pose, (list, tuple)) and len(pose) >= 6:
            return [float(v) for v in pose[:6]]
        if isinstance(pose, dict):
            keys = ("x", "y", "z", "rx", "ry", "rz")
            alt = ("x", "y", "z", "a", "b", "c")
            for ks in (keys, alt):
                if all(k in pose for k in ks):
                    return [float(pose[k]) for k in ks]
            vals = [v for v in pose.values() if isinstance(v, (int, float))]
            if len(vals) >= 6:
                return [float(v) for v in vals[:6]]
        raise ValueError(f"无法解析法兰位姿：{pose!r}")

    def _flange_to_tcp(self, pose):
        if self.tool_xyz == (0.0, 0.0, 0.0):
            return [pose[0], pose[1], pose[2]]
        import numpy as np
        R = _rpy_to_R(pose[3], pose[4], pose[5])
        t = R @ np.array(self.tool_xyz, float)
        return [pose[0] + float(t[0]), pose[1] + float(t[1]), pose[2] + float(t[2])]

    # ---------------- 状态 ----------------
    def capabilities(self):
        return {"motion": True, "gripper": True, "cameras": "snapshot"}

    def warning(self):
        return "真机 SSH：运动未现场验证，需操作员在场，优先使用实体急停"

    def state(self):
        with self._lock:
            c = dict(self._cache)
            connected, err = self._connected, self._read_error
            gs = c.get("gripper_state")
            gerr = self.gripper_error
            busy, phase, msg = self._busy, (self._phase if self._busy else "空闲"), self._message
            last = self._last_action
            log = list(self._log)[-8:][::-1]
            speed = round(self.speed_mm_s, 1)
        gtext, graw = "—", None
        if gs:
            graw = int(gs.get("position", 0))
            gtext = gs.get("motion_state_text") or "—"
        elif gerr:
            gtext = gerr
        rs = c.get("robot_state")
        from_states = {0: "停止", 1: "暂停", 2: "急停", 3: "运行", 4: "报警", 5: "碰撞"}
        mode_text = {0: "示教", 1: "运行", 2: "远程"}.get(c.get("robot_mode"), "模式?")
        if not connected:
            robot_text = "未连接"
        elif c.get("collision") not in (0, None):
            robot_text = f"碰撞告警({c.get('collision')})"
        else:
            robot_text = f"{mode_text}·{from_states.get(rs, f'状态{rs}')}"
        rpy = c.get("rpys_deg")
        return {
            "backend": self.name,
            "backend_label": self.label,
            "capabilities": self.capabilities(),
            "warning": self.warning(),
            "connected": connected,
            "busy": busy,
            "phase": phase,
            "tcp_mm": c.get("tcp_mm"),
            "rpy_deg": [round(v, 2) for v in rpy] if rpy else None,
            "yaw_deg": round(rpy[2], 2) if rpy else None,
            "yaw_step_deg": YAW_STEP_DEG,
            "joints_deg": [round(float(v), 2) for v in (c.get("joints_deg") or [])] or None,
            "gripper": {"raw": graw, "percent": None if graw is None else int(round(graw / 10.0)),
                        "text": gtext},
            "held": None,
            "object_mm": None,
            "step_mm": self._step_mm,
            "speed_mm_s": speed,
            "message": msg if connected or self._read_error is None else self._read_error,
            "read_error": err,
            "last_action": last,
            "log": log,
            "server_time": _now(),
            "robot_state_text": robot_text,
            "robot_mode_text": mode_text if connected else "—",
            "servo_on": c.get("servo"),
            "collision": c.get("collision"),
            "readonly": False,
            "cams_ok": {role: cam.alive() for role, cam in self._cams.items()},
            "cams_error": {role: cam.error for role, cam in self._cams.items() if cam.error},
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
            if not self._connected:
                return False, "控制柜未连接"
            if self._busy:
                return False, "正在执行上一步，请稍候再点"
            self._busy = True
            self._halt.clear()
            self._phase = "夹爪动作中"
            self._message = f"执行中：夹爪开度 → {p:.0f}%"
        with self._queue_lock:
            self._queue.append(("grip_set", p))
        return True, f"夹爪开度 → {p:.0f}%"

    def camera(self, role: str):
        cam = self._cams.get(role)
        if cam is None:
            raise KeyError("没有该相机")
        jpeg, stamp = cam.jpeg()
        if jpeg is None or time.time() - stamp > 3.0:
            raise LookupError(cam.error or "相机暂无画面")
        return jpeg, "image/jpeg"

    # ---------------- 动作入口 ----------------
    def action(self, name: str):
        if name not in LABELS:
            return False, f"未知动作：{name}"
        if name == "stop":
            return self.stop()
        with self._lock:
            if not self._connected:
                return False, "控制柜未连接"
            if self._busy:
                return False, "正在执行上一步，请稍候再点"
            if name == "grip_set":
                return False, "夹爪开度请用 /api/gripper 指定百分比"
            self._busy = True
            self._halt.clear()
            step = self._step_mm
            grip = name.startswith("grip")
            yaw = name.startswith("yaw")
            self._phase = "夹爪动作中" if grip else "运动中"
            if yaw:
                self._message = f"执行中：{LABELS[name]} {YAW_STEP_DEG:g}°"
                tail = f" {YAW_STEP_DEG:g}°"
            elif grip:
                self._message = f"执行中：{LABELS[name]}"
                tail = ""
            else:
                self._message = f"执行中：{LABELS[name]} {step:g} mm"
                tail = f" {step:g} mm"
        with self._queue_lock:
            self._queue.append((name, float(step)))
        return True, LABELS[name] + tail

    def stop(self):
        self._halt.set()
        with self._queue_lock:
            self._queue.clear()
        try:
            with self._arm_lock:
                if self.elite is not None:
                    self.elite.stop()
            ok, msg = True, "已发送停止"
        except Exception as exc:
            ok, msg = False, f"停止发送失败：{exc}"
        with self._lock:
            self._message = msg
        return ok, msg

    def close(self):
        self._stop_evt.set()
        self._halt.set()
        for cam in self._cams.values():
            cam.close()
        with self._arm_lock:
            if self.elite is not None:
                try:
                    self.elite.close()
                except Exception:
                    pass
        if self.gripper is not None:
            try:
                self.gripper.close()
            except Exception:
                pass

    # ---------------- 队列与执行 ----------------
    def _queue_loop(self):
        while not self._stop_evt.is_set():
            with self._queue_lock:
                job = self._queue.pop(0) if self._queue else None
            if job is None:
                time.sleep(0.02)
                continue
            name, value = job
            ok, detail = True, ""
            try:
                if name == "grip_set":
                    detail, ok = self._do_gripper(int(round(value * 10.0)))
                elif name == "grip_close":
                    detail, ok = self._do_gripper(CLOSED_RAW)
                elif name == "grip_open":
                    detail, ok = self._do_gripper(OPEN_RAW)
                else:
                    detail, ok = self._do_jog(name, value)
            except Exception as exc:
                ok, detail = False, f"异常：{exc}"
                try:
                    with self._arm_lock:
                        if self.elite is not None:
                            self.elite.stop()
                except Exception:
                    pass
            with self._lock:
                self._busy = False
                self._phase = "空闲"
                self._message = detail if ok else f"{LABELS[name]} 未完成：{detail}"
                entry = {"t": _now(), "label": LABELS[name], "ok": ok, "detail": detail}
                self._log.append(entry)
                self._last_action = entry

    def _do_gripper(self, target_raw: int):
        if self.gripper is None:
            return (self.gripper_error or "夹爪未连接"), False
        self.gripper.move(target_raw)
        time.sleep(0.4)
        pos = None
        try:
            pos = self.gripper.position()
        except Exception:
            pass
        tail = f"，位置读数 {pos}" if pos is not None else ""
        pct = round(target_raw / 10.0)
        return f"夹爪已移动到 {pct:.0f}%（0x54 -> {target_raw}）" + tail, True

    # ---------------- 推理与点动 ----------------
    def _norm_deg(self, q_deg, lower_rad, upper_rad):
        """把控制柜关节角（度）映射到 URDF 弧度，并折到离当前值最近的限位分支内。"""
        out = []
        for d, lo, hi in zip(q_deg, lower_rad, upper_rad):
            base = math.radians(d)
            cands = [base + 2 * math.pi * k for k in range(-2, 3)]
            ok = [c for c in cands if lo <= c <= hi]
            out.append(min(ok, key=lambda c: abs(c - base)) if ok else base)
        return out

    def _ik(self, q0, T_target, iters=80):
        """阻尼最小二乘 IK（数值雅可比），目标为法兰位姿 4x4。"""
        import numpy as np
        lower = self.kin.lower_rad + math.radians(1.0)
        upper = self.kin.upper_rad - math.radians(1.0)
        q = np.clip(np.asarray(q0, float), lower, upper)
        eps = 1e-5
        for _ in range(iters):
            T = self.kin.fk_flange_T(q)
            ep = T_target[:3, 3] - T[:3, 3]
            er = _rotvec_from_R(T_target[:3, :3] @ T[:3, :3].T)
            err = np.r_[ep, er]
            if np.linalg.norm(ep) < 2e-4 and np.linalg.norm(er) < 2e-3:
                return q
            J = np.zeros((6, 6))
            for i in range(6):
                dq = np.zeros(6); dq[i] = eps
                Tp = self.kin.fk_flange_T(q + dq)
                J[:3, i] = (Tp[:3, 3] - T[:3, 3]) / eps
                J[3:, i] = _rotvec_from_R(Tp[:3, :3] @ T[:3, :3].T) / eps
            dq = J.T @ np.linalg.solve(J @ J.T + 1e-3 * np.eye(6), err)
            n = np.linalg.norm(dq)
            if n > 0.3:
                dq *= 0.3 / n
            q = np.clip(q + dq, lower, upper)
        raise RuntimeError("IK 未收敛，已拒绝运动")

    def _do_jog(self, name: str, step: float):
        import numpy as np
        is_yaw = name.startswith("yaw")
        sign = 1.0 if name.endswith("+") else -1.0
        axis = None if is_yaw else {"x": 0, "y": 1, "z": 2}[name[0]]
        with self._arm_lock:
            e = self.elite
            if e is None:
                return "控制柜未连接", False
            joints_deg = e.joints()
            pose = self._pose_list(e.flange_pose())
            if e.collision_state() not in (0, None):
                return "存在碰撞告警，拒绝运动", False
            mode = e.robot_mode()
            if mode != 2:
                return f"控制柜不在远程模式（当前 {mode}：0示教/1运行/2远程），请切到远程后再试", False
            if e.robot_state() not in (0, 3):   # 0 停止 / 3 运行；急停、报警、碰撞都拒绝
                return f"控制柜状态不允许运动（getRobotState={e.robot_state()}），拒绝运动", False

        q0 = self._norm_deg(joints_deg, self.kin.lower_rad, self.kin.upper_rad)
        T0 = self.kin.fk_flange_T(q0)
        # 自检：URDF 正解应接近控制柜报告的法兰位姿，否则说明模型/零点不一致，拒绝运动
        if np.linalg.norm(T0[:3, 3] * 1000.0 - np.array(pose[:3])) > 15.0:
            return "运动学模型与控制柜法兰位姿不一致（>15 mm），已拒绝运动", False

        T_target = T0.copy()
        if is_yaw:
            # 绕基座系 +Z 轴旋转：+Yaw 从上往下看逆时针
            ang = math.radians(sign * YAW_STEP_DEG)
            ca, sa = math.cos(ang), math.sin(ang)
            Rz = np.array([[ca, -sa, 0.0], [sa, ca, 0.0], [0.0, 0.0, 1.0]])
            T_target[:3, :3] = Rz @ T0[:3, :3]
        else:
            T_target[axis, 3] += sign * step / 1000.0
        try:
            q_target = self._ik(q0, T_target)
        except RuntimeError as exc:
            return str(exc), False

        # 安全阈值：目标附近关节限位、单步关节变化
        margin = math.radians(2.0)
        if np.any(q_target < self.kin.lower_rad + margin) or np.any(q_target > self.kin.upper_rad - margin):
            return "目标接近关节限位，已拒绝运动", False
        dq_deg = np.degrees(q_target - np.array(q0))
        max_dq = 45.0 if is_yaw else 30.0
        if np.max(np.abs(dq_deg)) > max_dq:
            return f"单步关节变化过大（{np.max(np.abs(dq_deg)):.1f}°），已拒绝运动", False

        dist = YAW_STEP_DEG if is_yaw else abs(step)
        dur = max(0.35, dist / self.speed_mm_s)
        n = max(2, int(dur / 0.01))
        q_start_ctrl = np.array(joints_deg, float)

        def ctrl_deg(q_urdf):
            # 假设控制柜角度与 URDF 角度同向、仅差整数圈：增量直接叠加到起始控制柜读数
            return (q_start_ctrl + np.degrees(np.asarray(q_urdf) - np.array(q0))).tolist()

        with self._arm_lock:
            if self.elite is None:
                return "控制柜未连接", False
            if not self.elite.tt_init(40.0, 10.0, 0.3):
                return "透明传输初始化被拒绝", False
            self.elite.tt_set_current(q_start_ctrl.tolist())

        sent = 0
        for k in range(1, n + 1):
            if self._halt.is_set():
                break
            s = k / n
            ease = s * s * (3 - 2 * s)
            qk = np.array(q0) + (q_target - np.array(q0)) * ease
            with self._arm_lock:
                if self.elite is None:
                    break
                self.elite.tt_put(ctrl_deg(qk))
                if k % 10 == 0 and self.elite.collision_state() not in (0, None):
                    self._halt.set()
                    break
            sent = k
            time.sleep(0.01)

        with self._arm_lock:
            try:
                if self.elite is not None:
                    self.elite.tt_clear()
            except Exception:
                pass
        note = f"（{sent}/{n} 点）"
        if self._halt.is_set():
            return "被急停中止" + note, True
        if is_yaw:
            return f"Yaw {sign * YAW_STEP_DEG:+.0f}° 已下发" + note, True
        return f"{name[0].upper()} {sign * step:+.0f} mm 已下发" + note, True


if __name__ == "__main__":
    # 自检：仅尝试连接并打印一次状态，不下发任何运动指令
    default_lib = Path(__file__).resolve().parent.parent / "EC66机械臂" / "EC66-Library"
    b = Ec66Backend(default_lib, enable_cameras=False)
    time.sleep(2.0)
    print(b.state())
    b.close()
