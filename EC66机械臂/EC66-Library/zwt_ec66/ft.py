# ATI Mini45 六维力传感器读取（2026-11-06）。只收不发。
# 现场实测：工控机 192.168.1.11 以 UDP 把逗号分隔的数（Fx,Fy,Fz[N], Tx,Ty,Tz[N·m]，已去零偏）推到上位机 8001 端口。
# 同门原版（本地端口 8000）每包 6 个数、约 32 Hz；我们的 ZwtFT（本地端口 8010，源码 ipc_ft/ZwtFT.cs）每包末尾多一个序号、目标 100 Hz。
# 同一时刻 8001 只能有一个进程绑定：实验室 lerobot 采集脚本在跑时，这里会绑定失败（直接报错，不抢）。
from __future__ import annotations

import socket
import threading
import time

import numpy as np


class FTReceiver(threading.Thread):
    def __init__(self, port: int = 8001, clock=time.perf_counter):
        super().__init__(daemon=True)
        self.clock = clock
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("", port))           # 端口被占用会在这里抛 OSError
        self.sock.settimeout(0.2)
        self.lock = threading.Lock()
        self.latest = None                   # np.array(6)
        self.packet_timestamp_ns = None
        self.read_timestamp_ns = None
        self.t_latest = None                 # 本机时钟
        self.n = 0
        self.n_bad = 0
        self.src = None
        self.seq = None                      # 我们的 ZwtFT 每包带序号；同门原版没有
        self.n_gap = 0                       # 序号不连续次数（丢包）
        self.n_src_switch = 0                # 来源地址变化次数（>0 说明有两个程序在发）
        self._halt = False

    def run(self):
        while not self._halt:
            try:
                d, a = self.sock.recvfrom(1024)
            except socket.timeout:
                continue
            except OSError:
                break
            try:
                f = d.decode().strip().split(",")
                if len(f) not in (6, 7):
                    raise ValueError
                v = np.array(f[:6], dtype=float)
                seq = int(f[6]) if len(f) == 7 else None
                if not np.all(np.isfinite(v)): raise ValueError
            except (ValueError, UnicodeDecodeError):
                self.n_bad += 1
                continue
            with self.lock:
                if self.src is not None and a != self.src:
                    self.n_src_switch += 1        # 两个转发程序同时在发，数据会交错
                if seq is not None and self.seq is not None and seq != self.seq + 1:
                    self.n_gap += 1
                self.latest, self.t_latest, self.src, self.seq = v, self.clock(), a, seq
                self.packet_timestamp_ns = time.time_ns()
                self.n += 1

    def read(self):
        """返回 (6 维数组或 None, 距最新一包的秒数或 None)。"""
        with self.lock:
            if self.latest is None:
                return None, None
            self.read_timestamp_ns = self.packet_timestamp_ns
            return self.latest.copy(), self.clock() - self.t_latest

    def baseline(self, seconds: float = 0.5, min_packets: int = 5):
        """静止时取一段平均作为基线（臂静止、夹爪不夹东西时调用）。收不到足够的包就抛异常。"""
        buf = []; last_n = -1; t_end = self.clock() + seconds
        while self.clock() < t_end:
            with self.lock:
                if self.n != last_n and self.latest is not None:
                    buf.append(self.latest.copy()); last_n = self.n
            time.sleep(0.005)
        if len(buf) < min_packets:
            raise RuntimeError(f"力传感器 {seconds}s 内只收到 {len(buf)} 包（要求 ≥{min_packets}）")
        b = np.asarray(buf)
        return b.mean(0), b.std(0), len(buf)

    def stop(self):
        self._halt = True
        try:
            self.sock.close()
        except OSError:
            pass


def _rotvec_to_R(rv):
    rv = np.asarray(rv, float); th = float(np.linalg.norm(rv))
    if th < 1e-12:
        return np.eye(3)
    k = rv / th; K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(th) * K + (1 - np.cos(th)) * K @ K


class GravityModel:
    """腕部负载（夹爪等）重力在传感器上产生的读数：F = w·g_s，T = c × F，g_s = (R_flange(q)·R_mount)^T·(0,0,-1)。
    参数来自静止多姿态拟合（config/ft_gravity_*.json）。运行时只用「当前姿态 − 起跑姿态」的差，去零偏置 F0/T0 不用。"""

    def __init__(self, params: dict, kin):
        self.kin = kin
        self.Rm = _rotvec_to_R(params["mount_rotvec"])
        self.w = float(params["w_N"])
        self.c = np.asarray(params["com_sensor_m"], float)
        self.params = params

    @classmethod
    def load(cls, path, kin):
        import json
        with open(path) as f:
            return cls(json.load(f), kin)

    def sensor_to_base(self, q_urdf_deg) -> np.ndarray:
        return self.kin.fk_flange_T(np.radians(np.asarray(q_urdf_deg, float)[:6]))[:3, :3] @ self.Rm

    def wrench(self, q_urdf_deg) -> np.ndarray:
        R = self.sensor_to_base(q_urdf_deg)
        F = self.w * (R.T @ np.array([0.0, 0.0, -1.0]))
        return np.r_[F, np.cross(self.c, F)]
