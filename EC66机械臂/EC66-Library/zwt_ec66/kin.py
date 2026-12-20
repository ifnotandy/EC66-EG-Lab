# EC66 运动学（2026-11-06）。读官方 URDF（assets/ec66_description.urdf，sha256 f894f19e…），
# 给安全层用：关节限位/限速、法兰及各关节原点在基座系的位置（米）。
# 有 pinocchio 时用 pinocchio（另给雅可比、质量矩阵）；没有时用纯 numpy 串联链（本机单元测试用），两者在测试里互相对照。
# 角度约定：本模块一律吃「URDF 系弧度」。控制柜读数是度，且某些关节可能与 URDF 差 360° 的整数倍，换算在 safety.py 里做。
from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

URDF_PATH = Path(__file__).resolve().parent.parent / "assets" / "ec66_description.urdf"
ARM_JOINTS = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]
# 官方 URDF 法兰 flan 的惯量是错值（iyy≈1.004、izz≈1.000 kg·m²，法兰只有 0.10 kg），算动力学前换成小值；不影响运动学。
_FLAN_BAD = 'ixx="0.00061835" ixy="0.00024116" ixz="-6.2654E-05" iyy="1.00441" iyz="1.3293E-05" izz="1.000143"'
_FLAN_FIX = 'ixx="5e-05" ixy="0" ixz="0" iyy="5e-05" iyz="0" izz="5e-05"'


def _rpy_to_R(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _axis_angle(axis, th):
    k = np.asarray(axis, float); k = k / np.linalg.norm(k)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(th) * K + (1 - math.cos(th)) * K @ K


def _floats(s):
    return [float(v) for v in s.split()]


class Kin:
    """EC66 运动学。fk_points(q_rad) 返回 {名字: 基座系位置 m}，含 joint3..joint6 原点、flan、tool。"""

    def __init__(self, urdf_path: str | Path = URDF_PATH, use_pinocchio: bool | None = None):
        self.urdf_text = Path(urdf_path).read_text()
        root = ET.fromstring(self.urdf_text)
        self.joints = {}
        for j in root.findall("joint"):
            o = j.find("origin")
            xyz = _floats(o.get("xyz", "0 0 0")) if o is not None else [0, 0, 0]
            rpy = _floats(o.get("rpy", "0 0 0")) if o is not None else [0, 0, 0]
            ax = j.find("axis"); lim = j.find("limit")
            self.joints[j.get("name")] = {
                "type": j.get("type"), "parent": j.find("parent").get("link"), "child": j.find("child").get("link"),
                "xyz": np.array(xyz), "R": _rpy_to_R(*rpy),
                "axis": _floats(ax.get("xyz")) if ax is not None else [0, 0, 0],
                "lower": float(lim.get("lower")) if lim is not None else None,
                "upper": float(lim.get("upper")) if lim is not None else None,
                "velocity": float(lim.get("velocity")) if lim is not None else None}
        self.chain = ["world_joint"] + ARM_JOINTS + ["flan_joint"]
        self.lower_rad = np.array([self.joints[n]["lower"] for n in ARM_JOINTS])
        self.upper_rad = np.array([self.joints[n]["upper"] for n in ARM_JOINTS])
        self.vmax_rad = np.array([self.joints[n]["velocity"] for n in ARM_JOINTS])
        self.pin = None
        if use_pinocchio is not False:
            try:
                import pinocchio as pin  # noqa: F401
                self.pin = pin
            except ImportError:
                if use_pinocchio:
                    raise
        if self.pin is not None:
            fixed = self.urdf_text.replace(_FLAN_BAD, _FLAN_FIX)
            self.model = self.pin.buildModelFromXML(fixed)
            self.data = self.model.createData()
            self.fid_flan = self.model.getFrameId("flan")
            self._fids = {n: self.model.getFrameId(n) for n in ARM_JOINTS[2:]}
            # pinocchio 的 q 顺序与 ARM_JOINTS 一致才可用
            names = [self.model.names[i] for i in range(1, self.model.njoints)]
            assert names == ARM_JOINTS, names

    @property
    def backend(self) -> str:
        return "pinocchio" if self.pin is not None else "numpy"

    # ---- 纯 numpy 串联链 ----
    def _fk_numpy(self, q_rad):
        T = np.eye(4); out = {}; qi = 0
        for name in self.chain:
            j = self.joints[name]
            A = np.eye(4); A[:3, :3] = j["R"]; A[:3, 3] = j["xyz"]
            T = T @ A
            if j["type"] == "revolute":
                Rq = np.eye(4); Rq[:3, :3] = _axis_angle(j["axis"], q_rad[qi]); qi += 1
                T = T @ Rq
            out[name] = T.copy()
        return out

    def fk_flange_T(self, q_rad) -> np.ndarray:
        """法兰位姿 4×4（基座系，米）。"""
        q_rad = np.asarray(q_rad, float)
        if self.pin is not None:
            self.pin.framesForwardKinematics(self.model, self.data, q_rad)
            return self.data.oMf[self.fid_flan].homogeneous.copy()
        return self._fk_numpy(q_rad)["flan_joint"]

    def fk_points(self, q_rad, tool_xyz_m=(0.0, 0.0, 0.0)) -> dict:
        """关键点位置（基座系，米）：joint3..joint6 原点（肘、腕）、法兰原点、工具点（法兰系 tool_xyz）。"""
        q_rad = np.asarray(q_rad, float)
        pts = {}
        if self.pin is not None:
            self.pin.framesForwardKinematics(self.model, self.data, q_rad)
            for n, fid in self._fids.items():
                pts[n] = self.data.oMf[fid].translation.copy()
            Tf = self.data.oMf[self.fid_flan].homogeneous.copy()
        else:
            Ts = self._fk_numpy(q_rad)
            for n in ARM_JOINTS[2:]:
                pts[n] = Ts[n][:3, 3].copy()
            Tf = Ts["flan_joint"]
        pts["flan"] = Tf[:3, 3].copy()
        pts["tool"] = Tf[:3, :3] @ np.asarray(tool_xyz_m, float) + Tf[:3, 3]
        return pts

    def jacobian_flange(self, q_rad):
        """法兰几何雅可比（6×6，LOCAL_WORLD_ALIGNED），需要 pinocchio。"""
        pin = self.pin
        if pin is None:
            raise RuntimeError("雅可比需要 pinocchio")
        q_rad = np.asarray(q_rad, float)
        pin.computeJointJacobians(self.model, self.data, q_rad)
        pin.updateFramePlacements(self.model, self.data)
        return pin.getFrameJacobian(self.model, self.data, self.fid_flan, pin.ReferenceFrame.LOCAL_WORLD_ALIGNED)

    def mass_matrix(self, q_rad):
        """关节空间质量矩阵（URDF 惯量，法兰惯量已修正；不含转子反射惯量），需要 pinocchio。"""
        if self.pin is None:
            raise RuntimeError("质量矩阵需要 pinocchio")
        M = self.pin.crba(self.model, self.data, np.asarray(q_rad, float))
        return np.triu(M) + np.triu(M, 1).T
