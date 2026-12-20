"""Offline EC66 contract fixture. No hardware imports, sockets or dispatch."""
import json
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent                      # RUA实验室/
PROJECT = ROOT.parent                   # 项目根
ARM = PROJECT / "EC66机械臂"
MODEL = ET.parse(ARM / "EC66-Library/assets/ec66_description.urdf").getroot()
CHAIN = [MODEL.find(f"joint[@name='joint{i}']") for i in range(1, 7)]
LIMITS = np.array([[float(j.find("limit").get(k)) for k in ("lower", "upper")] for j in CHAIN])


class Rejected(ValueError):
    pass


def vector(q):
    a = np.asarray(q)
    if a.shape != (6,) or a.dtype.kind not in "fiu" or not np.isfinite(a).all():
        raise Rejected("expected six finite radians")
    if np.any(a < LIMITS[:, 0]) or np.any(a > LIMITS[:, 1]):
        raise Rejected("outside URDF limits")
    return a.astype(float)


def rotation(axis, angle):
    x, y, z = axis
    s = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + np.sin(angle)*s + (1-np.cos(angle))*(s@s)


def frames(q):
    """base_link to flan, metres. No TCP offset."""
    t = np.eye(4)
    for joint, angle in zip(CHAIN + [MODEL.find("joint[@name='flan_joint']")], [*vector(q), 0]):
        origin = joint.find("origin")
        r, p, y = map(float, origin.get("rpy").split())
        x_axis, y_axis, z_axis = np.eye(3)
        step = np.eye(4)
        step[:3, 3] = np.fromstring(origin.get("xyz"), sep=" ")
        step[:3, :3] = rotation(z_axis, y) @ rotation(y_axis, p) @ rotation(x_axis, r)
        if joint.get("type") == "revolute":
            axis = np.fromstring(joint.find("axis").get("xyz"), sep=" ")
            step[:3, :3] = step[:3, :3] @ rotation(axis, angle)
        t = t @ step
        yield t

def flange(q):
    return list(frames(q))[-1]


def arm(mapping):
    if set(mapping) != {"arm"}:
        raise Rejected("expected only arm")
    return mapping["arm"]


class MemoryCell:
    def __init__(self, q, opening):
        self._q = vector(q)
        self._opening = check_opening(opening)
        self._owner = None

    def take_over(self, arms, *, mode, gripper_limits):
        if tuple(arms) != ("arm",) or self._owner is not None:
            raise Rejected("invalid arm or busy")
        if mode not in ("hold", "float") or gripper_limits:
            raise Rejected("only normalized fixture; pass empty limits")
        self._owner = Held(self, mode)
        return self._owner

    def disable_all(self):
        self._owner = None

    def observe(self):
        return {"offline": True, "q_rad": self._q.tolist(), "opening": self._opening,
                "owned": self._owner is not None, "grasp_success": None}


def check_opening(value):
    if isinstance(value, bool) or not isinstance(value, (int, float, np.integer, np.floating)) or not 0 <= value <= 1:
        raise Rejected("expected normalized opening")
    return float(value)


class Held:
    arms = ("arm",)

    def __init__(self, cell, mode):
        self._cell = cell
        self._mode = mode

    def alive(self):
        return {"arm": self._cell._owner is self}

    def _check(self, moving=False):
        if not self.alive()["arm"] or (moving and self._mode != "hold"):
            raise Rejected("inactive handle or float mode")

    def joints(self):
        self._check()
        return {"arm": self._cell._q.copy()}

    def command(self, targets):
        self._check(True)
        self._cell._q = vector(arm(targets))

    def grip(self, openings):
        self._check(True)
        self._cell._opening = check_opening(arm(openings))
        return {"arm": self._cell._opening}

    def set_mode(self, mode):
        self._check()
        if mode not in ("hold", "float"):
            raise Rejected("unknown mode")
        self._mode = mode

    def alerts(self):
        self._check()
        return []

    def release(self):
        if self.alive()["arm"]:
            self._cell.disable_all()


def compare_snapshot():
    sample = json.loads((ARM / "EC66-EG/snapshot.json").read_text(encoding="utf-8-sig"))
    raw = np.deg2rad(sample["joints"])
    # Periodicity applies to geometry only. Never normalize command inputs.
    q = (raw + np.pi) % (2*np.pi) - np.pi
    xyz = flange(q)[:3, 3]*1000
    ref = sample["flange_pose"][:3]
    return {"timestamp": sample["time"], "raw_deg": sample["joints"],
            "geometry_only_deg": np.rad2deg(q).tolist(), "urdf_mm": xyz.tolist(),
            "controller_mm": ref, "distance_mm": float(np.linalg.norm(xyz-ref))}


if __name__ == "__main__":
    cell = MemoryCell(np.zeros(6), 1.0)
    held = cell.take_over(("arm",), mode="hold", gripper_limits={})
    held.command({"arm": np.full(6, 0.01)})
    held.grip({"arm": 0.5})
    held.release()
    print(json.dumps({"snapshot_comparison": compare_snapshot(), "synthetic_demo": cell.observe()}, indent=2))

