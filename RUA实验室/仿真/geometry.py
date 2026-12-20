"""Archived RGB-D -> approximate flange geometry. No transport or hardware."""
import importlib.util
import json
import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as R
from scipy.spatial.distance import cdist
from memory_cell import ROOT, ARM, LIMITS, flange, frames, vector, Rejected

DATA = ROOT / "实机" / "白块实机准备-1216"
TCP = 0.230  # historical hypothesis only
spec = importlib.util.spec_from_file_location("archived_vision", DATA / "analyze.py")
vision = importlib.util.module_from_spec(spec)
spec.loader.exec_module(vision)


def scene():
    centers, heights, scatter = [], [], []
    for name in ("burst", "validation"):
        with np.load(DATA / (name + ".npz"), allow_pickle=False) as data:
            t = data["base_from_camera"]
            if str(data["serial"]) != "036522071980" or not np.isfinite(t).all():
                raise Rejected("invalid calibration source")
            samples = [vision.localize(im, z, data["K"], t)
                       for im, z in zip(data["rgb"], data["depth_mm"])]
            if len(samples) != 15:
                raise Rejected("incomplete archive")
            pts = np.array([s["sample_camera_mm"] for s in samples])
            center = np.median(pts, axis=0)
            scatter.append(float(np.percentile(np.linalg.norm(pts-center, axis=1), 95)))
            centers.append((t @ np.r_[center, 1])[:3])
            # Intersect mask rays with a horizontal plane at the estimated block top.
            y, x = np.where(vision.select(data["rgb"][0]))
            rays = t[:3,:3] @ np.linalg.solve(data["K"], np.vstack((x,y,np.ones_like(x))))
            xy = (t[:2,3,None]+rays[:2]*(centers[-1][2]-t[2,3])/rays[2]).T
            rect = cv2.minAreaRect(xy.astype("float32"))
            angle = float(np.deg2rad(rect[2]))
            heights.extend(s["surface_above_table_mm"] for s in samples)
    drift = float(np.linalg.norm(centers[0]-centers[1]))
    height = float(np.median(heights))
    if not np.isfinite([*scatter, drift, height]).all() or max(scatter)>5 or drift>5 or not 20<height<70:
        raise Rejected("archive inconsistent")
    return dict(frames=30, yaw_rad=angle, top_m=(np.mean(centers, axis=0)/1000).tolist(),
                height_m=height/1000, scatter_mm=scatter, drift_mm=drift)


def seed():
    sample = json.loads((ARM/"EC66-EG/snapshot.json").read_text(encoding="utf-8-sig"))
    return vector((np.deg2rad(sample["joints"])+np.pi)%(2*np.pi)-np.pi)


def solve(q, xyz, quat):
    rot = R.from_quat(quat)
    def residual(x):
        t = flange(x)
        return np.r_[t[:3, 3]-xyz, (rot.inv()*R.from_matrix(t[:3,:3])).as_rotvec()]
    result = least_squares(residual, vector(q), bounds=tuple(LIMITS.T), max_nfev=100)
    if not result.success or np.linalg.norm(result.fun)>1e-5:
        raise Rejected("no converged local IK")
    return vector(result.x)


def screen(q, table):
    chain = list(frames(q))
    points = np.array([np.zeros(3)] + [t[:3,3] for t in chain])
    tip = points[-1] + TCP*chain[-1][:3,2]
    if not np.isfinite(table) or min(points[2:,2]) < table+0.04 or tip[2] < table+0.005:
        raise Rejected("table proxy")
    points = np.vstack([points,tip])
    links = np.linspace(points[:-1], points[1:], 41, axis=1)
    for i, a in enumerate(links):
        for b in links[i+2:]:
            if cdist(a,b).min() < 0.08:
                raise Rejected("self proximity proxy")


def check_path(q, target, table):
    count = max(2, int(np.ceil(np.max(np.abs(target-q))/0.015))+1)
    for x in np.linspace(q, target, count):
        screen(vector(x), table)
    return count


def plan(s):
    top = np.array(s["top_m"])
    table = top[2]-s["height_m"]
    q = seed()
    candidates = []
    for i in range(4):
        yaw = s["yaw_rad"] + i*np.pi/2
        quat = R.from_euler("xyz", [np.pi, 0, yaw]).as_quat().tolist()
        try:
            approach = solve(q, top+[0,0,TCP+.05], quat)
            check_path(q, approach, table)
            bottom = solve(approach, top+[0,0,TCP-s["height_m"]/2], quat)
            check_path(approach, bottom, table)
            candidates.append((float(np.linalg.norm(approach-q)+2*np.linalg.norm(bottom-approach)), quat))
        except Rejected:
            continue
    if not candidates:
        raise Rejected("no candidate passed proxy checks")
    quat = min(candidates)[1]
    def pose(z):
        return dict(arm="right", position_m=(top+[0,0,TCP+z]).tolist(), orientation_xyzw=quat)
    return table, [("open",dict(arm="right",gripper=1.)), ("approach",pose(.05)),
                   ("descend",pose(-s["height_m"]/2)), ("close",dict(arm="right",gripper=0.)),
                   ("lift",pose(.05))]
