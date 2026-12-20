"""Aligned-depth lookup at a model-chosen normalized pixel. Pure, read-only.

Coordinates: normalized u right 0..1000, v down 0..1000, (0,0) top-left.
Returns the depth at that pixel plus camera-frame xyz (x right, y down, z forward, metres).
"""
import math
import numpy as np

U_MAX = 1000.0
VALID_MIN_MM = 120.0
VALID_MAX_MM = 4000.0
MIN_VALID_FRACTION = 0.6
PATCH_RADIUS = 2


def _num(x):
    return isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x)


def pixel_from_uv(u, v, width, height):
    """Map normalized u,v to integer pixel. Raises ValueError(reason) on bad input."""
    if not (_num(u) and _num(v)):
        raise ValueError("uv_not_number")
    if not (0 <= u <= U_MAX and 0 <= v <= U_MAX):
        raise ValueError("uv_out_of_range")
    x = int(round((width - 1) * float(u) / U_MAX))
    y = int(round((height - 1) * float(v) / U_MAX))
    return x, y


def query(depth_mm, K, u, v, *, radius=PATCH_RADIUS,
          valid_min_mm=VALID_MIN_MM, valid_max_mm=VALID_MAX_MM,
          min_valid_fraction=MIN_VALID_FRACTION,
          age_ms=None, max_age_ms=10000.0):
    """Never raises on bad model input; returns ok False with a reason string."""
    out = {"ok": False, "reason": None, "u": u, "v": v, "pixel": None,
           "depth_mm": None, "xyz_camera_m": None, "valid_fraction": None,
           "neighborhood_median_mm": None, "radius": radius}
    if age_ms is not None:
        if not _num(age_ms) or age_ms < 0 or age_ms > max_age_ms:
            out["reason"] = "stale_frame"
            return out
    depth = np.asarray(depth_mm)
    if depth.ndim != 2 or depth.size == 0:
        out["reason"] = "bad_depth_shape"
        return out
    k = np.asarray(K, dtype=float)
    if k.shape != (3, 3) or not np.isfinite(k).all() or k[0, 0] <= 0 or k[1, 1] <= 0:
        out["reason"] = "bad_intrinsics"
        return out
    h, w = depth.shape
    try:
        px, py = pixel_from_uv(u, v, w, h)
    except ValueError as exc:
        out["reason"] = str(exc)
        return out
    out["pixel"] = [px, py]

    x0, x1 = max(0, px - radius), min(w, px + radius + 1)
    y0, y1 = max(0, py - radius), min(h, py + radius + 1)
    patch = depth[y0:y1, x0:x1].astype(np.float64)
    valid = np.isfinite(patch) & (patch > valid_min_mm) & (patch < valid_max_mm)
    fraction = float(valid.mean())
    out["valid_fraction"] = round(fraction, 4)

    center = float(depth[py, px])
    if not (math.isfinite(center) and valid_min_mm < center < valid_max_mm):
        out["reason"] = "depth_hole" if center <= valid_min_mm else "depth_out_of_range"
        if valid.any():
            out["neighborhood_median_mm"] = round(float(np.median(patch[valid])), 2)
        return out
    if fraction < min_valid_fraction:
        out["reason"] = "neighborhood_sparse"
        return out

    z_m = center / 1000.0
    fx, fy, cx, cy = k[0, 0], k[1, 1], k[0, 2], k[1, 2]
    out.update(
        ok=True,
        depth_mm=round(center, 2),
        xyz_camera_m=[round((px - cx) * z_m / fx, 6), round((py - cy) * z_m / fy, 6), round(z_m, 6)],
        neighborhood_median_mm=round(float(np.median(patch[valid])), 2),
    )
    return out
