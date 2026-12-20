import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as R
from memory_cell import LIMITS, flange, vector, Rejected


def seed():
    return np.array([0., -1.4, -2.1, -1.3, -1.5, 0.])


def solve(q, xyz, quat):
    rot = R.from_quat(quat)
    def residual(x):
        t = flange(x)
        return np.r_[t[:3, 3]-xyz, (rot.inv()*R.from_matrix(t[:3,:3])).as_rotvec()]
    result = least_squares(residual, vector(q), bounds=tuple(LIMITS.T), max_nfev=100)
    if not result.success or np.linalg.norm(result.fun)>1e-5:
        raise Rejected("no converged local IK")
    return vector(result.x)
