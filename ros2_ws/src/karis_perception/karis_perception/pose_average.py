"""Average each part's FoundationPose pose over its last N tracked poses, reset on movement.

A still part gets the mean of its last N poses (less jitter). When a new pose is further than
reset_m / reset_deg from the current average (the part was moved, picked up, or FoundationPose
jumped), or the part was registered again, the window starts over from that pose, so a moving
part is followed without the lag of a long average.

Numpy only (no scipy), so it runs in the perception container as is.
"""
import numpy as np


def mat_to_quat(Rm):
    """3x3 rotation -> quaternion (w, x, y, z), w >= 0."""
    t = np.trace(Rm)
    if t > 0:
        s = np.sqrt(t + 1.0) * 2
        q = [0.25 * s, (Rm[2, 1] - Rm[1, 2]) / s, (Rm[0, 2] - Rm[2, 0]) / s, (Rm[1, 0] - Rm[0, 1]) / s]
    elif Rm[0, 0] > Rm[1, 1] and Rm[0, 0] > Rm[2, 2]:
        s = np.sqrt(1.0 + Rm[0, 0] - Rm[1, 1] - Rm[2, 2]) * 2
        q = [(Rm[2, 1] - Rm[1, 2]) / s, 0.25 * s, (Rm[0, 1] + Rm[1, 0]) / s, (Rm[0, 2] + Rm[2, 0]) / s]
    elif Rm[1, 1] > Rm[2, 2]:
        s = np.sqrt(1.0 + Rm[1, 1] - Rm[0, 0] - Rm[2, 2]) * 2
        q = [(Rm[0, 2] - Rm[2, 0]) / s, (Rm[0, 1] + Rm[1, 0]) / s, 0.25 * s, (Rm[1, 2] + Rm[2, 1]) / s]
    else:
        s = np.sqrt(1.0 + Rm[2, 2] - Rm[0, 0] - Rm[1, 1]) * 2
        q = [(Rm[1, 0] - Rm[0, 1]) / s, (Rm[0, 2] + Rm[2, 0]) / s, (Rm[1, 2] + Rm[2, 1]) / s, 0.25 * s]
    q = np.array(q)
    return q if q[0] >= 0 else -q


def quat_to_mat(q):
    w, x, y, z = q / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def mean_rotation(Rs):
    """Rotation mean: the principal eigenvector of sum(q q^T) (sign-free, exact for small spreads)."""
    Q = np.array([mat_to_quat(Rm) for Rm in Rs])
    w, v = np.linalg.eigh(Q.T @ Q)
    return quat_to_mat(v[:, -1])


def rot_deg(Ra, Rb):
    c = (np.trace(Ra.T @ Rb) - 1) / 2
    return float(np.degrees(np.arccos(np.clip(c, -1.0, 1.0))))


def axis_deg(u, v):
    """Angle between two axis directions [deg]."""
    return float(np.degrees(np.arccos(np.clip(np.dot(u, v), -1.0, 1.0))))


def frame_from_axis(z, x_hint, col):
    """Rotation whose column `col` is z and whose next column is x_hint made orthogonal to z
    (keeps the free angle of a symmetric part steady)."""
    z = z / np.linalg.norm(z)
    x = x_hint - np.dot(x_hint, z) * z
    if np.linalg.norm(x) < 1e-6:                      # hint along the axis: any perpendicular
        x = np.cross(z, [1.0, 0, 0] if abs(z[0]) < 0.9 else [0, 1.0, 0])
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    Rm = np.zeros((3, 3))
    Rm[:, col], Rm[:, (col + 1) % 3], Rm[:, (col + 2) % 3] = z, x, y
    return Rm


class PoseAverager:
    def __init__(self, n=10, reset_m=0.005, reset_deg=6.0):
        """n poses per average; a new pose further than reset_m / reset_deg from the average
        restarts it. update(..., sym_axis=2) for a part symmetric around its CAD z axis (a nut):
        only the position and that axis are averaged and checked; the free angle around the axis
        is kept steady instead of following FoundationPose's arbitrary spin."""
        self.n, self.reset_m, self.reset_deg = int(n), float(reset_m), float(reset_deg)
        self.win = {}        # part id -> list of 4x4 poses (newest last)
        self.avg = {}        # part id -> current averaged 4x4
        self.resets = 0

    def update(self, key, T, mode="track", sym_axis=None):
        """Add the newest pose of part `key`; returns its averaged pose (4x4)."""
        T = np.asarray(T, dtype=np.float64)
        w = self.win.get(key)
        a = self.avg.get(key)
        if a is None:
            turned = False
        elif sym_axis is None:
            turned = rot_deg(a[:3, :3], T[:3, :3]) > self.reset_deg
        else:
            turned = axis_deg(a[:3, sym_axis], T[:3, sym_axis]) > self.reset_deg
        moved = a is not None and (np.linalg.norm(T[:3, 3] - a[:3, 3]) > self.reset_m or turned)
        if w is None or mode != "track" or moved:
            if w is not None:
                self.resets += 1
            w = []
        w.append(T)
        del w[:-self.n]
        out = np.eye(4)
        out[:3, 3] = np.mean([P[:3, 3] for P in w], axis=0)
        if sym_axis is None:
            out[:3, :3] = mean_rotation([P[:3, :3] for P in w]) if len(w) > 1 else T[:3, :3]
        else:
            z = np.mean([P[:3, sym_axis] for P in w], axis=0)
            hint = (a if (a is not None and len(w) > 1) else T)[:3, (sym_axis + 1) % 3]
            out[:3, :3] = frame_from_axis(z, hint, sym_axis)
        self.win[key], self.avg[key] = w, out
        return out

    def window(self, key):
        return len(self.win.get(key, []))

    def keep(self, keys):
        """Forget parts that are no longer tracked."""
        for k in list(self.win):
            if k not in keys:
                del self.win[k], self.avg[k]
