"""Where a held part sits in the hand, measured by the camera.

After the pick the arm turns the hand so the camera sees the part, holds still
and reads the part pose from the pose estimator while the wrist pose comes from
the joints. The part pose relative to the wrist is the in-hand offset.

Pure math, no ROS. Poses are in the pelvis frame; quaternions are (x, y, z, w).
The ratblock's long axis is its x axis, and it looks the same after a 180 deg
turn about its z axis.
"""
import math
from statistics import median


def qnorm(q):
    n = math.sqrt(sum(v * v for v in q))
    if not math.isfinite(n) or n < 1e-9:
        raise ValueError('invalid quaternion')
    return tuple(v / n for v in q)


def qmul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw*bx + ax*bw + ay*bz - az*by,
            aw*by - ax*bz + ay*bw + az*bx,
            aw*bz + ax*by - ay*bx + az*bw,
            aw*bw - ax*bx - ay*by - az*bz)


def qconj(q):
    return (-q[0], -q[1], -q[2], q[3])


def axis_angle(axis, deg):
    n = math.sqrt(sum(v * v for v in axis))
    h = math.radians(deg) / 2.0
    s = math.sin(h) / n
    return (axis[0] * s, axis[1] * s, axis[2] * s, math.cos(h))


def rotate(q, v):
    p = qmul(qmul(q, (v[0], v[1], v[2], 0.0)), qconj(q))
    return p[:3]


def relative(frame_p, frame_q, p, q):
    """Pose (p, q) expressed in the frame (frame_p, frame_q)."""
    inv = qconj(qnorm(frame_q))
    d = tuple(p[i] - frame_p[i] for i in range(3))
    return rotate(inv, d), qnorm(qmul(inv, qnorm(q)))


def compose(frame_p, frame_q, rel_p, rel_q):
    """A pose given in the frame (frame_p, frame_q), back in the parent frame."""
    off = rotate(qnorm(frame_q), rel_p)
    return (tuple(frame_p[i] + off[i] for i in range(3)),
            qnorm(qmul(qnorm(frame_q), rel_q)))


def angle_deg(a, b):
    d = abs(sum(a[i] * b[i] for i in range(4)))
    return math.degrees(2.0 * math.acos(min(1.0, d)))


def flip_z180(q):
    """The same ratblock pose, described turned 180 deg about its own z axis."""
    return qnorm(qmul(q, (0.0, 0.0, 1.0, 0.0)))


def nearest_symmetric(q, ref):
    """q or its 180-deg twin, whichever is closer to ref."""
    twin = flip_z180(q)
    return q if angle_deg(q, ref) <= angle_deg(twin, ref) else twin


def x_axis_heading(q):
    """(yaw of the x axis in the horizontal plane, its tilt above it), deg."""
    x = rotate(q, (1.0, 0.0, 0.0))
    yaw = math.degrees(math.atan2(x[1], x[0]))
    tilt = math.degrees(math.atan2(x[2], math.hypot(x[0], x[1])))
    return yaw, tilt


def summarize(rels):
    """Median position and mean orientation of in-hand samples, with spread.

    rels: list of (p, q). Orientations should already be made consistent
    (nearest_symmetric to one reference). Returns dict.
    """
    if not rels:
        raise ValueError('no samples')
    p = tuple(median(r[0][i] for r in rels) for i in range(3))
    ref = rels[0][1]
    acc = [0.0, 0.0, 0.0, 0.0]
    for _, q in rels:
        s = 1.0 if sum(q[i] * ref[i] for i in range(4)) >= 0 else -1.0
        for i in range(4):
            acc[i] += s * q[i]
    q = qnorm(tuple(acc))
    spread_mm = max(math.dist(r[0], p) for r in rels) * 1000.0
    spread_deg = max(angle_deg(r[1], q) for r in rels)
    return {'p': p, 'q': q, 'n': len(rels),
            'spread_mm': spread_mm, 'spread_deg': spread_deg}


def show_orientation(wrist_q, roll_deg):
    """Wrist orientation turned roll_deg about the hand's own x axis (the
    forearm direction). For the right hand, + turns the palm toward the
    robot's left, i.e. up toward the head camera."""
    return qnorm(qmul(wrist_q, axis_angle((1.0, 0.0, 0.0), roll_deg)))
