"""KARIS_TAG_V1: the AprilTag on the right wrist (tagStandard41h12, 42.3 mm, id 0)
seen by the head camera, used to correct the camera's pose estimates.

The perception turns camera-frame poses into pelvis with TF pelvis->d435_link (the
robot model, live waist joints) and a fixed, nominal camera mount. A mount error
of one degree is about 1 cm at the tray, and it changes with where the tray is in
the picture, so a fixed place offset only fitted the robot's stance of the day.

'tagcalib' shows the tag to the camera in a few arm poses above the work area and
solves two rigid transforms at once (least squares on the tag corners):
    C  correction in pelvis: true = C * perceived   (camera mount + local arm error)
    Y  tag in the wrist frame (right_wrist_yaw_link)
so that C * T_pelvis_tag(camera) = T_pelvis_wrist(FK) * Y for every pose. C is then
applied to every object pose the planner receives.

The detector (pupil-apriltags) lives in /tmp/karis_pylib inside the container,
appended to sys.path last so its own numpy cannot shadow the system one.
"""
import json
import math
import sys
import time

import numpy as np

TAG_FAMILY = 'tagStandard41h12'
TAG_ID = 0
# The detector's tag size for tagStandard41h12 is the black border square: the
# middle 5 of the 9 cells. The whole tag is 42.3 mm, so 42.3 * 5 / 9 = 23.5 mm.
# (0.0423 made every distance 1.8x too long, 2026-12-14.)
TAG_SIZE_M = 0.0423 * 5.0 / 9.0
PYLIB = '/tmp/karis_pylib'
IMAGE_TOPIC = '/g1/head_camera/color/image_raw/compressed'
INFO_TOPIC = '/g1/head_camera/color/camera_info'
# The perception's camera mount (karis_bringup robot_model.launch.py): d435_link ->
# head_camera_color_optical_frame, xyz (0, 0.015, 0), yaw -90 deg, roll -90 deg.
# Checked 2026-12-14: with it our pelvis poses equal /karis/object_poses_base to 0.1 mm.
MOUNT_XYZ = (0.0, 0.015, 0.0)
CALIB_FILE = '/tmp/g1_tag_calib.json'
HALF = TAG_SIZE_M / 2.0
CORNERS = np.array([[-HALF, -HALF, 0, 1], [HALF, -HALF, 0, 1], [HALF, HALF, 0, 1],
                    [-HALF, HALF, 0, 1], [0, 0, 0, 1]], dtype=float).T


def quat_to_mat(x, y, z, w):
    n = math.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def mat_to_quat(m):
    from scipy.spatial.transform import Rotation
    return tuple(float(v) for v in Rotation.from_matrix(m).as_quat())


def transform(t, q):
    T = np.eye(4)
    T[:3, :3] = quat_to_mat(*q)
    T[:3, 3] = t
    return T


def tf_matrix(tf_buffer, parent, child):
    from rclpy.time import Time
    tf = tf_buffer.lookup_transform(parent, child, Time())
    t, r = tf.transform.translation, tf.transform.rotation
    return transform((t.x, t.y, t.z), (r.x, r.y, r.z, r.w))


def mount_matrix():
    # yaw -90 about z, then roll -90 about x (static_transform_publisher order: yaw pitch roll)
    cz, sz = math.cos(-math.pi / 2), math.sin(-math.pi / 2)
    cx, sx = math.cos(-math.pi / 2), math.sin(-math.pi / 2)
    Rz = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]])
    Rx = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])
    T = np.eye(4)
    T[:3, :3] = Rz @ Rx
    T[:3, 3] = MOUNT_XYZ
    return T


def params_to_T(p):
    from scipy.spatial.transform import Rotation
    T = np.eye(4)
    T[:3, :3] = Rotation.from_rotvec(p[:3]).as_matrix()
    T[:3, 3] = p[3:6]
    return T


def T_to_params(T):
    from scipy.spatial.transform import Rotation
    return np.concatenate([Rotation.from_matrix(T[:3, :3]).as_rotvec(), T[:3, 3]])


def solve(A_list, P_list, O_list):
    """A_i: pelvis->wrist (FK). P_i: pelvis->optical (nominal chain). O_i: optical->tag
    as detected with TAG_SIZE_M. As a check of the tag size a scale s is solved too: the
    true tag translation is s * O_i's. Find C, Y, s with C P_i O_i(s) = A_i Y.
    Returns C, Y, s, per-sample errors (mm) without C (best Y, s) and with."""
    from scipy.optimize import least_squares
    A = [np.asarray(a) for a in A_list]
    P = [np.asarray(p) for p in P_list]
    O = [np.asarray(o) for o in O_list]

    def B(i, sc):
        o = O[i].copy()
        o[:3, 3] *= sc
        return P[i] @ o

    def corners(sc):
        c = CORNERS.copy()
        c[:3] *= sc
        return c

    def resid(p, fix_c=False):
        sc = p[-1]
        C = np.eye(4) if fix_c else params_to_T(p[:6])
        Y = params_to_T(p[-7:-1])
        k = corners(sc)
        return np.concatenate([((C @ B(i, sc) - A[i] @ Y) @ k)[:3].ravel()
                               for i in range(len(A))])

    best = None
    for s0 in (0.8, 1.0, 1.2):  # several starts
        Y0 = T_to_params(np.linalg.inv(A[0]) @ B(0, s0))
        fit = least_squares(resid, np.concatenate([np.zeros(6), Y0, [s0]]))
        if best is None or fit.cost < best.cost:
            best = fit
    C, Y, sc = params_to_T(best.x[:6]), params_to_T(best.x[6:12]), float(best.x[12])
    nofix = least_squares(lambda q: resid(np.concatenate([np.zeros(6), q]), True),
                          best.x[6:])
    Yb, sb = params_to_T(nofix.x[:6]), float(nofix.x[6])

    def errs(Cm, Ym, s_):
        return [float(np.linalg.norm(((Cm @ B(i, s_) - A[i] @ Ym) @ corners(s_))[:3, 4]) * 1000)
                for i in range(len(A))]
    return C, Y, sc, errs(np.eye(4), Yb, sb), errs(C, Y, sc), Yb


SAMPLES_FILE = '/tmp/g1_tag_samples.json'


def save_samples(A, P, O):
    with open(SAMPLES_FILE, 'w') as f:
        json.dump({'time': time.time(), 'A': [np.asarray(a).tolist() for a in A],
                   'P': [np.asarray(p).tolist() for p in P],
                   'O': [np.asarray(o).tolist() for o in O]}, f)


def save(C, Y, info):
    data = {'C': np.asarray(C).tolist(), 'Y': np.asarray(Y).tolist(), 'time': time.time(),
            'Y_raw': np.asarray(info.pop('Y_raw', Y)).tolist(),
            'scale': float(info.get('scale', 1.0))}
    data.update(info)
    with open(CALIB_FILE, 'w') as f:
        json.dump(data, f, indent=1)


def load(max_age_s):
    try:
        with open(CALIB_FILE) as f:
            data = json.load(f)
    except (OSError, ValueError):
        return None
    if time.time() - float(data.get('time', 0)) > max_age_s:
        return None
    data['C'] = np.array(data['C'])
    data['Y'] = np.array(data['Y'])
    data['Y_raw'] = np.array(data.get('Y_raw', data['Y']))
    data['scale'] = float(data.get('scale', 1.0))
    return data


def correct_pose(C, pose, xy_only=False):
    """Apply C (pelvis) to a geometry_msgs Pose in place (xy_only: only x and y)."""
    p, q = pose.position, pose.orientation
    if xy_only:
        moved = C @ np.array([p.x, p.y, p.z, 1.0])
        p.x, p.y = float(moved[0]), float(moved[1])
        return
    T = C @ transform((p.x, p.y, p.z), (q.x, q.y, q.z, q.w))
    p.x, p.y, p.z = (float(v) for v in T[:3, 3])
    if abs(q.x) + abs(q.y) + abs(q.z) + abs(q.w) > 1e-9:
        q.x, q.y, q.z, q.w = mat_to_quat(T[:3, :3])


class TagCamera:
    """Head-camera AprilTag detector on an existing rclpy node."""

    def __init__(self, node):
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import CameraInfo, CompressedImage
        if PYLIB not in sys.path:
            sys.path.append(PYLIB)
        import pupil_apriltags
        self.detector = pupil_apriltags.Detector(families=TAG_FAMILY, quad_decimate=1.0,
                                                 refine_edges=1)
        self.node = node
        self.image = None
        self.image_at = 0.0
        self.info = None
        node.create_subscription(CompressedImage, IMAGE_TOPIC, self._on_image,
                                 qos_profile_sensor_data)
        node.create_subscription(CameraInfo, INFO_TOPIC, self._on_info,
                                 qos_profile_sensor_data)

    def _on_image(self, msg):
        self.image, self.image_at = msg, time.monotonic()

    def _on_info(self, msg):
        self.info = msg

    def measure(self, frames=8, timeout=6.0, min_margin=30.0):
        """Median tag pose in the optical frame over `frames` fresh images:
        (4x4, n_seen, mean margin) or (None, 0, 0)."""
        import cv2
        import rclpy
        seen, margins, last = [], [], None
        self.images_seen = 0
        deadline = time.monotonic() + timeout
        start = time.monotonic()
        while time.monotonic() < deadline and len(seen) < frames:
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if self.image is None or self.info is None or self.image is last:
                continue
            if self.image_at < start:
                continue
            last = self.image
            self.images_seen += 1
            img = cv2.imdecode(np.frombuffer(bytes(last.data), np.uint8),
                               cv2.IMREAD_GRAYSCALE)
            K = self.info.k
            for d in self.detector.detect(img, estimate_tag_pose=True,
                                          camera_params=(K[0], K[4], K[2], K[5]),
                                          tag_size=TAG_SIZE_M):
                if d.tag_id == TAG_ID and d.hamming == 0 and d.decision_margin >= min_margin:
                    T = np.eye(4)
                    T[:3, :3] = d.pose_R
                    T[:3, 3] = d.pose_t.ravel()
                    seen.append(T)
                    margins.append(float(d.decision_margin))
        if len(seen) < max(3, frames // 2):
            return None, len(seen), 0.0
        from scipy.spatial.transform import Rotation
        T = np.eye(4)
        T[:3, 3] = np.median([s[:3, 3] for s in seen], axis=0)
        T[:3, :3] = Rotation.from_matrix([s[:3, :3] for s in seen]).mean().as_matrix()
        return T, len(seen), float(np.mean(margins))
