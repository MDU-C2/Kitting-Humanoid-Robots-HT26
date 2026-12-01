#!/usr/bin/env python3
"""Per-stage wrist/palm pose error logging for the G1 motion-error iteration.

KARIS_MOTION_STAGES_V1

Every executed goal (KARIS object run or fixed-target benchmark) writes ONE
row per (stage, link) to a long-format CSV, default
/workspace/karis_goal_logs/stage_errors.csv. Each row compares the forward
kinematics of that stage's joint vector against the DESIRED pose:

  ik         IK solution sent to the planner (sanity check, ~0 or = bias comp)
  planned    last point of the MoveIt trajectory (joint goal tolerance)
  track_end  measured when the action server finished streaming the trajectory
  settled    measured when the action server declared the goal reached
  corrected  measured after bounded wrist correction (only when it ran)
  final      measured by the planner ~0.35 s after the action result (after HOLD)

Links: <arm>_wrist_yaw_link (the planned link) and <arm>_palm_force_sensor.
The palm's desired pose is the desired wrist pose composed with the fixed
wrist->palm transform, so the palm rows show the error at the hand.

All "measured" values are joint encoders + URDF, not external metrology.
This module imports no ROS package at import time; FK is injected.
"""
import csv
import json
import math
import os
import time
import uuid
from datetime import datetime, timezone
from pathlib import Path

STAGES = ('ik', 'planned', 'track_end', 'settled', 'corrected', 'final')
ARM_PARTS = ('shoulder_pitch', 'shoulder_roll', 'shoulder_yaw', 'elbow',
             'wrist_roll', 'wrist_pitch', 'wrist_yaw')
# Same order as g1_xr_bridge/xr_arm_trajectory.ARM_JOINT_NAMES.
ACTION_JOINT_ORDER = tuple(f'{side}_{part}_joint'
                           for side in ('left', 'right') for part in ARM_PARTS)
DEFAULT_STAGE_CSV = '/workspace/karis_goal_logs/stage_errors.csv'
DEFAULT_ACTION_STAGE_LOG = '/workspace/karis_goal_logs/action_stages.jsonl'

STAGE_FIELDS = (
    'execution_id', 'timestamp_utc', 'run_label', 'target_id', 'source', 'arm',
    'repeat', 'outcome', 'stage', 'link', 'frame_id',
    'desired_x_m', 'desired_y_m', 'desired_z_m',
    'desired_qx', 'desired_qy', 'desired_qz', 'desired_qw',
    'actual_x_m', 'actual_y_m', 'actual_z_m',
    'actual_qx', 'actual_qy', 'actual_qz', 'actual_qw',
    'error_x_mm', 'error_y_mm', 'error_z_mm', 'error_3d_mm', 'rotation_error_deg',
    *(f'q_{p}' for p in ARM_PARTS),
    *(f'dq_vs_ik_{p}_mrad' for p in ARM_PARTS),
    'action_outcome', 'max_track_error_rad', 'settle_time_s', 'flags_json',
)


# ---------------------------------------------------------------- pose maths

def quat_normalize(q):
    q = [float(v) for v in q]
    n = math.sqrt(sum(v * v for v in q))
    if len(q) != 4 or not math.isfinite(n) or n < 1e-9:
        raise ValueError('Invalid quaternion')
    return [v / n for v in q]


def quat_to_matrix(q):
    x, y, z, w = quat_normalize(q)
    return [
        [1 - 2*(y*y + z*z), 2*(x*y - z*w), 2*(x*z + y*w)],
        [2*(x*y + z*w), 1 - 2*(x*x + z*z), 2*(y*z - x*w)],
        [2*(x*z - y*w), 2*(y*z + x*w), 1 - 2*(x*x + y*y)],
    ]


def matrix_to_quat(m):
    trace = m[0][0] + m[1][1] + m[2][2]
    if trace > 0:
        s = math.sqrt(trace + 1.0) * 2
        q = ((m[2][1] - m[1][2]) / s, (m[0][2] - m[2][0]) / s,
             (m[1][0] - m[0][1]) / s, 0.25 * s)
    elif m[0][0] > m[1][1] and m[0][0] > m[2][2]:
        s = math.sqrt(1.0 + m[0][0] - m[1][1] - m[2][2]) * 2
        q = (0.25 * s, (m[0][1] + m[1][0]) / s, (m[0][2] + m[2][0]) / s,
             (m[2][1] - m[1][2]) / s)
    elif m[1][1] > m[2][2]:
        s = math.sqrt(1.0 + m[1][1] - m[0][0] - m[2][2]) * 2
        q = ((m[0][1] + m[1][0]) / s, 0.25 * s, (m[1][2] + m[2][1]) / s,
             (m[0][2] - m[2][0]) / s)
    else:
        s = math.sqrt(1.0 + m[2][2] - m[0][0] - m[1][1]) * 2
        q = ((m[0][2] + m[2][0]) / s, (m[1][2] + m[2][1]) / s, 0.25 * s,
             (m[1][0] - m[0][1]) / s)
    return quat_normalize(q)


def pose_matrix(xyz, quat):
    r = quat_to_matrix(quat)
    return [r[0] + [float(xyz[0])], r[1] + [float(xyz[1])],
            r[2] + [float(xyz[2])], [0.0, 0.0, 0.0, 1.0]]


def mat_mul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)]
            for i in range(4)]


def mat_inv(t):
    r = [[t[j][i] for j in range(3)] for i in range(3)]  # transpose
    p = [-sum(r[i][k] * t[k][3] for k in range(3)) for i in range(3)]
    return [r[0] + [p[0]], r[1] + [p[1]], r[2] + [p[2]], [0.0, 0.0, 0.0, 1.0]]


def matrix_pose(t):
    return (t[0][3], t[1][3], t[2][3]), matrix_to_quat([row[:3] for row in t[:3]])


def compose(xyz_a, quat_a, xyz_b, quat_b):
    """Pose a composed with pose b (b expressed in a's frame)."""
    return matrix_pose(mat_mul(pose_matrix(xyz_a, quat_a), pose_matrix(xyz_b, quat_b)))


def relative(xyz_a, quat_a, xyz_b, quat_b):
    """Pose b expressed in frame a."""
    return matrix_pose(mat_mul(mat_inv(pose_matrix(xyz_a, quat_a)), pose_matrix(xyz_b, quat_b)))


def rotation_error_deg(desired_quat, actual_quat):
    qa, qb = quat_normalize(desired_quat), quat_normalize(actual_quat)
    dot = min(1.0, abs(sum(a * b for a, b in zip(qa, qb))))
    return math.degrees(2 * math.acos(dot))


def pose_error(desired_xyz, desired_quat, actual_xyz, actual_quat):
    """(dx, dy, dz, d3, rot_deg); translation in mm, actual minus desired."""
    d = [(float(a) - float(b)) * 1000.0 for a, b in zip(actual_xyz, desired_xyz)]
    return (d[0], d[1], d[2], math.sqrt(sum(v * v for v in d)),
            rotation_error_deg(desired_quat, actual_quat))


def parse_bias_mm(text):
    """'dx,dy,dz' in mm -> tuple of floats; None/'' -> (0, 0, 0)."""
    if text in (None, ''):
        return (0.0, 0.0, 0.0)
    parts = [p.strip() for p in str(text).split(',')]
    if len(parts) != 3:
        raise ValueError('--bias-comp-mm needs three comma-separated values: dx,dy,dz')
    values = tuple(float(p) for p in parts)
    if not all(math.isfinite(v) and abs(v) <= 20.0 for v in values):
        raise ValueError('--bias-comp-mm values must be finite and within +-20 mm')
    return values


def ik_target_xyz(desired_xyz, bias_mm):
    """Aim the IK at desired - bias so the measured result lands on desired."""
    return tuple(float(p) - b / 1000.0 for p, b in zip(desired_xyz, bias_mm))


def direct_path_problems(joint_names, points, max_detour_rad=0.10, max_duration_s=15.0,
                         max_joint_travel_rad=1.6):
    """Return a list of reasons why a planned joint path is NOT a short, direct
    motion (empty list = direct). Used to gate --auto-execute.

    points: sequence of (positions, time_from_start_s). Each joint must stay
    inside the box spanned by its start and goal value plus max_detour_rad,
    no joint may travel more than max_joint_travel_rad start->goal, and the
    whole motion must finish within max_duration_s.
    """
    if not points or len(points) < 2:
        return ['plan has fewer than 2 points']
    problems = []
    duration = float(points[-1][1])
    if not math.isfinite(duration) or duration <= 0.0 or duration > max_duration_s:
        problems.append(f'duration {duration:.1f} s (limit {max_duration_s:.1f} s)')
    start, goal = points[0][0], points[-1][0]
    for index, name in enumerate(joint_names):
        values = [float(p[0][index]) for p in points]
        if not all(math.isfinite(v) for v in values):
            problems.append(f'{name}: non-finite position')
            continue
        low = min(start[index], goal[index])
        high = max(start[index], goal[index])
        detour = max(low - min(values), max(values) - high, 0.0)
        if detour > max_detour_rad:
            problems.append(f'{name}: detour {detour:.3f} rad outside start/goal '
                            f'(limit {max_detour_rad:.3f})')
        travel = abs(goal[index] - start[index])
        if travel > max_joint_travel_rad:
            problems.append(f'{name}: travel {travel:.2f} rad (limit {max_joint_travel_rad:.2f})')
    return problems


# ------------------------------------------------------------ action stages

def arm_joints_from_action_q(q14, arm):
    """Map a 14-vector in action-server order to {joint_name: value} for one arm."""
    if q14 is None or len(q14) != 14:
        return None
    values = dict(zip(ACTION_JOINT_ORDER, (float(v) for v in q14)))
    return {name: values[name] for name in values if name.startswith(f'{arm}_')}


def read_action_stage_record(path, arm, not_before_wall, timeout_s=1.5, poll_s=0.1):
    """Return the newest action-server record for this arm that started after
    not_before_wall (time.time()), or None. Waits briefly for the write."""
    path = Path(path).expanduser()
    deadline = time.monotonic() + timeout_s
    while True:
        record = None
        try:
            with path.open(encoding='utf-8') as stream:
                lines = stream.readlines()[-50:]
            for line in reversed(lines):
                try:
                    item = json.loads(line)
                except ValueError:
                    continue
                if item.get('schema') != 'G1_STAGE_LOG_V1':
                    continue
                if float(item.get('t_start_wall', 0)) < not_before_wall:
                    break
                if arm in item.get('arms', []):
                    record = item
                    break
        except OSError:
            pass
        if record is not None or time.monotonic() >= deadline:
            return record
        time.sleep(poll_s)


# ------------------------------------------------------------ recorder

def _fmt(value, digits):
    return '' if value is None else f'{value:+.{digits}f}'


class StageRecorder:
    """Builds and appends stage rows. fk(joint_dict) -> {link: (xyz, quat)}
    must return poses in the same frame as the desired pose (pelvis)."""

    def __init__(self, csv_path=DEFAULT_STAGE_CSV, fk=None):
        self.csv_path = Path(csv_path).expanduser()
        self.fk = fk

    @staticmethod
    def links_for(arm):
        return (f'{arm}_wrist_yaw_link', f'{arm}_palm_force_sensor')

    def build_rows(self, *, arm, desired_xyz, desired_quat, stage_joints,
                   run_label='', target_id='', source='', repeat='', outcome='',
                   action_record=None, flags=None):
        """stage_joints: {stage: {joint_name: value}}; missing stages are skipped."""
        if self.fk is None:
            raise RuntimeError('StageRecorder needs an FK function')
        wrist, palm = self.links_for(arm)
        ik_joints = stage_joints.get('ik')
        # Desired palm = desired wrist composed with the fixed wrist->palm transform
        # (taken from any stage's FK; it does not depend on joint values).
        palm_desired = None
        execution_id = uuid.uuid4().hex[:12]
        stamp = datetime.now(timezone.utc).isoformat(timespec='milliseconds')
        record = action_record or {}
        rows = []
        for stage in STAGES:
            joints = stage_joints.get(stage)
            if not joints:
                continue
            poses = self.fk(joints)
            if palm_desired is None and wrist in poses and palm in poses:
                offset = relative(*poses[wrist], *poses[palm])
                palm_desired = compose(desired_xyz, desired_quat, *offset)
            for link in (wrist, palm):
                if link not in poses:
                    continue
                if link == wrist:
                    want_xyz, want_quat = desired_xyz, desired_quat
                elif palm_desired is not None:
                    want_xyz, want_quat = palm_desired
                else:
                    continue
                act_xyz, act_quat = poses[link]
                dx, dy, dz, d3, rot = pose_error(want_xyz, want_quat, act_xyz, act_quat)
                row = {k: '' for k in STAGE_FIELDS}
                row.update(
                    execution_id=execution_id, timestamp_utc=stamp, run_label=run_label,
                    target_id=target_id, source=source, arm=arm, repeat=repeat,
                    outcome=outcome, stage=stage, link=link, frame_id='pelvis',
                    error_x_mm=f'{dx:+.3f}', error_y_mm=f'{dy:+.3f}', error_z_mm=f'{dz:+.3f}',
                    error_3d_mm=f'{d3:.3f}', rotation_error_deg=f'{rot:.3f}',
                    action_outcome=record.get('outcome', ''),
                    max_track_error_rad=_fmt(record.get('max_track_error_rad'), 5),
                    settle_time_s=_fmt(record.get('settle_time_s'), 3),
                    flags_json=json.dumps(flags or {}, sort_keys=True),
                )
                for prefix, xyz, quat in (('desired', want_xyz, want_quat),
                                          ('actual', act_xyz, act_quat)):
                    for axis, value in zip('xyz', xyz):
                        row[f'{prefix}_{axis}_m'] = f'{float(value):+.7f}'
                    for axis, value in zip(('qx', 'qy', 'qz', 'qw'), quat_normalize(quat)):
                        row[f'{prefix}_{axis}'] = f'{value:+.9f}'
                for part in ARM_PARTS:
                    name = f'{arm}_{part}_joint'
                    if name in joints:
                        row[f'q_{part}'] = f'{joints[name]:+.6f}'
                        if ik_joints and name in ik_joints:
                            row[f'dq_vs_ik_{part}_mrad'] = f'{(joints[name]-ik_joints[name])*1000:+.3f}'
                rows.append(row)
        return rows

    def append(self, rows):
        if not rows:
            return self.csv_path
        self.csv_path.parent.mkdir(parents=True, exist_ok=True)
        new = not self.csv_path.exists() or self.csv_path.stat().st_size == 0
        if not new:
            with self.csv_path.open(newline='', encoding='utf-8') as stream:
                header = next(csv.reader(stream), [])
            if tuple(header) != STAGE_FIELDS:
                raise ValueError(f'{self.csv_path} has a different header; '
                                 'use a new --stage-log filename')
        with self.csv_path.open('a', newline='', encoding='utf-8') as stream:
            writer = csv.DictWriter(stream, fieldnames=STAGE_FIELDS)
            if new:
                writer.writeheader()
            writer.writerows(rows)
        return self.csv_path

    def record(self, **kwargs):
        rows = self.build_rows(**kwargs)
        self.append(rows)
        return rows


def print_stage_summary(rows, arm):
    """Short console table, wrist and palm, one line per stage."""
    if not rows:
        print('No stage rows recorded.')
        return
    print(f"\n=== STAGE ERRORS ({rows[0]['run_label'] or 'no label'} / "
          f"{rows[0]['target_id']} / outcome={rows[0]['outcome']}) ===")
    print(f"{'stage':10s} {'link':8s} {'dx':>7s} {'dy':>7s} {'dz':>7s} {'3D mm':>7s} {'rot deg':>8s}")
    for row in rows:
        link = 'wrist' if row['link'].endswith('wrist_yaw_link') else 'palm'
        print(f"{row['stage']:10s} {link:8s} {float(row['error_x_mm']):+7.2f} "
              f"{float(row['error_y_mm']):+7.2f} {float(row['error_z_mm']):+7.2f} "
              f"{float(row['error_3d_mm']):7.2f} {float(row['rotation_error_deg']):8.2f}")
    print('(encoders + URDF FK, not external measurement)')


# ------------------------------------------------------------ ROS FK helper

def make_compute_fk(node, base_joint_values, frame_id='pelvis', timeout=5.0):
    """FK via MoveIt /compute_fk. base_joint_values() -> {name: value} for the
    full robot (so waist/legs use measured values); stage joints override it."""
    from moveit_msgs.srv import GetPositionFK  # imported lazily: ROS only
    import rclpy

    client = node.create_client(GetPositionFK, '/compute_fk')
    if not client.wait_for_service(timeout_sec=timeout):
        raise RuntimeError('/compute_fk unavailable')

    def fk(joints):
        arm = next(iter(joints)).split('_', 1)[0]
        state = dict(base_joint_values())
        state.update(joints)
        request = GetPositionFK.Request()
        request.header.frame_id = frame_id
        request.fk_link_names = list(StageRecorder.links_for(arm))
        request.robot_state.joint_state.name = list(state)
        request.robot_state.joint_state.position = [float(v) for v in state.values()]
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
        response = future.result() if future.done() else None
        if response is None or int(response.error_code.val) != 1:
            raise RuntimeError('compute_fk failed')
        poses = {}
        for name, stamped in zip(response.fk_link_names, response.pose_stamped):
            if stamped.header.frame_id.lstrip('/') != frame_id:
                raise RuntimeError(f'compute_fk returned frame {stamped.header.frame_id}')
            p, q = stamped.pose.position, stamped.pose.orientation
            poses[name] = ((p.x, p.y, p.z), (q.x, q.y, q.z, q.w))
        return poses

    return fk


# ------------------------------------------------------------ targets

def load_targets(path, arm, only=None):
    """Validated benchmark targets for one arm, in file order."""
    with Path(path).expanduser().open(encoding='utf-8') as stream:
        doc = json.load(stream)
    if doc.get('frame_id') != 'pelvis':
        raise ValueError('Benchmark targets must be in the pelvis frame')
    targets = list(doc.get(arm, []))
    ids = [t.get('id') for t in targets]
    if len(set(ids)) != len(ids) or not all(ids):
        raise ValueError('Benchmark target ids must be unique and non-empty')
    for target in targets:
        xyz, quat = target.get('xyz'), target.get('quat_xyzw')
        if (not isinstance(xyz, list) or len(xyz) != 3 or
                not all(isinstance(v, (int, float)) and math.isfinite(v) for v in xyz)):
            raise ValueError(f"{target['id']}: invalid xyz")
        target['quat_xyzw'] = quat_normalize(quat)
        if not (0.0 <= xyz[0] <= 0.5 and abs(xyz[1]) <= 0.5 and -0.2 <= xyz[2] <= 0.4):
            raise ValueError(f"{target['id']}: xyz outside the expected pelvis workspace")
    if only:
        wanted = [name.strip() for name in only.split(',') if name.strip()]
        missing = [name for name in wanted if name not in ids]
        if missing:
            raise ValueError(f'Unknown target id(s) for {arm}: {missing}')
        targets = [t for t in targets if t['id'] in wanted]
    return targets


def env_flags():
    """Action-server-relevant environment, as seen by this process (for the CSV)."""
    keys = ('G1_SUCCESS_HOLD_MODE', 'G1_WRIST_CORRECTION_MODE', 'G1_WRIST_POS_TOL_M',
            'G1_WRIST_ROT_TOL_DEG', 'G1_GOAL_CHECK_MODE', 'G1_GRAVITY_MODEL')
    return {k: os.environ[k] for k in keys if k in os.environ}
