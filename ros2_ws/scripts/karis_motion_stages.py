"""Per-stage motion error logging for KARIS / benchmark executions (telemetry only).

For one executed goal this produces one CSV row per (stage, link):

  ik         FK of the IK joint solution              -> IK / bias-compensation offset
  planned    FK of the planned trajectory's last point -> planning (goal-tolerance) error
  track_end  measured joints when the trajectory ends  -> tracking lag
  settled    measured joints when the action server declared success / gave up
  corrected  measured joints after wrist correction (only when correction ran)
  final      median /joint_states after the action returned (+0.35 s)
             -> what the old accuracy CSV measured (via TF)

Every row is compared with the SAME desired pose (the requested wrist pose and the
palm pose rigidly attached to it), so stage-to-stage differences show where the
error is introduced. Links: <arm>_wrist_yaw_link and <arm>_palm_force_sensor.

All positions come from joint encoders + the URDF model (MoveIt /compute_fk), not
from external metrology. Nothing in this module commands the robot.
"""
import csv
import json
import math
import os
import time
from datetime import datetime, timezone
from pathlib import Path

STAGES = ('ik', 'planned', 'track_end', 'settled', 'corrected', 'final')

STAGE_FIELDS = (
    'run_label', 'execution_id', 'timestamp_utc', 'mode', 'target_name', 'repeat',
    'arm', 'outcome', 'action_outcome', 'stage', 'link',
    'desired_x_m', 'desired_y_m', 'desired_z_m',
    'pos_x_m', 'pos_y_m', 'pos_z_m',
    'err_x_mm', 'err_y_mm', 'err_z_mm', 'err_3d_mm', 'rot_err_deg',
    'joint_err_max_rad', 'joint_err_worst', 'joints_json',
    'max_track_error_rad', 'settle_time_s', 'flags_json',
)


# --------------------------------------------------------------------------
# Pure pose maths (no ROS), unit-tested offline.
# --------------------------------------------------------------------------
def quat_to_matrix(q):
    x, y, z, w = (float(v) for v in q)
    n = math.sqrt(x*x + y*y + z*z + w*w)
    if not math.isfinite(n) or n < 1e-9:
        raise ValueError('Invalid quaternion')
    x, y, z, w = x/n, y/n, z/n, w/n
    return [[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
            [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
            [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]]


def matrix_to_quat(R):
    tr = R[0][0] + R[1][1] + R[2][2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        w, x, y, z = 0.25*s, (R[2][1]-R[1][2])/s, (R[0][2]-R[2][0])/s, (R[1][0]-R[0][1])/s
    elif R[0][0] > R[1][1] and R[0][0] > R[2][2]:
        s = math.sqrt(1.0 + R[0][0] - R[1][1] - R[2][2]) * 2
        w, x, y, z = (R[2][1]-R[1][2])/s, 0.25*s, (R[0][1]+R[1][0])/s, (R[0][2]+R[2][0])/s
    elif R[1][1] > R[2][2]:
        s = math.sqrt(1.0 + R[1][1] - R[0][0] - R[2][2]) * 2
        w, x, y, z = (R[0][2]-R[2][0])/s, (R[0][1]+R[1][0])/s, 0.25*s, (R[1][2]+R[2][1])/s
    else:
        s = math.sqrt(1.0 + R[2][2] - R[0][0] - R[1][1]) * 2
        w, x, y, z = (R[1][0]-R[0][1])/s, (R[0][2]+R[2][0])/s, (R[1][2]+R[2][1])/s, 0.25*s
    return (x, y, z, w)


def _matmul(A, B):
    return [[sum(A[i][k]*B[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def _transpose(A):
    return [[A[j][i] for j in range(3)] for i in range(3)]


def _apply(R, v):
    return [sum(R[i][k]*v[k] for k in range(3)) for i in range(3)]


def relative_transform(parent_pose, child_pose):
    """child expressed in parent: inv(T_parent) @ T_child, poses as (xyz, quat)."""
    Rp, Rc = quat_to_matrix(parent_pose[1]), quat_to_matrix(child_pose[1])
    Rpt = _transpose(Rp)
    d = [c - p for c, p in zip(child_pose[0], parent_pose[0])]
    return (tuple(_apply(Rpt, d)), matrix_to_quat(_matmul(Rpt, Rc)))


def compose(pose, offset):
    """T_pose @ T_offset, both as (xyz, quat)."""
    R = quat_to_matrix(pose[1])
    t = _apply(R, offset[0])
    xyz = tuple(p + v for p, v in zip(pose[0], t))
    return (xyz, matrix_to_quat(_matmul(R, quat_to_matrix(offset[1]))))


def rotation_error_deg(q_desired, q_actual):
    a = [float(v) for v in q_desired]
    b = [float(v) for v in q_actual]
    na = math.sqrt(sum(v*v for v in a))
    nb = math.sqrt(sum(v*v for v in b))
    dot = min(1.0, abs(sum(x*y for x, y in zip(a, b))) / (na*nb))
    return math.degrees(2 * math.acos(dot))


def pose_error(desired, actual):
    """Return (dx_mm, dy_mm, dz_mm, d3_mm, rot_deg) of actual - desired."""
    d = [(a - b) * 1000.0 for a, b in zip(actual[0], desired[0])]
    return (d[0], d[1], d[2], math.sqrt(sum(v*v for v in d)),
            rotation_error_deg(desired[1], actual[1]))


def joint_error(reference, joints, names):
    """Max |joints - reference| over names, and the worst joint name."""
    worst, worst_name = 0.0, ''
    for name in names:
        if name in reference and name in joints:
            err = abs(float(joints[name]) - float(reference[name]))
            if err >= worst:
                worst, worst_name = err, name
    return worst, worst_name


def find_stage_record(path, arm_joint_names, planned_final, not_before_wall,
                      tolerance=1e-4):
    """Return the newest action-server stage record matching this goal, or None.

    Matches on the planned final arm joints (the action server records the same
    trajectory end point) and on the wall-clock time the goal was sent.
    """
    try:
        lines = Path(path).read_text(encoding='utf-8').splitlines()
    except OSError:
        return None
    for line in reversed(lines[-200:]):
        try:
            record = json.loads(line)
        except ValueError:
            continue
        if float(record.get('goal_wall_start', 0.0)) < not_before_wall - 1.0:
            return None  # older than this execution; stop searching
        names = record.get('joint_names') or []
        final_q = record.get('final_q')
        if not final_q or len(final_q) != len(names):
            continue
        final = dict(zip(names, final_q))
        if all(name in final and abs(final[name] - planned_final[name]) <= tolerance
               for name in arm_joint_names):
            return record
    return None


def append_rows(csv_path, rows):
    path = Path(csv_path)
    path.parent.mkdir(parents=True, exist_ok=True)
    new_file = not path.exists() or path.stat().st_size == 0
    if not new_file:
        with path.open(newline='', encoding='utf-8') as stream:
            header = next(csv.reader(stream), [])
        if tuple(header) != STAGE_FIELDS:
            raise ValueError(f'{path} has a different stage-log header; choose a new --stage-log file')
    with path.open('a', newline='', encoding='utf-8') as stream:
        writer = csv.DictWriter(stream, fieldnames=STAGE_FIELDS)
        if new_file:
            writer.writeheader()
        writer.writerows(rows)
    return path


# --------------------------------------------------------------------------
# ROS helpers (imported lazily so the maths above stays testable offline).
# --------------------------------------------------------------------------
def compute_fk(node, client, joint_values, links, frame='pelvis', timeout=5.0):
    """MoveIt /compute_fk for a {joint: position} dict -> {link: (xyz, quat)}."""
    import rclpy
    from moveit_msgs.srv import GetPositionFK
    request = GetPositionFK.Request()
    request.header.frame_id = frame
    request.fk_link_names = list(links)
    request.robot_state.is_diff = True
    request.robot_state.joint_state.name = list(joint_values)
    request.robot_state.joint_state.position = [float(v) for v in joint_values.values()]
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    if not future.done() or future.result() is None:
        raise RuntimeError('/compute_fk timed out')
    response = future.result()
    if int(response.error_code.val) != 1:
        raise RuntimeError(f'/compute_fk failed with code {response.error_code.val}')
    result = {}
    for name, pose in zip(response.fk_link_names, response.pose_stamped):
        p, q = pose.pose.position, pose.pose.orientation
        result[name] = ((p.x, p.y, p.z), (q.x, q.y, q.z, q.w))
    missing = [link for link in links if link not in result]
    if missing:
        raise RuntimeError(f'/compute_fk returned no pose for {missing}')
    return result


def sample_final_joints(planner, joints, settle_s=0.35, samples=7, timeout=5.0):
    """Median of fresh /joint_states arm samples received after settle_s."""
    import rclpy
    from statistics import median
    begin = time.monotonic() + settle_s
    deadline = time.monotonic() + timeout
    collected, last_seen = [], None
    while time.monotonic() < deadline and len(collected) < samples:
        rclpy.spin_once(planner.node, timeout_sec=0.05)
        now = time.monotonic()
        if now < begin:
            continue
        stamps = [planner.latest_joint_at.get(j, 0.0) for j in joints]
        if min(stamps) < begin or (last_seen is not None and max(stamps) <= last_seen):
            continue
        last_seen = max(stamps)
        collected.append({j: planner.latest_joint_values[j] for j in joints})
    if len(collected) < 3:
        raise RuntimeError('Fewer than 3 fresh /joint_states samples after execution')
    return {j: median(s[j] for s in collected) for j in joints}


class StageRecorder:
    """Builds and writes the per-stage rows for one execution."""

    def __init__(self, planner, csv_path, action_log_path, run_label, mode):
        self.planner = planner
        self.csv_path = csv_path
        self.action_log_path = action_log_path
        self.run_label = run_label
        self.mode = mode
        self._fk_client = None

    def fk_client(self):
        if self._fk_client is None:
            from moveit_msgs.srv import GetPositionFK
            self._fk_client = self.planner.node.create_client(GetPositionFK, '/compute_fk')
            if not self._fk_client.wait_for_service(timeout_sec=5.0):
                raise RuntimeError('/compute_fk unavailable')
        return self._fk_client

    def record(self, *, target_name, repeat, desired_xyz, desired_quat, ik_joints,
               trajectory, sent_wall, moveit_success, extra_flags=None):
        """Measure, compute and append rows. Returns the rows (list of dicts)."""
        planner = self.planner
        arm = planner.arm
        joints = planner.joints
        wrist = f'{arm}_wrist_yaw_link'
        palm = f'{arm}_palm_force_sensor'
        links = (wrist, palm)
        jt = trajectory.joint_trajectory
        planned_final = dict(zip(jt.joint_names, jt.points[-1].positions))

        stage_joints = {'ik': dict(ik_joints), 'planned': planned_final}
        action = None
        if self.action_log_path:
            deadline = time.monotonic() + 2.0
            while action is None and time.monotonic() < deadline:
                action = find_stage_record(self.action_log_path, joints, planned_final, sent_wall)
                if action is None:
                    time.sleep(0.1)
        if action is not None:
            names = action['joint_names']
            for stage in ('track_end', 'settled', 'corrected'):
                q = action.get('stages', {}).get(stage)
                if q:
                    stage_joints[stage] = dict(zip(names, q))
        stage_joints['final'] = sample_final_joints(planner, joints)

        # Desired palm pose = desired wrist pose with the URDF wrist->palm offset.
        desired = {wrist: (tuple(desired_xyz), tuple(desired_quat))}
        ik_poses = compute_fk(planner.node, self.fk_client(), stage_joints['ik'], links)
        offset = relative_transform(ik_poses[wrist], ik_poses[palm])
        desired[palm] = compose(desired[wrist], offset)

        flags = dict(planner.flag_snapshot())
        if extra_flags:
            flags.update(extra_flags)
        if action is not None:
            flags.update({f'action_{k}': v for k, v in action.get('flags', {}).items()})
        flags['action_record_found'] = action is not None

        execution_id = os.urandom(6).hex()
        stamp = datetime.now(timezone.utc).isoformat(timespec='milliseconds')
        rows = []
        for stage in STAGES:
            q = stage_joints.get(stage)
            if q is None:
                continue
            poses = ik_poses if stage == 'ik' else compute_fk(
                planner.node, self.fk_client(), q, links)
            jmax, jworst = joint_error(stage_joints['ik'], q, joints)
            for link in links:
                err = pose_error(desired[link], poses[link])
                rows.append({
                    'run_label': self.run_label, 'execution_id': execution_id,
                    'timestamp_utc': stamp, 'mode': self.mode,
                    'target_name': target_name, 'repeat': repeat, 'arm': arm,
                    'outcome': 'success' if moveit_success else 'failed',
                    'action_outcome': (action or {}).get('outcome', 'no_record'),
                    'stage': stage, 'link': link,
                    'desired_x_m': f'{desired[link][0][0]:+.6f}',
                    'desired_y_m': f'{desired[link][0][1]:+.6f}',
                    'desired_z_m': f'{desired[link][0][2]:+.6f}',
                    'pos_x_m': f'{poses[link][0][0]:+.6f}',
                    'pos_y_m': f'{poses[link][0][1]:+.6f}',
                    'pos_z_m': f'{poses[link][0][2]:+.6f}',
                    'err_x_mm': f'{err[0]:+.3f}', 'err_y_mm': f'{err[1]:+.3f}',
                    'err_z_mm': f'{err[2]:+.3f}', 'err_3d_mm': f'{err[3]:.3f}',
                    'rot_err_deg': f'{err[4]:.3f}',
                    'joint_err_max_rad': f'{jmax:.5f}', 'joint_err_worst': jworst,
                    'joints_json': json.dumps({j: round(float(q[j]), 6) for j in joints if j in q}),
                    'max_track_error_rad': (action or {}).get('max_track_error_rad', ''),
                    'settle_time_s': (action or {}).get('settle_time_s', ''),
                    'flags_json': json.dumps(flags, sort_keys=True),
                })
        append_rows(self.csv_path, rows)
        return rows


def print_stage_summary(rows):
    """Compact console table of the rows just recorded."""
    print('\n=== STAGE ERRORS vs desired (encoder FK; not external metrology) ===')
    print(f"{'stage':10s} {'link':26s} {'dX':>7s} {'dY':>7s} {'dZ':>7s} {'3D mm':>7s} {'rot°':>6s} {'joint max':>10s}")
    for r in rows:
        print(f"{r['stage']:10s} {r['link']:26s} {float(r['err_x_mm']):+7.2f} {float(r['err_y_mm']):+7.2f} "
              f"{float(r['err_z_mm']):+7.2f} {float(r['err_3d_mm']):7.2f} {float(r['rot_err_deg']):6.2f} "
              f"{float(r['joint_err_max_rad']):8.4f}rad")
    if rows and rows[0]['action_outcome'] == 'no_record':
        print('NOTE: no action-server stage record found (track_end/settled missing). '
              'Is G1_STAGE_LOG pointing at the same file as --action-stage-log?')


# --------------------------------------------------------------------------
# Shared CLI options (KARIS planner and benchmark use the same flags).
# --------------------------------------------------------------------------
DEFAULT_STAGE_CSV = '/workspace/karis_goal_logs/stage_errors.csv'
DEFAULT_ACTION_STAGE_LOG = '/workspace/karis_goal_logs/action_stages.jsonl'


def add_motion_error_args(parser):
    group = parser.add_argument_group('motion-error iteration')
    group.add_argument('--goal-joint-tolerance', type=float, default=0.01,
                       help='MoveIt joint-goal tolerance in rad (default 0.01 = historical; '
                            'try 0.001). Smaller = planned end point closer to the IK solution.')
    group.add_argument('--bias-comp-mm', default='0,0,0',
                       help='Static Cartesian bias "dx,dy,dz" in mm (pelvis) subtracted from the '
                            'desired wrist position before IK. Use the value suggested by '
                            'karis_error_report.py. Default 0,0,0 (off).')
    group.add_argument('--stage-log', default=DEFAULT_STAGE_CSV,
                       help=f'Per-stage error CSV (default {DEFAULT_STAGE_CSV}); "none" disables.')
    group.add_argument('--action-stage-log',
                       default=os.environ.get('G1_STAGE_LOG', DEFAULT_ACTION_STAGE_LOG),
                       help='JSONL written by the action server (must match its G1_STAGE_LOG).')
    group.add_argument('--run-label', default='',
                       help='Name of this test round, e.g. r0_baseline (stored in every row).')
    return group


def validate_motion_error_args(parser, args):
    tol = args.goal_joint_tolerance
    if not math.isfinite(tol) or not 0.0005 <= tol <= 0.05:
        parser.error('--goal-joint-tolerance must be in [0.0005, 0.05] rad')
    try:
        bias = tuple(float(v) for v in args.bias_comp_mm.split(','))
    except ValueError:
        parser.error('--bias-comp-mm must be "dx,dy,dz" in millimetres')
    if len(bias) != 3 or not all(math.isfinite(v) and abs(v) <= 20.0 for v in bias):
        parser.error('--bias-comp-mm needs 3 finite values, each within +-20 mm')
    args.bias_comp_m = tuple(v / 1000.0 for v in bias)
    if args.stage_log.strip().lower() in ('', 'none', 'off'):
        args.stage_log = None
    return args
