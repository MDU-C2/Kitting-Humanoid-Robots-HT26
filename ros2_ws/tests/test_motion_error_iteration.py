#!/usr/bin/env python3
"""Offline tests for the motion-error iteration (KARIS_MOTION_STAGES_V1,
G1_STAGE_LOG_V1, G1_SUCCESS_HOLD_MODE_V1). No ROS, DDS or motors are used;
the action server's execute() runs against stubbed ROS modules and a fake XR.

Run from ros2_ws/tests:  python3 -m unittest test_motion_error_iteration
"""
import ast
import csv
import io
import json
import math
import os
import subprocess
import sys
import tempfile
import threading
import time
import types
import unittest
from contextlib import redirect_stdout
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
SCRIPTS = ROOT / 'scripts'
BRIDGE = ROOT / 'src/g1_xr_bridge'
for path in (str(SCRIPTS), str(BRIDGE)):
    if path not in sys.path:
        sys.path.insert(0, path)

import karis_motion_stages as stages  # noqa: E402
import g1_stage_log  # noqa: E402
from xr_arm_trajectory import ARM_JOINT_NAMES  # noqa: E402

DESIRED_Q = (-math.sqrt(0.5), 0.0, 0.0, math.sqrt(0.5))  # right palm-down wrist
PALM_OFFSET = ((0.08, 0.01, 0.0), (0.0, 0.0, math.sin(0.2), math.cos(0.2)))


def fake_fk_factory(stage_offsets_mm):
    """FK where the wrist sits at desired + offset (keyed by the joint dict's
    shoulder_pitch value as a stage tag) and the palm is rigidly attached."""
    def fk(joints):
        tag = round(joints['right_shoulder_pitch_joint'], 6)
        off = stage_offsets_mm[tag]
        wrist_xyz = tuple(d + o / 1000.0 for d, o in zip((0.22, -0.17, 0.07), off))
        wrist = (wrist_xyz, DESIRED_Q)
        palm = stages.compose(*wrist, *PALM_OFFSET)
        return {'right_wrist_yaw_link': wrist, 'right_palm_force_sensor': palm}
    return fk


def stage_joint_set(tags):
    out = {}
    for stage, tag in tags.items():
        joints = {f'right_{p}_joint': 0.1 for p in stages.ARM_PARTS}
        joints['right_shoulder_pitch_joint'] = tag
        out[stage] = joints
    return out


class PoseMathTests(unittest.TestCase):
    def test_pose_error_axes_and_rotation(self):
        dx, dy, dz, d3, rot = stages.pose_error(
            (0.2, -0.1, 0.05), DESIRED_Q, (0.203, -0.104, 0.05), DESIRED_Q)
        self.assertAlmostEqual(dx, 3.0, places=6)
        self.assertAlmostEqual(dy, -4.0, places=6)
        self.assertAlmostEqual(d3, 5.0, places=6)
        self.assertAlmostEqual(rot, 0.0, places=5)
        half = math.radians(2.0) / 2
        turned = stages.compose((0, 0, 0), DESIRED_Q, (0, 0, 0), (0, 0, math.sin(half), math.cos(half)))[1]
        self.assertAlmostEqual(stages.rotation_error_deg(DESIRED_Q, turned), 2.0, places=5)

    def test_compose_and_relative_are_inverse(self):
        a = ((0.1, 0.2, 0.3), stages.quat_normalize((0.1, 0.2, 0.3, 0.9)))
        b = stages.compose(*a, *PALM_OFFSET)
        rel = stages.relative(*a, *b)
        np.testing.assert_allclose(rel[0], PALM_OFFSET[0], atol=1e-9)
        self.assertLess(stages.rotation_error_deg(rel[1], PALM_OFFSET[1]), 1e-5)

    def test_bias_parsing_and_ik_target_sign(self):
        self.assertEqual(stages.parse_bias_mm(None), (0.0, 0.0, 0.0))
        self.assertEqual(stages.parse_bias_mm('-1.5, 0.9,1'), (-1.5, 0.9, 1.0))
        for bad in ('1,2', 'a,b,c', '30,0,0', 'nan,0,0'):
            with self.assertRaises(ValueError):
                stages.parse_bias_mm(bad)
        # A measured bias of -1.5 mm in X means aim 1.5 mm further in +X.
        np.testing.assert_allclose(stages.ik_target_xyz((0.2, 0.0, 0.1), (-1.5, 0, 2.0)),
                                   (0.2015, 0.0, 0.098))


class TargetAndMappingTests(unittest.TestCase):
    def test_action_joint_order_matches_bridge(self):
        self.assertEqual(stages.ACTION_JOINT_ORDER, tuple(ARM_JOINT_NAMES))
        q = list(range(14))
        right = stages.arm_joints_from_action_q(q, 'right')
        self.assertEqual(right['right_shoulder_pitch_joint'], 7.0)
        self.assertEqual(len(right), 7)
        self.assertIsNone(stages.arm_joints_from_action_q([0.0] * 7, 'right'))

    def test_benchmark_targets_file(self):
        path = SCRIPTS / 'karis_benchmark_targets.json'
        right = stages.load_targets(path, 'right')
        left = stages.load_targets(path, 'left')
        self.assertEqual(len(right), 7)
        self.assertEqual(len(left), 5)
        self.assertTrue(all(t['xyz'][1] < 0.05 for t in right))
        self.assertTrue(all(t['xyz'][1] > 0.05 for t in left))
        never = [t['id'] for t in left + right if not t.get('executed_before', True)]
        self.assertEqual(never, ['left_center_mirrored'])
        only = stages.load_targets(path, 'right', 'right_far,right_center')
        self.assertEqual([t['id'] for t in only], ['right_center', 'right_far'])
        with self.assertRaisesRegex(ValueError, 'Unknown target'):
            stages.load_targets(path, 'right', 'left_center')

    def test_direct_path_gate(self):
        names = ('a', 'b')
        straight = [((0.0, 0.5), 0.0), ((0.3, 0.4), 1.0), ((0.6, 0.3), 2.0)]
        self.assertEqual(stages.direct_path_problems(names, straight), [])
        # Joint a swings 0.2 rad past its goal before coming back: held.
        detour = [((0.0, 0.5), 0.0), ((0.8, 0.4), 1.0), ((0.6, 0.3), 2.0)]
        problems = stages.direct_path_problems(names, detour)
        self.assertEqual(len(problems), 1)
        self.assertIn('a: detour 0.200', problems[0])
        self.assertTrue(stages.direct_path_problems(names, straight, max_duration_s=1.5))
        far = [((0.0, 0.0), 0.0), ((2.0, 0.0), 5.0)]
        self.assertIn('travel', stages.direct_path_problems(names, far)[0])
        self.assertTrue(stages.direct_path_problems(names, straight[:1]))
        nan = [((0.0, 0.0), 0.0), ((float('nan'), 0.0), 1.0)]
        self.assertIn('non-finite', stages.direct_path_problems(names, nan)[0])


class RecorderTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.csv = Path(self.tmp.name) / 'stage_errors.csv'
        self.offsets = {0.1: (0, 0, 0), 0.2: (1.0, 0, 0), 0.3: (2.0, -1.0, 0),
                        0.4: (2.5, -1.0, -0.5), 0.5: (3.0, -1.0, -1.0)}

    def tearDown(self):
        self.tmp.cleanup()

    def record(self, recorder, **extra):
        tags = {'ik': 0.1, 'planned': 0.2, 'track_end': 0.3, 'settled': 0.4, 'final': 0.5}
        return recorder.record(
            arm='right', desired_xyz=(0.22, -0.17, 0.07), desired_quat=DESIRED_Q,
            stage_joints=stage_joint_set(tags), run_label='r0', target_id='right_center',
            source='benchmark', repeat=1, outcome='success',
            action_record={'outcome': 'success', 'max_track_error_rad': 0.01,
                           'settle_time_s': 0.4}, **extra)

    def test_rows_per_stage_and_link(self):
        recorder = stages.StageRecorder(self.csv, fake_fk_factory(self.offsets))
        rows = self.record(recorder, flags={'goal_joint_tolerance': 0.01})
        self.assertEqual(len(rows), 10)  # 5 stages x wrist + palm
        by = {(r['stage'], r['link']): r for r in rows}
        self.assertAlmostEqual(float(by[('ik', 'right_wrist_yaw_link')]['error_3d_mm']), 0.0, places=3)
        self.assertAlmostEqual(float(by[('final', 'right_wrist_yaw_link')]['error_x_mm']), 3.0, places=3)
        # The palm is rigidly attached and orientation is unchanged, so it sees the
        # same translation error; its desired pose is the composed palm pose.
        palm = by[('final', 'right_palm_force_sensor')]
        self.assertAlmostEqual(float(palm['error_x_mm']), 3.0, places=3)
        expected_palm = stages.compose((0.22, -0.17, 0.07), DESIRED_Q, *PALM_OFFSET)[0]
        for axis, value in zip('xyz', expected_palm):
            self.assertAlmostEqual(float(palm[f'desired_{axis}_m']), value, places=6)
        self.assertEqual(by[('final', 'right_wrist_yaw_link')]['dq_vs_ik_shoulder_pitch_mrad'], '+400.000')
        self.assertEqual(json.loads(rows[0]['flags_json']), {'goal_joint_tolerance': 0.01})

    def test_csv_append_and_header_guard(self):
        recorder = stages.StageRecorder(self.csv, fake_fk_factory(self.offsets))
        self.record(recorder)
        self.record(recorder)
        with self.csv.open(newline='', encoding='utf-8') as stream:
            rows = list(csv.DictReader(stream))
        self.assertEqual(len(rows), 20)
        self.assertEqual(len({r['execution_id'] for r in rows}), 2)
        bad = Path(self.tmp.name) / 'old.csv'
        bad.write_text('a,b\n1,2\n', encoding='utf-8')
        with self.assertRaisesRegex(ValueError, 'different header'):
            stages.StageRecorder(bad, fake_fk_factory(self.offsets)).record(
                arm='right', desired_xyz=(0.22, -0.17, 0.07), desired_quat=DESIRED_Q,
                stage_joints=stage_joint_set({'ik': 0.1}))

    def test_report_finds_step_bias_and_suggestion(self):
        recorder = stages.StageRecorder(self.csv, fake_fk_factory(self.offsets))
        for _ in range(4):
            self.record(recorder, flags={'bias_comp_mm': [0.5, 0, 0]})
        out = subprocess.run([sys.executable, str(SCRIPTS / 'karis_error_report.py'), str(self.csv)],
                             capture_output=True, text=True, check=True).stdout
        self.assertIn('ik -> planned', out)
        self.assertIn('largest single step', out)
        self.assertIn('final', out)
        self.assertIn('shoulder_pitch', out)
        # residual final bias +3.0,-1.0,-1.0 with zero scatter; current comp 0.5 in X.
        self.assertIn('suggested --bias-comp-mm 3.50,-1.00,-1.00', out)


class ActionStageLogTests(unittest.TestCase):
    def test_writer_never_raises_and_reader_filters(self):
        with tempfile.TemporaryDirectory() as tmp:
            blocker = Path(tmp) / 'file'
            blocker.write_text('x')
            record = g1_stage_log.StageRecord(ARM_JOINT_NAMES[7:], {'success_hold_mode': 'measured'})
            self.assertFalse(g1_stage_log.append_record(record, str(blocker / 'sub/log.jsonl')))
            with patch.dict(os.environ, {'G1_STAGE_LOG': 'off'}):
                self.assertIsNone(g1_stage_log.stage_log_path())
            log = Path(tmp) / 'action_stages.jsonl'
            before = time.time() - 0.01
            left = g1_stage_log.StageRecord(ARM_JOINT_NAMES[:7], {})
            left.set(outcome='success')
            right = g1_stage_log.StageRecord(ARM_JOINT_NAMES[7:], {})
            right.stage('settled', np.arange(14) * 0.01)
            right.set(outcome='abort', final_q=np.zeros(14), settle_time_s=float('nan'))
            self.assertTrue(g1_stage_log.append_record(left, str(log)))
            self.assertTrue(g1_stage_log.append_record(right, str(log)))
            found = stages.read_action_stage_record(log, 'right', before, timeout_s=0)
            self.assertEqual(found['outcome'], 'abort')
            self.assertAlmostEqual(found['stages']['settled']['q'][13], 0.13)
            self.assertIsNone(stages.read_action_stage_record(log, 'right', time.time() + 5, timeout_s=0))


def install_ros_stubs():
    """Minimal ROS module stand-ins so ros2_headless_moveit_action imports offline."""
    class Node:
        def get_logger(self):
            return self._logger

        def get_clock(self):
            return SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: None))

    class Result:
        SUCCESSFUL = 0
        PATH_TOLERANCE_VIOLATED = -4
        GOAL_TOLERANCE_VIOLATED = -5

        def __init__(self):
            self.error_code = None
            self.error_string = ''

    class Feedback:
        def __init__(self):
            self.header = SimpleNamespace()

    fjt = SimpleNamespace(Result=Result, Feedback=Feedback)
    mods = {
        'rclpy': types.ModuleType('rclpy'),
        'rclpy.action': types.ModuleType('rclpy.action'),
        'rclpy.callback_groups': types.ModuleType('rclpy.callback_groups'),
        'rclpy.executors': types.ModuleType('rclpy.executors'),
        'rclpy.node': types.ModuleType('rclpy.node'),
        'control_msgs': types.ModuleType('control_msgs'),
        'control_msgs.action': types.ModuleType('control_msgs.action'),
        'trajectory_msgs': types.ModuleType('trajectory_msgs'),
        'trajectory_msgs.msg': types.ModuleType('trajectory_msgs.msg'),
        'ament_index_python': types.ModuleType('ament_index_python'),
        'ament_index_python.packages': types.ModuleType('ament_index_python.packages'),
    }
    mods['rclpy'].ok = lambda: True
    for name in ('ActionServer', 'GoalResponse', 'CancelResponse'):
        setattr(mods['rclpy.action'], name, object)
    mods['rclpy.callback_groups'].ReentrantCallbackGroup = object
    mods['rclpy.executors'].MultiThreadedExecutor = object
    mods['rclpy.node'].Node = Node
    mods['control_msgs.action'].FollowJointTrajectory = fjt
    mods['trajectory_msgs.msg'].JointTrajectoryPoint = SimpleNamespace
    mods['ament_index_python.packages'].get_package_share_directory = lambda name: '/nonexistent'
    if 'yaml' not in sys.modules:
        try:
            import yaml  # noqa: F401
        except ImportError:
            mods['yaml'] = types.ModuleType('yaml')
    return mods


class FakeXR:
    """Perfect-tracking XR that records every request; sag_rad offsets measured q."""
    def __init__(self, start, sag_rad=0.0, fail_after=None):
        self.cmd = np.asarray(start, dtype=float).copy()
        self.sag = sag_rad
        self.sent = []
        self.calls = 0
        self.fail_after = fail_after

    def state(self):
        self.calls += 1
        if self.fail_after is not None and self.calls > self.fail_after:
            raise RuntimeError('Stale/absent physical XR feedback')
        q = self.cmd + self.sag
        return {'source': 'trajectory', 'weight_ramp_complete': True}, q, np.zeros(14)

    def send(self, q, source, seq, retain_final_target=False):
        self.sent.append((source, np.asarray(q, dtype=float).copy(), retain_final_target))
        if source == 'trajectory' or retain_final_target:
            self.cmd = np.asarray(q, dtype=float).copy()
        return {'kind': 'sample_ack'}


class ActionServerSimulationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.patcher = patch.dict(sys.modules, install_ros_stubs())
        cls.patcher.start()
        sys.modules.pop('ros2_headless_moveit_action', None)
        import ros2_headless_moveit_action as action
        cls.action = action

    @classmethod
    def tearDownClass(cls):
        sys.modules.pop('ros2_headless_moveit_action', None)
        cls.patcher.stop()

    def make_node(self, log_path, hold_mode):
        node = self.action.HeadlessMoveItAction.__new__(self.action.HeadlessMoveItAction)
        node.lock = threading.Lock()
        node.busy = True
        node.goal_check_mode = 'joint'
        node.wrist_fk = None
        node.wrist_corrector = None
        node.wrist_correction_mode = 'preview'
        node.wrist_pos_limit = 0.005
        node.wrist_rot_limit = math.radians(2.0)
        node.max_displacement_rad = 0.0
        node.short_goal_velocity_limits = np.full(14, 3.0)
        node.success_hold_mode = hold_mode
        node.stage_log = str(log_path)
        node.messages = []
        logger = SimpleNamespace(warn=node.messages.append, error=node.messages.append,
                                 info=node.messages.append)
        node._logger = logger
        return node

    def goal(self, start, delta=0.03):
        end = np.asarray(start[7:]) + delta
        points = []
        for t, q in ((0.0, start[7:]), (0.3, (np.asarray(start[7:]) + end) / 2), (0.6, end)):
            sec = int(t)
            points.append(SimpleNamespace(
                time_from_start=SimpleNamespace(sec=sec, nanosec=int(round((t - sec) * 1e9))),
                positions=list(q), velocities=[]))
        traj = SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=0, nanosec=0)),
                               joint_names=list(ARM_JOINT_NAMES[7:]), points=points)
        goal = SimpleNamespace(request=SimpleNamespace(trajectory=traj),
                               is_cancel_requested=False, is_active=True, done=[])
        goal.succeed = lambda: goal.done.append('succeed')
        goal.abort = lambda: goal.done.append('abort')
        goal.canceled = lambda: goal.done.append('canceled')
        goal.publish_feedback = lambda fb: None
        return goal

    def run_goal(self, hold_mode, fake):
        with tempfile.TemporaryDirectory() as tmp:
            log = Path(tmp) / 'action_stages.jsonl'
            node = self.make_node(log, hold_mode)
            goal = self.goal(fake.cmd)
            with patch.object(self.action, 'state', fake.state), \
                    patch.object(self.action, 'send', fake.send):
                result = node.execute(goal)
            lines = log.read_text(encoding='utf-8').splitlines() if log.exists() else []
            return node, goal, result, [json.loads(line) for line in lines]

    def test_default_measured_hold_and_stage_record(self):
        start = np.linspace(-0.2, 0.2, 14)
        fake = FakeXR(start, sag_rad=0.002)
        node, goal, result, records = self.run_goal('measured', fake)
        self.assertEqual(goal.done, ['succeed'])
        source, q, retain = fake.sent[-1]
        self.assertEqual((source, retain), ('hold', False))
        np.testing.assert_allclose(q[7:], start[7:] + 0.03 + 0.002)  # measured, as before
        self.assertEqual(len(records), 1)
        rec = records[0]
        self.assertEqual(rec['schema'], 'G1_STAGE_LOG_V1')
        self.assertEqual((rec['outcome'], rec['hold'], rec['arms']), ('success', 'measured', ['right']))
        self.assertEqual(set(rec['stages']), {'start', 'track_end', 'settled'})
        self.assertAlmostEqual(rec['final_q'][13], start[13] + 0.03, places=6)
        self.assertTrue(rec['settled_within_band'])
        self.assertGreaterEqual(rec['max_track_error_rad'], 0.0019)

    def test_target_hold_retains_final_q(self):
        start = np.linspace(-0.2, 0.2, 14)
        fake = FakeXR(start, sag_rad=0.002)
        _, goal, _, records = self.run_goal('target', fake)
        self.assertEqual(goal.done, ['succeed'])
        source, q, retain = fake.sent[-1]
        self.assertEqual((source, retain), ('hold', True))
        np.testing.assert_allclose(q[7:], start[7:] + 0.03)  # planned final joints
        self.assertEqual(records[0]['hold'], 'target')

    def test_target_hold_falls_back_when_xr_refuses(self):
        start = np.linspace(-0.2, 0.2, 14)
        fake = FakeXR(start)
        original = fake.send

        def refusing(q, source, seq, retain_final_target=False):
            if retain_final_target:
                raise RuntimeError('XR did not accept selected sample')
            return original(q, source, seq, retain_final_target)
        fake.send = refusing
        _, goal, _, records = self.run_goal('target', fake)
        self.assertEqual(goal.done, ['succeed'])
        self.assertEqual(fake.sent[-1][0], 'hold')
        self.assertFalse(fake.sent[-1][2])
        self.assertEqual(records[0]['hold'], 'measured_fallback')

    def test_abort_is_logged(self):
        start = np.linspace(-0.2, 0.2, 14)
        fake = FakeXR(start, fail_after=6)
        _, goal, result, records = self.run_goal('measured', fake)
        self.assertEqual(goal.done, ['abort'])
        self.assertEqual(records[0]['outcome'], 'abort')
        self.assertIn('Stale', records[0]['error'])
        self.assertEqual(result.error_code, -4)

    def test_unwritable_stage_log_does_not_change_outcome(self):
        start = np.linspace(-0.2, 0.2, 14)
        fake = FakeXR(start)
        with tempfile.TemporaryDirectory() as tmp:
            blocker = Path(tmp) / 'file'
            blocker.write_text('x')
            node = self.make_node(blocker / 'no/log.jsonl', 'measured')
            goal = self.goal(fake.cmd)
            with patch.object(self.action, 'state', fake.state), \
                    patch.object(self.action, 'send', fake.send):
                result = node.execute(goal)
        self.assertEqual(goal.done, ['succeed'])
        self.assertEqual(result.error_code, 0)
        self.assertTrue(any('G1_STAGE_LOG write failed' in str(m) for m in node.messages))


class XRRetainedHoldTests(unittest.TestCase):
    def control(self, measured_offset=0.002):
        import socketserver
        # Windows has no Unix-socket server class; only the module import needs it.
        with patch.object(socketserver, 'ThreadingUnixStreamServer',
                          socketserver.ThreadingTCPServer, create=True):
            import xr_headless_moveit as headless
        c = headless.Control.__new__(headless.Control)
        c.np = np
        c.lock = threading.RLock()
        c.active = True
        c.started = time.monotonic() - 5.0
        c.source = 'trajectory'
        c.last_q = np.linspace(-0.2, 0.2, 14)
        c.last_seq = 5
        c.last_sample_at = time.monotonic()
        measured = c.last_q + measured_offset
        c.measured = lambda: (measured, np.zeros(14))
        c.gravity = lambda q: np.zeros(14)
        return headless, c, measured

    def test_success_hold_target_is_opt_in_and_bounded(self):
        headless, c, measured = self.control()
        request = dict(protocol=headless.PROTOCOL, kind='sample', source='hold', seq=6,
                       q=c.last_q.tolist(), retain_final_target=True)
        clean = {k: v for k, v in os.environ.items()
                 if k not in ('G1_SUCCESS_HOLD_MODE', 'G1_WRIST_CORRECTION_MODE',
                              'G1_WRIST_CORRECTION_OPERATOR_ACK')}
        with patch.dict(os.environ, clean, clear=True):
            with self.assertRaisesRegex(ValueError, 'Retained HOLD requires'):
                c.handle(request)
        with patch.dict(os.environ, dict(clean, G1_SUCCESS_HOLD_MODE='target'), clear=True):
            target = c.last_q.copy()
            c.handle(request)
            np.testing.assert_allclose(c.last_q, target)
            # Jump limit (0.003 rad from the last trajectory target) still applies.
            _, c2, _ = self.control()
            c2.source = 'trajectory'
            jump = dict(request, q=(c2.last_q + 0.004).tolist())
            with self.assertRaisesRegex(ValueError, 'cannot jump'):
                c2.handle(jump)
            # Distance limit (0.05 rad from measured) still applies.
            _, c3, _ = self.control(measured_offset=0.06)
            with self.assertRaisesRegex(ValueError, 'farther than 0.05rad'):
                c3.handle(dict(request, q=c3.last_q.tolist()))


class SourceContractTests(unittest.TestCase):
    def test_planner_flags_and_defaults(self):
        text = (SCRIPTS / 'karis_object_review_execute.py').read_text(encoding='utf-8')
        tree = ast.parse(text)
        self.assertIn("'--goal-joint-tolerance', type=float, default=0.001", text)
        self.assertIn("'--bias-comp-mm', default='0,0,0'", text)
        for flag in ('--stage-log', '--action-stage-log', '--run-label'):
            self.assertIn(f"'{flag}'", text)
        functions = {n.name for n in ast.walk(tree) if isinstance(n, ast.FunctionDef)}
        self.assertTrue({'plan_joint_goal', 'log_motion_stages', 'measured_arm_joints_after'} <= functions)
        self.assertIn('part.tolerance_above = self.goal_joint_tolerance', text)
        self.assertIn('import karis_motion_stages as stages', text)

    def test_benchmark_requires_typed_execute(self):
        text = (SCRIPTS / 'karis_motion_benchmark.py').read_text(encoding='utf-8')
        ast.parse(text)
        self.assertIn("if answer in ('execute', 'skip', 'quit')", text)
        self.assertIn('require_objects=False', text)
        # Every physical call is preceded by an ask() in the same method.
        for call in ('execute_named_trajectory(', 'self.planner.execute()'):
            idx = text.index(call)
            self.assertGreater(idx, text.rindex('auto_or_ask(', 0, idx))
        # Auto mode is opt-in, gated by the direct-path check and falls back to ask().
        self.assertIn("'--auto-execute', action='store_true'", text)
        gate = text[text.index('def auto_or_ask'):text.index('def show')]
        self.assertIn('return ask(prompt)', gate)
        self.assertLess(gate.index('direct_path_problems'), gate.index("return 'execute'"))
        self.assertIn("!= 'auto'", text)

    def test_run_script_and_action_server_defaults(self):
        run = (SCRIPTS / 'run_g1.sh').read_text(encoding='utf-8')
        self.assertIn('export G1_SUCCESS_HOLD_MODE="${G1_SUCCESS_HOLD_MODE:-measured}"', run)
        self.assertIn('export G1_STAGE_LOG=', run)
        subprocess.run(['bash', '-n', str(SCRIPTS / 'run_g1.sh')], check=True) if os.name != 'nt' else None
        server = (BRIDGE / 'ros2_headless_moveit_action.py').read_text(encoding='utf-8')
        self.assertIn("os.environ.get('G1_SUCCESS_HOLD_MODE', 'measured')", server)
        self.assertIn('G1_STAGE_LOG_V1', server)
        self.assertIn('append_record(stage_record', server)


if __name__ == '__main__':
    unittest.main()
