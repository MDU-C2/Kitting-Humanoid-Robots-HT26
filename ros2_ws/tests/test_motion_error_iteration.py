#!/usr/bin/env python3
"""Offline tests for the motion-error iteration tooling (no ROS, DDS or motors)."""
import csv
import json
import math
import os
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
SCRIPTS = ROOT / 'scripts'
BRIDGE = ROOT / 'src/g1_xr_bridge'
sys.path.insert(0, str(SCRIPTS))
sys.path.insert(0, str(BRIDGE))

import karis_motion_stages as stages  # noqa: E402
import karis_error_report as report  # noqa: E402


def quat_about_z(deg):
    h = math.radians(deg) / 2
    return (0.0, 0.0, math.sin(h), math.cos(h))


class PoseMathTests(unittest.TestCase):
    def test_compose_and_relative_round_trip(self):
        parent = ((0.2, -0.1, 0.07), (-math.sqrt(0.5), 0.0, 0.0, math.sqrt(0.5)))
        offset = ((0.0415, 0.012, 0.12), quat_about_z(30))
        child = stages.compose(parent, offset)
        back = stages.relative_transform(parent, child)
        np.testing.assert_allclose(back[0], offset[0], atol=1e-9)
        self.assertLess(stages.rotation_error_deg(back[1], offset[1]), 1e-6)

    def test_pose_error_signs_and_rotation(self):
        desired = ((0.2, 0.0, 0.1), quat_about_z(0))
        actual = ((0.203, -0.004, 0.1), quat_about_z(2))
        dx, dy, dz, d3, rot = stages.pose_error(desired, actual)
        self.assertAlmostEqual(dx, 3.0, places=6)
        self.assertAlmostEqual(dy, -4.0, places=6)
        self.assertAlmostEqual(d3, 5.0, places=6)
        self.assertAlmostEqual(rot, 2.0, places=6)

    def test_joint_error_reports_worst_joint(self):
        ref = {'a': 0.0, 'b': 1.0}
        worst, name = stages.joint_error(ref, {'a': 0.002, 'b': 0.995}, ('a', 'b'))
        self.assertAlmostEqual(worst, 0.005)
        self.assertEqual(name, 'b')


class StageRecordMatchTests(unittest.TestCase):
    def test_matches_final_joints_and_ignores_older_goals(self):
        names = [f'right_j{i}' for i in range(7)]
        final = {n: 0.1 * i for i, n in enumerate(names)}
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'stages.jsonl'
            other = dict(goal_wall_start=1000.0, joint_names=names,
                         final_q=[v + 0.2 for v in final.values()], outcome='success')
            match = dict(goal_wall_start=1000.5, joint_names=names,
                         final_q=list(final.values()), outcome='success_hold_target')
            path.write_text(json.dumps(match) + '\n' + json.dumps(other) + '\n')
            found = stages.find_stage_record(path, names, final, not_before_wall=1000.0)
            self.assertEqual(found['outcome'], 'success_hold_target')
            # A goal sent later than every record must not match an old record.
            self.assertIsNone(stages.find_stage_record(path, names, final, not_before_wall=2000.0))
            self.assertIsNone(stages.find_stage_record(Path(tmp) / 'missing', names, final, 0.0))

    def test_append_rows_refuses_foreign_header(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'rows.csv'
            path.write_text('a,b\n1,2\n')
            with self.assertRaisesRegex(ValueError, 'different stage-log header'):
                stages.append_rows(path, [])


def synthetic_rows(label, bias_mm, flags_bias=(0.0, 0.0, 0.0), n=4):
    rows = []
    for i in range(n):
        for stage, scale in (('ik', 0.0), ('planned', 0.5), ('track_end', 0.9), ('final', 1.0)):
            err = [b * scale for b in bias_mm]
            desired = (0.2, -0.15, 0.07)
            pos_ = [d + e / 1000.0 for d, e in zip(desired, err)]
            rows.append({
                'run_label': label, 'execution_id': f'{label}{i}', 'timestamp_utc': '',
                'mode': 'bench', 'target_name': 't', 'repeat': 1, 'arm': 'right',
                'outcome': 'success', 'action_outcome': 'success', 'stage': stage,
                'link': 'right_wrist_yaw_link',
                'desired_x_m': desired[0], 'desired_y_m': desired[1], 'desired_z_m': desired[2],
                'pos_x_m': pos_[0], 'pos_y_m': pos_[1], 'pos_z_m': pos_[2],
                'err_x_mm': err[0], 'err_y_mm': err[1], 'err_z_mm': err[2],
                'err_3d_mm': math.sqrt(sum(e * e for e in err)), 'rot_err_deg': 0.5,
                'joint_err_max_rad': 0.0, 'joint_err_worst': '',
                'joints_json': json.dumps({'right_elbow_joint': 0.5 + 0.001 * scale}),
                'max_track_error_rad': '', 'settle_time_s': '',
                'flags_json': json.dumps({'bias_comp_mm': list(flags_bias)}),
            })
    return rows


class ReportTests(unittest.TestCase):
    def test_report_stages_comparison_and_bias_suggestion(self):
        rows = synthetic_rows('r0', (2.0, -1.0, -3.0)) + \
            synthetic_rows('r1', (0.5, 0.0, -1.0), flags_bias=(2.0, -1.0, -3.0))
        out = report.Report()
        report.analyse(rows, [], 'all', out)
        text = '\n'.join(out.lines)
        self.assertIn('## r0 - right arm - 4 executions', text)
        self.assertIn('IK -> planned end (goal tolerance)', text)
        # r0: no bias applied, mean final error (2,-1,-3) -> suggest 2,-1,-3
        self.assertIn('--bias-comp-mm 2.0,-1.0,-3.0', text)
        # r1: bias (2,-1,-3) already applied plus residual (0.5,0,-1) -> 2.5,-1,-4
        self.assertIn('--bias-comp-mm 2.5,-1.0,-4.0', text)
        self.assertIn('## Round comparison - final stage', text)
        self.assertIn('Per-joint signed mean offset', text)

    def test_percentile_nearest_rank(self):
        self.assertEqual(report.percentile([1, 2, 3, 4, 5, 6, 7, 8, 9, 10], 0.95), 10)
        self.assertEqual(report.percentile([3.0], 0.95), 3.0)


class BenchmarkTargetTests(unittest.TestCase):
    def test_target_file_is_valid(self):
        data = json.loads((SCRIPTS / 'karis_benchmark_targets.json').read_text())
        self.assertEqual(data['frame'], 'pelvis')
        names = [t['name'] for t in data['targets']]
        self.assertEqual(len(names), len(set(names)))
        for arm in ('right', 'left'):
            self.assertGreaterEqual(sum(t['arm'] == arm for t in data['targets']), 4)
        for t in data['targets']:
            self.assertTrue(t['name'].startswith(t['arm'] + '_'))
            self.assertAlmostEqual(math.sqrt(sum(v * v for v in t['quat'])), 1.0, places=4)
            x, y, z = t['xyz']
            self.assertTrue(0.10 <= x <= 0.30 and 0.03 <= z <= 0.13, t['name'])
            self.assertTrue(y < 0 if t['arm'] == 'right' else y > 0, t['name'])


class SourceContractTests(unittest.TestCase):
    def test_action_server_defaults_keep_original_behaviour(self):
        src = (BRIDGE / 'ros2_headless_moveit_action.py').read_text()
        self.assertIn("os.environ.get('G1_SUCCESS_HOLD_MODE', 'measured')", src)
        self.assertIn("send(final_q, 'hold', seq, retain_final_target=True)", src)
        self.assertIn('self._write_stage_record(stage_record)', src)
        # Stage-log writes are inside finally (every outcome) and never raise.
        finally_block = src[src.rindex('        finally:'):]
        self.assertIn('_write_stage_record', finally_block)

    def test_planner_tolerance_is_configurable_with_historical_default(self):
        src = (SCRIPTS / 'karis_object_review_execute.py').read_text()
        self.assertNotIn('tolerance_above = 0.01', src)
        self.assertIn('part.tolerance_above = self.goal_tolerance', src)
        stage_src = (SCRIPTS / 'karis_motion_stages.py').read_text()
        self.assertIn("'--goal-joint-tolerance', type=float, default=0.01", stage_src)

    def test_run_script_exports_new_defaults(self):
        src = (SCRIPTS / 'run_g1.sh').read_text()
        self.assertIn('G1_SUCCESS_HOLD_MODE="${G1_SUCCESS_HOLD_MODE:-measured}"', src)
        self.assertIn('export G1_STAGE_LOG=', src)


class RetainedHoldTargetModeTests(unittest.TestCase):
    def make_control(self):
        import xr_headless_moveit as headless
        c = headless.Control.__new__(headless.Control)
        c.np = np
        c.lock = threading.RLock()
        c.active = True
        c.started = time.monotonic() - 5.0
        c.source = 'trajectory'
        c.last_q = np.linspace(-0.3, 0.3, 14)
        c.last_seq = 5
        c.last_sample_at = time.monotonic()
        measured = c.last_q.copy(); measured[3] += 0.01
        c.measured = lambda: (measured, np.zeros(14))
        c.gravity = lambda q: np.zeros(14)
        return headless, c, measured

    def test_hold_target_mode_allows_bounded_retained_hold(self):
        headless, c, _ = self.make_control()
        target = c.last_q.copy()
        request = dict(protocol=headless.PROTOCOL, kind='sample', source='hold', seq=6,
                       q=target.tolist(), retain_final_target=True)
        env = {'G1_SUCCESS_HOLD_MODE': 'target', 'G1_WRIST_CORRECTION_MODE': 'preview'}
        with patch.dict(os.environ, env, clear=False):
            c.handle(request)
        np.testing.assert_allclose(c.last_q, target)

    def test_hold_target_mode_still_rejects_jumps(self):
        headless, c, _ = self.make_control()
        jumped = c.last_q.copy(); jumped[0] += 0.01  # > 0.003 rad from last target
        request = dict(protocol=headless.PROTOCOL, kind='sample', source='hold', seq=6,
                       q=jumped.tolist(), retain_final_target=True)
        with patch.dict(os.environ, {'G1_SUCCESS_HOLD_MODE': 'target'}, clear=False):
            with self.assertRaisesRegex(ValueError, 'cannot jump'):
                c.handle(request)

    def test_measured_mode_rejects_retained_hold(self):
        headless, c, _ = self.make_control()
        request = dict(protocol=headless.PROTOCOL, kind='sample', source='hold', seq=6,
                       q=c.last_q.tolist(), retain_final_target=True)
        env = {'G1_SUCCESS_HOLD_MODE': 'measured', 'G1_WRIST_CORRECTION_MODE': 'preview'}
        with patch.dict(os.environ, env, clear=False):
            with self.assertRaisesRegex(ValueError, 'Retained HOLD requires'):
                c.handle(request)


if __name__ == '__main__':
    unittest.main()
