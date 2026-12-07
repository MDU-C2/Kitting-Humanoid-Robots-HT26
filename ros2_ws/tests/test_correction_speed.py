#!/usr/bin/env python3
"""Offline tests for G1_CORRECTION_SPEED_FILTER_V1 (no ROS, DDS or motors).

Run from ros2_ws/tests:  python3 -m unittest test_correction_speed
"""
import os
import sys
import unittest
from pathlib import Path
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
BRIDGE = ROOT / 'src/g1_xr_bridge'
SCRIPTS = ROOT / 'scripts'
if str(BRIDGE) not in sys.path:
    sys.path.insert(0, str(BRIDGE))

from g1_correction_speed import SpeedGuard, filter_enabled  # noqa: E402


class Stop(Exception):
    pass


def speeds(value, joint=5):
    v = [0.0] * 14
    v[joint] = value
    return v


class SpeedGuardTests(unittest.TestCase):
    def test_default_is_the_original_single_sample_abort(self):
        with patch.dict(os.environ, {}, clear=False):
            os.environ.pop('G1_CORRECTION_SPEED_FILTER', None)
            self.assertFalse(filter_enabled())
        guard = SpeedGuard(False, Stop)
        self.assertIsNone(guard.check(speeds(0.119), 'msg'))
        with self.assertRaisesRegex(Stop, '^msg$'):
            guard.check(speeds(0.121), 'msg')

    def test_filter_tolerates_a_short_stick_slip_spike(self):
        guard = SpeedGuard(True, Stop, [f'j{i}' for i in range(14)])
        self.assertIn('j5 0.200rad/s sample 1/3', guard.check(speeds(0.20), 'msg'))
        self.assertIsNotNone(guard.check(speeds(0.15), 'msg'))
        self.assertIsNone(guard.check(speeds(0.01), 'msg'))  # run resets
        self.assertIsNotNone(guard.check(speeds(0.13), 'msg'))
        self.assertEqual(guard.tolerated, 3)

    def test_filter_still_aborts_sustained_or_violent_motion(self):
        guard = SpeedGuard(True, Stop)
        guard.check(speeds(0.13), 'msg')
        guard.check(speeds(0.13), 'msg')
        with self.assertRaisesRegex(Stop, 'for 3 samples'):
            guard.check(speeds(0.13), 'msg')
        with self.assertRaisesRegex(Stop, 'hard limit'):
            SpeedGuard(True, Stop).check(speeds(0.31), 'msg')
        with self.assertRaisesRegex(Stop, 'non-finite'):
            SpeedGuard(True, Stop).check(speeds(float('nan')), 'msg')

    def test_invalid_env_value_is_rejected(self):
        with patch.dict(os.environ, {'G1_CORRECTION_SPEED_FILTER': 'yes'}):
            with self.assertRaises(ValueError):
                filter_enabled()

    def test_action_server_uses_the_guard_everywhere(self):
        full = (BRIDGE / 'ros2_headless_moveit_action.py').read_text(encoding='utf-8')
        start = full.index('    def _correct_wrist(')
        text = full[start:full.index('\n    def ', start + 10)]
        # Inside the correction every speed check goes through the guard;
        # the watchdogs of ordinary trajectory execution stay unchanged.
        self.assertNotIn('> 0.12', text)
        self.assertGreaterEqual(full.count('np.max(np.abs(velocity)) > 0.12'), 1)
        self.assertEqual(text.count("speed_ok(velocity, '"), 2)
        self.assertIn("while not speed_ok(dq, 'Measured joint speed above 0.12rad/s before correction', actual, current_cmd)", text)
        # The 0.15 rad hardware tracking watchdogs are untouched.
        self.assertEqual(text.count('np.max(np.abs(physical - command)) > 0.15'), 1)
        self.assertEqual(text.count('np.max(np.abs(physical - current_cmd)) > 0.15'), 1)
        launcher = (SCRIPTS / 'run_g1_precise.sh').read_text(encoding='utf-8')
        self.assertIn('G1_CORRECTION_SPEED_FILTER="${G1_CORRECTION_SPEED_FILTER:-1}"', launcher)


if __name__ == '__main__':
    unittest.main()
