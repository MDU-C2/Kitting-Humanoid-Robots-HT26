#!/usr/bin/env python3
"""Offline tests for G1_CORRECTION_SPEED_CATCHUP_V1 (no ROS, DDS or motors).

Run from ros2_ws/tests:  python3 -m unittest test_correction_catchup
"""
import os
import sys
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
BRIDGE = ROOT / 'src/g1_xr_bridge'
SCRIPTS = ROOT / 'scripts'
if str(BRIDGE) not in sys.path:
    sys.path.insert(0, str(BRIDGE))

from g1_correction_speed import SpeedGuard, catchup_enabled  # noqa: E402

ROLL = 11  # right_wrist_roll_joint in the 14-joint arm vector


class Stop(Exception):
    pass


def vec(value, joint=ROLL):
    v = np.zeros(14)
    v[joint] = value
    return v


def release(guard, lag0, speeds, command=-0.9285, dt=0.02):
    """p6 right_rotated (2026-12-07): wrist roll -0.8983 while the command is
    ~-0.93 (24 mrad trajectory lag + 6 mrad step); it releases towards it."""
    measured = command - lag0
    out = []
    for s in speeds:
        measured += -s * dt                      # moves in -roll direction
        out.append(guard.check(vec(-s), 'fast', vec(measured), vec(command)))
    return out, measured


class CatchupTests(unittest.TestCase):
    def guard(self):
        return SpeedGuard(True, Stop, catchup=True)

    def test_p6_release_towards_the_command_is_tolerated(self):
        spikes, measured = release(self.guard(), -0.030, [0.172, 0.209, 0.20, 0.18, 0.15, 0.13])
        self.assertTrue(all('catching up' in s for s in spikes))
        self.assertGreater(measured, -0.9285)    # still behind, never past

    def test_same_release_aborts_without_catchup(self):
        with self.assertRaisesRegex(Stop, 'for 3 samples'):
            release(SpeedGuard(True, Stop), -0.030, [0.172, 0.209, 0.20])

    def test_moving_away_from_the_command_aborts(self):
        guard = self.guard()
        with self.assertRaisesRegex(Stop, 'for 3 samples'):
            for _ in range(3):   # lag says "go negative", joint moves positive
                guard.check(vec(+0.2), 'fast', vec(-0.90), vec(-0.93))

    def test_overshoot_past_the_command_aborts(self):
        guard = self.guard()
        with self.assertRaisesRegex(Stop, 'for 3 samples'):
            for _ in range(3):   # already past the command, still moving on
                guard.check(vec(-0.2), 'fast', vec(-0.935), vec(-0.93))

    def test_large_lag_is_not_catch_up(self):
        guard = self.guard()
        with self.assertRaisesRegex(Stop, 'for 3 samples'):
            for _ in range(3):
                guard.check(vec(-0.2), 'fast', vec(-0.87), vec(-0.93))   # 60 mrad

    def test_long_catch_up_and_hard_limit_still_abort(self):
        guard = self.guard()
        with self.assertRaisesRegex(Stop, 'catching up for 11 samples'):
            for _ in range(11):
                guard.check(vec(-0.15), 'fast', vec(-0.90), vec(-0.93))
        # p8 right_far: wrist roll released at 0.324 rad/s towards its command.
        self.assertIn('catching up', self.guard().check(vec(-0.324), 'fast', vec(-0.90), vec(-0.93)))
        with self.assertRaisesRegex(Stop, '0.46.* > 0.45 hard limit'):
            self.guard().check(vec(-0.46), 'fast', vec(-0.90), vec(-0.93))
        with self.assertRaisesRegex(Stop, '> 0.30 hard limit'):     # away from the command
            self.guard().check(vec(+0.324), 'fast', vec(-0.90), vec(-0.93))
        with self.assertRaisesRegex(Stop, '> 0.30 hard limit'):     # no positions known
            self.guard().check(vec(-0.324), 'fast')
        with self.assertRaisesRegex(Stop, '> 0.30 hard limit'):     # catch-up off
            SpeedGuard(True, Stop).check(vec(-0.324), 'fast', vec(-0.90), vec(-0.93))

    def test_a_second_fast_joint_must_also_catch_up(self):
        v = vec(-0.2)
        v[7] = 0.2                                # shoulder pitch, no lag
        guard = self.guard()
        with self.assertRaisesRegex(Stop, 'for 3 samples'):
            for _ in range(3):
                guard.check(v, 'fast', vec(-0.90), vec(-0.93))

    def test_calm_sample_resets_and_missing_positions_fall_back(self):
        guard = self.guard()
        for _ in range(8):
            guard.check(vec(-0.2), 'fast', vec(-0.90), vec(-0.93))
        self.assertIsNone(guard.check(vec(0.01), 'fast', vec(-0.93), vec(-0.93)))
        self.assertEqual(guard.run, 0)
        with self.assertRaisesRegex(Stop, 'for 3 samples'):
            for _ in range(3):
                guard.check(vec(-0.2), 'fast')

    def test_settings(self):
        with self.assertRaises(ValueError):
            SpeedGuard(False, Stop, catchup=True)
        with self.assertRaises(ValueError):
            SpeedGuard(True, Stop, catchup=True, catchup_lag=0.2)
        with self.assertRaises(ValueError):
            SpeedGuard(True, Stop, catchup=True, catchup_hard_limit=0.8)
        with patch.dict(os.environ, {'G1_CORRECTION_SPEED_FILTER': '0', 'G1_CORRECTION_SPEED_CATCHUP': '1'}):
            with self.assertRaises(ValueError):
                catchup_enabled()
        with patch.dict(os.environ, {'G1_CORRECTION_SPEED_FILTER': '1'}):
            os.environ.pop('G1_CORRECTION_SPEED_CATCHUP', None)
            self.assertFalse(catchup_enabled())

    def test_sources_wire_catch_up(self):
        action = (BRIDGE / 'ros2_headless_moveit_action.py').read_text(encoding='utf-8')
        body = action[action.index('    def _correct_wrist('):]
        body = body[:body.index('\n    def ', 10)]
        self.assertIn('catchup=self.correction_speed_catchup', body)
        self.assertIn("before correction', actual, current_cmd)", body)
        self.assertIn("during correction', physical, command)", body)
        self.assertIn("while correcting', physical, current_cmd)", body)
        launcher = (SCRIPTS / 'run_g1_precise.sh').read_text(encoding='utf-8')
        self.assertIn('G1_CORRECTION_SPEED_CATCHUP="${G1_CORRECTION_SPEED_CATCHUP:-1}"', launcher)


if __name__ == '__main__':
    unittest.main()
