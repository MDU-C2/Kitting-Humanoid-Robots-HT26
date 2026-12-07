#!/usr/bin/env python3
"""Offline tests for G1_CORRECTION_ANTIWINDUP_V1 (no ROS, DDS or motors).

Run from ros2_ws/tests:  python3 -m unittest test_correction_antiwindup
"""
import sys
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
BRIDGE = ROOT / 'src/g1_xr_bridge'
SCRIPTS = ROOT / 'scripts'
URDF = ROOT / 'src/g1_description/urdf/g1_29dof_with_inspire_hand_ftp.urdf'
if str(BRIDGE) not in sys.path:
    sys.path.insert(0, str(BRIDGE))

from g1_wrist_pose import WristFK  # noqa: E402
from g1_wrist_correction import (WristCorrection, CorrectionError,  # noqa: E402
                                 JointResponseEstimator, limits_from_urdf, parse_joint_cost)
from xr_arm_trajectory import ARM_JOINT_NAMES  # noqa: E402

WRIST = ['right_wrist_yaw_link']
COST = parse_joint_cost('shoulder_pitch=4,shoulder_roll=2')
LIMIT = 0.012
# Logged goals (2026-12-04): IK goal and settled joints of the right arm.
CASES = {
    'p5-like right_far': ([-0.880597, 0.005697, -0.174157, 1.211699, -1.567579, 0.111392, -0.370995],
                          [-0.857184, 0.002649, -0.176875, 1.204582, -1.563174, 0.111628, -0.356628]),
    'right_rotated': ([-0.351745, -0.079602, 0.412555, 0.432112, -0.962769, 1.186376, -0.414594],
                      [-0.341371, -0.081948, 0.410472, 0.430545, -0.951823, 1.176924, -0.397991]),
    'right_center': ([-0.335739, -0.615668, 0.865689, 0.224325, -0.582939, 0.574274, -0.477593],
                     [-0.324053, -0.604832, 0.866364, 0.219923, -0.577400, 0.569276, -0.464796]),
}
# Static friction: a joint stays put until its unrealised correction exceeds
# the threshold, then jumps the whole backlog (stick-slip).
STICK = np.concatenate([np.zeros(7), [0.006, 0.003, 0.002, 0.002, 0.0055, 0.002, 0.002]])


def arm(values):
    return np.concatenate([np.zeros(7), values])


class AntiWindupTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.fk = WristFK(str(URDF), ARM_JOINT_NAMES)
        cls.limits = limits_from_urdf(str(URDF), ARM_JOINT_NAMES)

    def corrector(self, lead):
        return WristCorrection(self.fk, self.limits, pos_tol=0.002, rot_tol_deg=1.0,
                               joint_cost=COST, lead_limit=lead)

    def run_plant(self, lead, goal, settled):
        corrector = self.corrector(lead)
        measured, command, start = settled.copy(), goal.copy(), settled.copy()
        estimator, biggest_jump = JointResponseEstimator(), 0.0
        for _ in range(5):
            if corrector.metrics(goal, measured, WRIST)[0]:
                return True, biggest_jump
            proposal = corrector.propose(goal, measured, command, WRIST,
                                         response_gains=estimator.gains, start_measured_q=start)
            if lead > 0:
                lag = (proposal - goal) - (measured - start)
                self.assertLessEqual(np.max(np.abs(lag)), lead + 1e-9)
            before, previous, command = measured.copy(), command, proposal
            lag = (command - goal) - (measured - start)
            jump = np.where(np.abs(lag) > STICK, lag, 0.0)
            measured = measured + jump
            biggest_jump = max(biggest_jump, float(np.max(np.abs(jump))))
            estimator.observe(command - previous, measured - before)
        return corrector.metrics(goal, measured, WRIST)[0], biggest_jump

    def test_off_is_the_previous_solution(self):
        goal, settled = (arm(v) for v in CASES['right_rotated'])
        a = WristCorrection(self.fk, self.limits, pos_tol=0.002, rot_tol_deg=1.0, joint_cost=COST)
        b = self.corrector(0.0)
        self.assertTrue(np.allclose(
            a.propose(goal, settled, goal, WRIST),
            b.propose(goal, settled, goal, WRIST, start_measured_q=settled), atol=1e-12))

    def test_stuck_joints_never_build_a_big_backlog(self):
        for name, (goal, settled) in CASES.items():
            with self.subTest(name):
                goal, settled = arm(goal), arm(settled)
                ok, jump = self.run_plant(LIMIT, goal, settled)
                self.assertTrue(ok)
                self.assertLessEqual(jump, LIMIT + 1e-9)

    def test_without_antiwindup_the_backlog_jumps_further(self):
        jumps = [self.run_plant(0.0, arm(g), arm(s))[1] for g, s in CASES.values()]
        self.assertGreater(max(jumps), LIMIT + 0.001)

    def test_invalid_settings_fail_closed(self):
        with self.assertRaises(CorrectionError):
            self.corrector(0.05)
        goal, settled = (arm(v) for v in CASES['right_center'])
        with self.assertRaises(CorrectionError):
            self.corrector(LIMIT).propose(goal, settled, goal, WRIST, start_measured_q=np.ones(3))

    def test_sources_wire_the_limit(self):
        action = (BRIDGE / 'ros2_headless_moveit_action.py').read_text(encoding='utf-8')
        self.assertIn("float(os.environ.get('G1_CORRECTION_LEAD_LIMIT', '0'))", action)
        self.assertIn('lead_limit=self.correction_lead_limit', action)
        self.assertIn('start_measured_q=start_measured', action)
        launcher = (SCRIPTS / 'run_g1_precise.sh').read_text(encoding='utf-8')
        self.assertIn('G1_CORRECTION_LEAD_LIMIT="${G1_CORRECTION_LEAD_LIMIT:-0.012}"', launcher)


if __name__ == '__main__':
    unittest.main()
