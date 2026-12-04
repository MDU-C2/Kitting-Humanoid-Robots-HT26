#!/usr/bin/env python3
"""Offline tests for G1_CORRECTION_JOINT_COST_V1 (no ROS, DDS or motors).

Run from ros2_ws/tests:  python3 -m unittest test_correction_joint_cost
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
                                 limits_from_urdf, parse_joint_cost)
from xr_arm_trajectory import ARM_JOINT_NAMES  # noqa: E402

WRIST = ['right_wrist_yaw_link']
# p4_ikmargin right_far repeat 2 (2026-12-04): IK goal and settled joints.
# The shoulder pitch sagged 23 mrad; correction later aborted on a shoulder slip.
GOAL = np.concatenate([np.zeros(7), [-0.880597, 0.005697, -0.174157, 1.211699,
                                     -1.567579, 0.111392, -0.370995]])
SETTLED = np.concatenate([np.zeros(7), [-0.857184, 0.002649, -0.176875, 1.204582,
                                        -1.563174, 0.111628, -0.356628]])
# Measured response from WRIST_ADAPTIVE_RESPONSE logs (loaded shoulder ~0.36).
RESPONSE = np.concatenate([np.ones(7), [0.36, 0.7, 0.8, 0.6, 0.5, 0.9, 1.0]])
PRECISE = 'shoulder_pitch=4,shoulder_roll=2'


class JointCostTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.fk = WristFK(str(URDF), ARM_JOINT_NAMES)
        cls.limits = limits_from_urdf(str(URDF), ARM_JOINT_NAMES)

    def corrector(self, cost=''):
        return WristCorrection(self.fk, self.limits, pos_tol=0.002, rot_tol_deg=1.0,
                               joint_cost=parse_joint_cost(cost))

    def test_parse(self):
        self.assertTrue(np.array_equal(parse_joint_cost(''), np.ones(7)))
        cost = parse_joint_cost(PRECISE)
        self.assertEqual(cost.tolist(), [4, 2, 1, 1, 1, 1, 1])
        for bad in ('elbow', 'knee=2', 'shoulder_pitch=0.5', 'shoulder_pitch=50', 'shoulder_pitch=x'):
            with self.assertRaises((CorrectionError, ValueError)):
                parse_joint_cost(bad)
        with self.assertRaises(CorrectionError):
            WristCorrection(self.fk, self.limits, joint_cost=np.ones(6))

    def test_unit_cost_is_the_original_solution(self):
        original = WristCorrection(self.fk, self.limits, pos_tol=0.002, rot_tol_deg=1.0)
        same = self.corrector('')
        a = original.propose(GOAL, SETTLED, GOAL, WRIST, response_gains=RESPONSE)
        b = same.propose(GOAL, SETTLED, GOAL, WRIST, response_gains=RESPONSE)
        self.assertTrue(np.allclose(a, b, atol=1e-12))

    def simulate(self, cost):
        """Plant: measured joints move response * commanded increment."""
        corrector = self.corrector(cost)
        measured, command, shoulder = SETTLED.copy(), GOAL.copy(), 0.0
        for _ in range(5):
            ok, _, _ = corrector.metrics(GOAL, measured, WRIST)
            if ok:
                return True, shoulder
            proposal = corrector.propose(GOAL, measured, command, WRIST, response_gains=RESPONSE)
            delta = proposal - command
            shoulder += abs(delta[7])
            measured, command = measured + RESPONSE * delta, proposal
        return corrector.metrics(GOAL, measured, WRIST)[0], shoulder

    def test_cost_moves_the_shoulder_less_and_still_converges(self):
        ok_plain, shoulder_plain = self.simulate('')
        ok_cost, shoulder_cost = self.simulate(PRECISE)
        self.assertTrue(ok_cost)
        self.assertLess(shoulder_cost, 0.8 * shoulder_plain,
                        f'{shoulder_cost*1000:.1f} vs {shoulder_plain*1000:.1f} mrad')
        # Step and offset caps still hold with a cost.
        proposal = self.corrector(PRECISE).propose(GOAL, SETTLED, GOAL, WRIST, response_gains=RESPONSE)
        self.assertLessEqual(np.max(np.abs(proposal - GOAL)), 0.008 + 1e-12)
        self.assertTrue(np.array_equal(proposal[:7], GOAL[:7]))

    def test_sources_wire_the_cost(self):
        action = (BRIDGE / 'ros2_headless_moveit_action.py').read_text(encoding='utf-8')
        self.assertIn("os.environ.get('G1_CORRECTION_JOINT_COST', '')", action)
        self.assertIn('joint_cost=parse_joint_cost(self.correction_joint_cost_text)', action)
        launcher = (SCRIPTS / 'run_g1_precise.sh').read_text(encoding='utf-8')
        self.assertIn('G1_CORRECTION_JOINT_COST="${G1_CORRECTION_JOINT_COST:-' + PRECISE + '}"', launcher)


if __name__ == '__main__':
    unittest.main()
