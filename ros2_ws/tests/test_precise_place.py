#!/usr/bin/env python3
"""Offline tests for G1_PRECISE_PLACE_V1 (no ROS, DDS or motors).

Run from ros2_ws/tests:  python3 -m unittest test_precise_place
"""
import ast
import math
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SCRIPTS = ROOT / 'scripts'
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

import karis_place_correction as pc  # noqa: E402


def quat_axis(axis, deg):
    n = math.sqrt(sum(v * v for v in axis))
    s = math.sin(math.radians(deg) / 2) / n
    return (axis[0] * s, axis[1] * s, axis[2] * s, math.cos(math.radians(deg) / 2))


WRIST_DOWN = (-math.sqrt(0.5), 0.0, 0.0, math.sqrt(0.5))
# Part held slightly off-centre and rotated in the palm.
HAND_OBJECT = ((0.11, 0.015, -0.02), quat_axis((0.2, 1.0, 0.3), 25.0))
SLOT = ((0.42, -0.18, 0.05), quat_axis((0, 0, 1), -90.0))
# Camera in pelvis (head ~0.45 m up, looking forward and down).
CAMERA = ((0.06, 0.0, 0.45), quat_axis((0, 1, 0), 50.0))


def seen_by_wrong_camera(true_pose, error):
    """What perception reports when the head is bent by `error` (camera frame)
    but TF still uses the nominal camera pose."""
    in_camera = pc.relative(CAMERA, true_pose)
    return pc.compose(CAMERA, pc.compose(error, in_camera))


class PlacementTests(unittest.TestCase):
    def assertPoseClose(self, a, b, mm=0.01, deg=0.01):
        pos, rot = pc.distance(a, b)
        self.assertLess(pos * 1000.0, mm, f'{pos * 1000:.3f} mm')
        self.assertLess(rot, deg, f'{rot:.3f} deg')

    def test_prediction_follows_the_wrist(self):
        wrist_grasp = ((0.35, -0.25, -0.05), WRIST_DOWN)
        obj_grasp = pc.compose(wrist_grasp, HAND_OBJECT)
        hand_object = pc.hand_object_transform(wrist_grasp, obj_grasp)
        self.assertPoseClose(hand_object, HAND_OBJECT)
        wrist_now = ((0.40, -0.05, 0.10), quat_axis((1, 0.2, 0), 140.0))
        self.assertPoseClose(pc.predict_held_object(wrist_now, hand_object),
                             pc.compose(wrist_now, HAND_OBJECT))

    def test_correction_puts_the_object_on_the_slot(self):
        wrist_now = ((0.40, -0.03, 0.15), quat_axis((1, 0, 0), 120.0))
        obj_now = pc.compose(wrist_now, HAND_OBJECT)
        result = pc.placement_correction(obj_now, SLOT, wrist_now)
        self.assertPoseClose(pc.compose(result['wrist_goal'], HAND_OBJECT), SLOT)
        self.assertAlmostEqual(pc.placement_error(pc.compose(result['wrist_goal'], HAND_OBJECT),
                                                  SLOT)[0], 0.0, places=6)
        offset = ((0.0, 0.0, 0.012), quat_axis((0, 0, 1), 180.0))
        lifted = pc.placement_correction(obj_now, SLOT, wrist_now, place_offset=offset,
                                         approach_m=0.08)
        placed = pc.compose(lifted['wrist_goal'], HAND_OBJECT)
        target = pc.compose(SLOT, offset)
        self.assertAlmostEqual(placed[0][2] - target[0][2], 0.08, places=6)
        self.assertPoseClose(((placed[0][0], placed[0][1], placed[0][2] - 0.08), placed[1]), target)

    def bent_head(self, deg):
        """Head rotated `deg` about a neck pivot 8 cm below the camera."""
        pivot = ((0.0, 0.08, 0.0), (0.0, 0.0, 0.0, 1.0))
        turn = ((0.0, 0.0, 0.0), quat_axis((1, 0.5, 0.2), deg))
        return pc.compose(pc.compose(pivot, turn), pc.inverse(pivot))

    def inspection_wrist(self, turn_deg):
        """~10 cm above and ~15 cm beside the slot; turn_deg from the placing orientation."""
        place_q = pc.compose(SLOT, pc.inverse(HAND_OBJECT))[1]
        q = pc.compose(((0, 0, 0), place_q), ((0, 0, 0), quat_axis((1, 0, 0), turn_deg)))[1]
        return ((0.42 - 0.10, -0.18 + 0.15, 0.05 + 0.10), q)

    def placed_error(self, seen_obj, seen_slot, wrist_now):
        goal = pc.placement_correction(seen_obj, seen_slot, wrist_now)['wrist_goal']
        return pc.placement_error(pc.compose(goal, HAND_OBJECT), SLOT)

    def test_camera_error_cancels_only_without_turning_the_hand(self):
        error = self.bent_head(1.0)
        absolute_mm, _ = pc.placement_error(seen_by_wrong_camera(SLOT, error), SLOT)
        self.assertGreater(absolute_mm, 6.0)
        same = self.inspection_wrist(0.0)
        mm, _ = self.placed_error(seen_by_wrong_camera(pc.compose(same, HAND_OBJECT), error),
                                  seen_by_wrong_camera(SLOT, error), same)
        self.assertLess(mm, 3.0)
        # Palm up to the camera: the error does not cancel, it grows.
        palm_up = self.inspection_wrist(160.0)
        mm, _ = self.placed_error(seen_by_wrong_camera(pc.compose(palm_up, HAND_OBJECT), error),
                                  seen_by_wrong_camera(SLOT, error), palm_up)
        self.assertGreater(mm, absolute_mm)

    def test_tag_refresh_fixes_palm_up_inspection(self):
        error = self.bent_head(1.0)
        true_camera = pc.compose(CAMERA, error)
        wrist_to_tag = ((-0.02, 0.0, 0.045), quat_axis((0, 1, 0), 180.0))  # back of the hand
        # 1. Back of the hand to the camera: the tag gives the real camera pose.
        wrist_tag_view = ((0.30, -0.05, 0.12), quat_axis((1, 0, 0), 100.0))
        tag_in_camera = pc.relative(true_camera, pc.compose(wrist_tag_view, wrist_to_tag))
        camera = pc.camera_pose_from_tag(wrist_tag_view, wrist_to_tag, tag_in_camera)
        self.assertLess(pc.distance(camera, true_camera)[0], 1e-9)
        # 2. Slot and palm-up object, both as camera-frame detections.
        palm_up = self.inspection_wrist(160.0)
        slot = pc.to_base(camera, pc.relative(true_camera, SLOT))
        obj = pc.to_base(camera, pc.relative(true_camera, pc.compose(palm_up, HAND_OBJECT)))
        mm, deg = self.placed_error(obj, slot, palm_up)
        self.assertLess(mm, 0.01)
        self.assertLess(deg, 0.01)

    def test_limits_reject_large_corrections(self):
        wrist_now = ((0.0, 0.6, 0.4), WRIST_DOWN)
        obj_now = pc.compose(wrist_now, HAND_OBJECT)
        with self.assertRaisesRegex(ValueError, 'too large'):
            pc.placement_correction(obj_now, SLOT, wrist_now)

    def test_average_poses_handles_quaternion_sign(self):
        q = quat_axis((0, 0, 1), 30.0)
        flipped = tuple(-v for v in quat_axis((0, 0, 1), 32.0))
        mean = pc.average_poses([((0.1, 0.0, 0.0), q), ((0.3, 0.0, 0.0), flipped)])
        self.assertAlmostEqual(mean[0][0], 0.2)
        self.assertLess(pc.distance(mean, ((0.2, 0, 0), quat_axis((0, 0, 1), 31.0)))[1], 0.01)


class SelectHeldObjectTests(unittest.TestCase):
    def setUp(self):
        self.wrist_now = ((0.32, -0.03, 0.15), quat_axis((1, 0, 0), 120.0))
        self.held = pc.compose(self.wrist_now, HAND_OBJECT)
        # Prediction from the grasp is a few mm / degrees off (slip, noise).
        self.predicted = pc.compose(self.held, ((0.006, -0.004, 0.003), quat_axis((0, 1, 0), 6.0)))
        self.table = [
            {'id': 7, 'xyz': (0.45, -0.30, -0.08), 'quat': WRIST_DOWN},
            {'id': 8, 'xyz': (0.48, -0.22, -0.08), 'quat': WRIST_DOWN},
        ]

    def test_picks_the_held_copy_not_the_ones_on_the_table(self):
        held = {'id': 23, 'xyz': self.held[0], 'quat': self.held[1]}
        det, pose, reason = pc.select_held_object(self.table + [held], self.predicted)
        self.assertEqual(det['id'], 23, reason)
        self.assertLess(pc.distance(pose, self.held)[0], 1e-9)

    def test_symmetry_is_resolved_by_the_prediction(self):
        flip = quat_axis((0, 0, 1), 180.0)
        flipped = pc.compose(self.held, ((0, 0, 0), flip))
        det = {'id': 31, 'xyz': flipped[0], 'quat': flipped[1]}
        none, _, reason = pc.select_held_object([det], self.predicted)
        self.assertIsNone(none, 'a 180 deg flip is outside 30 deg without symmetry info')
        self.assertIn('from the prediction', reason)
        chosen, pose, _ = pc.select_held_object([det], self.predicted, symmetries=[flip])
        self.assertEqual(chosen['id'], 31)
        self.assertLess(pc.distance(pose, self.held)[1], 1e-6)

    def test_ambiguous_or_missing_means_do_not_place(self):
        a = {'id': 1, 'xyz': self.held[0], 'quat': self.held[1]}
        shifted = (self.held[0][0] + 0.004, self.held[0][1], self.held[0][2])
        b = {'id': 2, 'xyz': shifted, 'quat': self.held[1]}
        det, _, reason = pc.select_held_object([a, b], self.predicted)
        self.assertIsNone(det)
        self.assertIn('ambiguous', reason)
        det, _, reason = pc.select_held_object(self.table, self.predicted)
        self.assertIsNone(det)
        det, _, reason = pc.select_held_object([], self.predicted)
        self.assertIsNone(det)
        self.assertIn('no detection', reason)


class SourceContractTests(unittest.TestCase):
    def test_precise_defaults(self):
        launcher = (SCRIPTS / 'run_g1_precise.sh').read_text(encoding='utf-8')
        for line in ('G1_WRIST_POS_TOL_M="${G1_WRIST_POS_TOL_M:-0.002}"',
                     'G1_WRIST_ROT_TOL_DEG="${G1_WRIST_ROT_TOL_DEG:-1.0}"',
                     'G1_WRIST_CORRECTION_MODE="${G1_WRIST_CORRECTION_MODE:-execute}"',
                     'G1_SUCCESS_HOLD_MODE="${G1_SUCCESS_HOLD_MODE:-target}"',
                     'G1_MOVEIT_GOAL_MARGIN_S="${G1_MOVEIT_GOAL_MARGIN_S:-30}"',
                     "read -r -p 'Type G1_WRIST_CORRECTION_SUPERVISED",
                     'exec bash "$(dirname "$0")/run_g1.sh"'):
            self.assertIn(line, launcher)
        # The acknowledgement is never preset by the launcher itself.
        self.assertNotIn('G1_WRIST_CORRECTION_OPERATOR_ACK:-G1_WRIST', launcher)

        planner = (SCRIPTS / 'karis_object_review_execute.py').read_text(encoding='utf-8')
        self.assertIn("'--goal-joint-tolerance', type=float, default=0.001", planner)

        pickplace = (SCRIPTS / 'Karis_pickplace_wrist.py').read_text(encoding='utf-8')
        ast.parse(pickplace)
        self.assertIn("os.environ.get('KARIS_GOAL_JOINT_TOLERANCE', '0.001')", pickplace)
        self.assertEqual(pickplace.count('tolerance_above = GOAL_JOINT_TOLERANCE_RAD'), 2)
        # Named kit poses keep the original 0.01 rad.
        self.assertEqual(pickplace.count('j.tolerance_above = 0.01'), 1)


if __name__ == '__main__':
    unittest.main()
