#!/usr/bin/env python3
"""Offline tests for KARIS_IK_MARGIN_V1 (no ROS, DDS or motors).

Run from ros2_ws/tests:  python3 -m unittest test_ik_margin
"""
import ast
import random
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SCRIPTS = ROOT / 'scripts'
URDF = ROOT / 'src/g1_description/urdf/g1_29dof_with_inspire_hand_ftp.urdf'
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

import karis_ik_margin as ikm  # noqa: E402

PARTS = ('shoulder_pitch', 'shoulder_roll', 'shoulder_yaw', 'elbow',
         'wrist_roll', 'wrist_pitch', 'wrist_yaw')
JOINTS = tuple(f'right_{p}_joint' for p in PARTS)
ROLL = 'right_wrist_roll_joint'

# IK solution for right_far from run r3c (2026-12-03): wrist roll 0.007 rad
# from its limit, so correction aborted at the URDF bound.
RIGHT_FAR_IK = dict(zip(JOINTS, (-0.901549, 0.074307, -0.579139, 1.191081, -1.965302, 0.032652, -0.372632)))


class IkMarginTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.limits = ikm.load_limits(str(URDF), JOINTS)

    def test_limits_come_from_the_urdf(self):
        self.assertAlmostEqual(self.limits[ROLL][0], -1.972, places=3)
        self.assertEqual(set(self.limits), set(JOINTS))
        with self.assertRaises(ValueError):
            ikm.load_limits(str(URDF), JOINTS + ('no_such_joint',))

    def test_right_far_solution_is_flagged(self):
        margin, joint = ikm.min_margin(RIGHT_FAR_IK, self.limits)
        self.assertEqual(joint, ROLL)
        self.assertLess(margin, ikm.MIN_MARGIN_RAD)

    def test_seeds_stay_inside_the_limits(self):
        seeds = ikm.seeds(RIGHT_FAR_IK, self.limits, 30, random.Random(1))
        self.assertEqual(len(seeds), 30)
        for seed in seeds:
            margin, _ = ikm.min_margin(seed, self.limits)
            self.assertGreaterEqual(margin, ikm.MIN_MARGIN_RAD - 1e-12)
        self.assertEqual(seeds, ikm.seeds(RIGHT_FAR_IK, self.limits, 30, random.Random(1)))

    def test_search_looks_for_a_shorter_way_than_a_long_first_solution(self):
        limits = {'a': (-3.0, 3.0), 'b': (-3.0, 3.0)}
        current = {'a': 0.0, 'b': 0.0}
        answers = iter([(1, {'a': 2.0, 'b': 0.0}), (1, {'a': 0.9, 'b': 0.1})])
        code, values, info = ikm.search(lambda seed: next(answers, (-31, None)), current, limits)
        self.assertEqual((code, values['a'], info['candidates']), (1, 0.9, 2))
        # A short first solution is kept without extra calls.
        calls = []
        ikm.search(lambda seed: calls.append(1) or (1, {'a': 1.0, 'b': 0.0}), current, limits)
        self.assertEqual(len(calls), 1)

    def test_choose_prefers_small_travel_among_comfortable_solutions(self):
        current = dict(RIGHT_FAR_IK, **{ROLL: -1.5})
        hugging = dict(RIGHT_FAR_IK)
        near = dict(RIGHT_FAR_IK, **{ROLL: -1.6})         # margin 0.37, travel 0.1
        far = dict(RIGHT_FAR_IK, **{ROLL: -0.2})          # bigger margin, travel 1.3
        values, info = ikm.choose([hugging, far, near], current, self.limits)
        self.assertIs(values, near)
        self.assertTrue(info['ok'])
        # No comfortable one: the largest margin wins, flagged if below 0.05.
        tight = dict(RIGHT_FAR_IK, **{ROLL: -1.93})       # margin 0.042
        values, info = ikm.choose([hugging, tight], current, self.limits)
        self.assertIs(values, tight)
        self.assertFalse(info['ok'])

    def test_search_keeps_the_first_solution_when_it_has_room(self):
        calls = []
        good = dict(RIGHT_FAR_IK, **{ROLL: -1.0})

        def solve(seed):
            calls.append(seed)
            return 1, good
        code, values, info = ikm.search(solve, good, self.limits)
        self.assertEqual((code, len(calls), info['seeds_tried']), (1, 1, 1))
        self.assertIs(values, good)

    def test_search_finds_room_for_right_far(self):
        # Fake KDL: from seeds with the roll joint high it converges onto the
        # limit; from lower seeds it finds the other elbow-swivel solution.
        def solve(seed):
            if seed[ROLL] < -1.75:
                return 1, dict(RIGHT_FAR_IK)
            return 1, dict(RIGHT_FAR_IK, **{ROLL: -1.55, 'right_elbow_joint': 1.10})
        code, values, info = ikm.search(solve, RIGHT_FAR_IK, self.limits,
                                        extra_seeds=12, rng=random.Random(0))
        self.assertEqual(code, 1)
        self.assertTrue(info['ok'], info)
        self.assertGreaterEqual(info['margin_rad'], ikm.PREFERRED_MARGIN_RAD)
        self.assertEqual(info['seeds_tried'], 13)

    def test_search_reports_failure_and_disabled_mode(self):
        code, values, info = ikm.search(lambda seed: (-31, None), RIGHT_FAR_IK, self.limits)
        self.assertEqual((code, values, info['candidates']), (-31, None, 0))
        calls = []

        def solve(seed):
            calls.append(seed)
            return 1, dict(RIGHT_FAR_IK)
        code, values, info = ikm.search(solve, RIGHT_FAR_IK, self.limits, extra_seeds=0)
        self.assertEqual((code, len(calls)), (1, 1))
        self.assertFalse(info['ok'])


class SourceContractTests(unittest.TestCase):
    def test_planners_use_the_margin_search(self):
        planner = (SCRIPTS / 'karis_object_review_execute.py').read_text(encoding='utf-8')
        ast.parse(planner)
        self.assertIn("parser.add_argument('--ik-margin-seeds', type=int, default=12", planner)
        self.assertIn('ik_margin_seeds=args.ik_margin_seeds', planner)
        self.assertIn('ik_margin.search(solve, current, self.ik_limits', planner)
        # The single call keeps collision checking.
        once = planner[planner.index('    def _compute_ik_once('):]
        self.assertIn('ik.avoid_collisions = True', once[:800])

        pickplace = (SCRIPTS / 'Karis_pickplace_wrist.py').read_text(encoding='utf-8')
        ast.parse(pickplace)
        self.assertIn("os.environ.get('KARIS_IK_MARGIN_SEEDS', '12')", pickplace)
        self.assertIn('ik_margin.search(solve, current, self.ik_limits', pickplace)
        once = pickplace[pickplace.index('    def _compute_ik_once('):]
        self.assertIn('ik.avoid_collisions = True', once[:800])


    def test_kitting_planner_uses_margin_and_lift_checkpoint(self):
        planner = (SCRIPTS / 'test4.py').read_text(encoding='utf-8')
        ast.parse(planner)
        # Module-level helpers need os before they run (startup crashed once).
        self.assertLess(planner.index('\nimport os\n'), planner.index('IK_MARGIN_SEEDS = _ik_margin_seeds()'))
        self.assertIn("os.environ.get('KARIS_IK_MARGIN_SEEDS', '12')", planner)
        self.assertIn('ik_margin.search(solve, current, self.ik_limits', planner)
        once = planner[planner.index('    def _compute_ik_once('):]
        self.assertIn('ik.avoid_collisions = True', once[:800])
        checkpoint = planner[planner.index('    def plan_checkpoint('):]
        checkpoint = checkpoint[:checkpoint.index('\n    def ', 10)]
        lift = checkpoint.index("'grasp->checkpoint (lift path)', grasp_joints")
        self.assertLess(lift, checkpoint.index('cands = self.lift_orientation_candidates()'))
        self.assertIn('cp_joints = dict(zip(end.joint_names, end.points[-1].positions))', checkpoint)
        descent = planner[planner.index('    def plan_cartesian_descent_from_joint_positions('):]
        descent = descent[:descent.index('    def check_refreshed_descent_preview(')]
        # Relative check first; fallback only with an absolute per-step limit.
        self.assertIn('for jump, guard in ((1.5, None), (0.0, 0.20)):', descent)
        self.assertIn('if worst > guard:', descent)
        self.assertIn('request.avoid_collisions = True', descent)
        # Benchmark r1: object and place goals 0.001 rad, named poses keep 0.01.
        self.assertIn("os.environ.get('KARIS_GOAL_JOINT_TOLERANCE', '0.001')", planner)
        self.assertEqual(planner.count('tolerance_above = GOAL_JOINT_TOLERANCE_RAD'), 2)
        named = planner[planner.index("c.name = f'karis_kit_{group}_{pose_name}'"):]
        self.assertIn('j.tolerance_above = 0.01', named[:1500])
        # Close tray: the rectangular part fits again after 180 deg (never 90),
        # tried only AFTER the normal yaw candidates.
        place = planner[planner.index('# KARIS_PLACE_SYMMETRY_V1'):]
        place = place[:place.index('chosen = None')]
        self.assertIn('base = list(deltas)', place)
        self.assertIn('deltas += [180.0 + d for d in base]', place)
        self.assertNotIn('yaw_period_deg', place)
        loop = planner[planner.index('# KARIS_PLACE_SYMMETRY_V1'):]
        loop = loop[:loop.index("print(f'PLACE: trying wrist yaw")]
        self.assertNotIn('{period', loop)  # 'period' no longer exists here
        # Close tray: joint-space lowering when the straight descent spins the
        # wrist; the live re-plan goes to the REVIEWED end joints, same method.
        self.assertIn('KARIS_PLACE_JOINT_LOWER_V1', planner)
        self.assertIn("lower_mode: str = 'cartesian'", planner)
        self.assertIn('mode=place.lower_mode,', planner)
        self.assertIn('reviewed=place.descent_trajectory)', planner)
        low = planner[planner.index('    def plan_place_lowering('):]
        low = low[:low.index('    def check_refreshed_descent_preview(')]
        self.assertIn('if cart_margin_ok and swing <= self.PLACE_CARTESIAN_SWING_RAD:', low)
        self.assertIn('self.check_joint_lowering_path(label, trajectory, target_xyz, locked_quat)', low)
        self.assertIn('raise last_exc', low)
        self.assertIn("if p.z > start_z + 0.002 or p.z < target_xyz[2] - 0.002:", low)
        self.assertIn('if worst_lat > self.PLACE_JOINT_LOWER_LATERAL_M:', low)
        self.assertIn('if worst_rot > self.PLACE_JOINT_LOWER_ROT_DEG:', low)
        self.assertIn('ik.avoid_collisions = True', once[:800])
        self.assertIn("parser.add_argument('--place-symmetry-search'", planner)
        sig = planner[planner.index('    def __init__(self, arm, height'):]
        call = planner[planner.index('client = ObjectPlanner('):]
        self.assertLess(sig.index('place_yaw_search_deg=10.0'), sig.index('place_symmetry_search=True'))
        self.assertLess(sig.index('place_symmetry_search=True'), sig.index('place_checkpoint_height='))
        self.assertLess(call.index('args.place_yaw_search,'), call.index('args.place_symmetry_search,'))
        self.assertLess(call.index('args.place_symmetry_search,'), call.index('args.place_checkpoint_height'))


    def test_kitting_goals_keep_joint_margin(self):
        planner = (SCRIPTS / 'test4.py').read_text(encoding='utf-8')
        helper = planner[planner.index('    def require_joint_margin('):]
        helper = helper[:helper.index('    def plan_checkpoint(')]
        self.assertIn('if margin < ik_margin.MIN_MARGIN_RAD:', helper)
        checkpoint = planner[planner.index('    def plan_checkpoint('):]
        checkpoint = checkpoint[:checkpoint.index('\n    def ', 10)]
        # Both checkpoint sources are checked (lift path end and separate IK).
        self.assertIn("self.require_joint_margin('grasp->checkpoint (lift path)', cp_joints)", checkpoint)
        self.assertIn("self.require_joint_margin('checkpoint IK', cp_joints)", checkpoint)
        low = planner[planner.index('    def plan_place_lowering('):]
        low = low[:low.index('    def check_joint_lowering_path(')]
        self.assertEqual(low.count('self.require_joint_margin(label'), 3)
        self.assertIn('if cartesian is None or not cart_margin_ok:', low)


if __name__ == '__main__':
    unittest.main()
