#!/usr/bin/env python3
"""Offline tests for KARIS_REACH_V1 (karis_reach.py). No ROS, no robot.

Run from ros2_ws/tests:  python3 -m unittest test_karis_reach
"""
import sys
import unittest
from pathlib import Path

SCRIPTS = Path(__file__).resolve().parents[1] / 'scripts'
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

import karis_reach as kr  # noqa: E402


def window_map(arm, lo, hi, xs=(0.30, 0.50), ys=(-0.20, 0.20)):
    """Every cell in the box reaches hand headings lo..hi (deg)."""
    rows = []
    x = xs[0]
    while x <= xs[1] + 1e-9:
        y = ys[0]
        while y <= ys[1] + 1e-9:
            for h in range(lo, hi + 1, 5):
                rows.append((round(x, 2), round(y, 2), h, 0.2))
            y += 0.02
        x += 0.02
    return kr.ReachMap(rows, arm)


class ReachMapTests(unittest.TestCase):
    def setUp(self):
        self.right = window_map('right', 15, 60)
        self.left = window_map('left', -45, 0)

    def test_lookup_snaps_and_is_conservative(self):
        self.assertEqual(self.right.margin(0.40, 0.06, 30), 0.2)
        self.assertEqual(self.right.margin(0.401, 0.059, 31.0), 0.2)   # within the grid tolerance
        self.assertIsNone(self.right.margin(0.40, 0.06, 70))           # heading outside window
        self.assertEqual(self.right.margin(0.40, 0.06, 33.0), 0.2)     # 30 and 35 both reachable
        self.assertIsNone(self.right.margin(0.40, 0.06, 62.0))         # 65 is not -> conservative
        self.assertIsNone(self.right.margin(0.60, 0.06, 30))           # off the map
        self.assertIsNone(self.right.margin(0.505, 0.06, 30))          # neighbour cell 0.52 missing

    def test_heading_wraps_at_180(self):
        m = kr.ReachMap([(0.40, 0.0, -180, 0.3)], 'right')
        self.assertEqual(m.margin(0.40, 0.0, 180), 0.3)
        self.assertEqual(m.margin(0.40, 0.0, 179.7), 0.3)   # within 0.5 deg of the grid
        self.assertIsNone(m.margin(0.40, 0.0, 179.0))        # needs 175 too

    def test_width_grasp_and_slot_headings(self):
        for got, want in zip(sorted(kr.grasp_headings(85.1)), [-4.9, 175.1]):
            self.assertAlmostEqual(got, want)
        for got, want in zip(sorted(kr.place_headings(-1.0)), [-1.0, 179.0]):
            self.assertAlmostEqual(got, want)
        # The 52 mm length grip (hand along the long axis) is never proposed.
        for yaw in (0.0, 30.0, 90.0, -135.0):
            for h in kr.grasp_headings(yaw):
                self.assertAlmostEqual(kr.ang_diff(h, yaw), 90.0)

    def test_best_exact_prefers_zero_error(self):
        hit = kr.best_exact(self.right, 0.40, 0.0, [30.0, -150.0])
        self.assertEqual(hit[:2], (30.0, 0.0))
        self.assertIsNone(kr.best_exact(self.right, 0.40, 0.0, [0.0, 180.0]))
        hit = kr.best_exact(self.right, 0.40, 0.0, [10.0], max_error_deg=5.0)
        self.assertEqual(hit[:2], (15.0, 5.0))

    def test_advise_picks_the_arm_that_can_do_both(self):
        # Part long axis 120 deg -> hand 30 (right window) or -150; slot ref 40 -> right only.
        res = kr.advise({'right': self.right, 'left': self.left}, (0.40, -0.10), 120.0,
                        (0.42, 0.06), 40.0)
        self.assertTrue(res['right']['ok'])
        self.assertFalse(res['left']['ok'])
        # Slot ref 0 deg: only the left arm can place exactly (hand 0); right arm cannot.
        res = kr.advise({'right': self.right, 'left': self.left}, (0.40, -0.10), 120.0,
                        (0.42, 0.06), 0.0)
        self.assertFalse(res['right']['ok'])
        self.assertIsNotNone(res['left']['place'])

    def test_tray_moves_finds_smallest_turn(self):
        # Slot ref 0 is outside the right window (15..60): turning the tray 15 deg
        # counter-clockwise (ref -> 15) is the smallest fix; no shift needed.
        moves = kr.tray_moves(self.right, (0.42, 0.06), 0.0, (0.45, 0.10))
        dx, dy, turn, heading = moves[0]
        self.assertEqual(turn, 15.0)
        self.assertAlmostEqual(heading, 15.0)
        self.assertIn('counter-clockwise', kr.describe_move(dx, dy, turn))

    def test_steady_prefers_the_reference_only_when_close(self):
        self.assertEqual(kr.steady(None, (0.41, -0.08, 0.0), 0.01)[:2], ((0.41, -0.08), False))
        self.assertEqual(kr.steady((0.416, -0.08), (0.41, -0.08, 0.0), 0.01)[:2],
                         ((0.416, -0.08), True))
        self.assertEqual(kr.steady((0.44, -0.08), (0.41, -0.08), 0.01)[:2],
                         ((0.41, -0.08), False))

    def test_csv_round_trip(self):
        import tempfile
        import os
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, 'ratblock_right.csv')
            with open(p, 'w') as f:
                f.write('# comment line\narm,x,y,theta,margin\nright,0.4,0.0,30,0.25\nleft,0.4,0.0,30,0.1\n')
            m = kr.ReachMap.load('right', p)
            self.assertEqual(m.margin(0.4, 0.0, 30), 0.25)
            with self.assertRaises(ValueError):
                kr.ReachMap.load('both', p)
            raw = os.path.join(d, 'raw.csv')
            with open(raw, 'w') as f:
                f.write('arm,x,y,theta,ok_grasp,ok_above,margin\n'
                        'right,0.4,0.0,30,1,1,0.2\nright,0.4,0.0,35,1,0,0.2\n'
                        'right,0.4,0.0,40,0,0,-1\n')
            out = os.path.join(d, 'ratblock_right.csv')
            self.assertEqual(kr.compact(raw, out), 1)
            m = kr.ReachMap.load('right', out)
            self.assertEqual(m.headings(0.4, 0.0), [30])


class PlannerContractTests(unittest.TestCase):
    def test_test4_uses_the_reach_maps(self):
        import ast
        src = (SCRIPTS / 'test4.py').read_text(encoding='utf-8')
        ast.parse(src)
        self.assertIn('import karis_reach', src)
        self.assertIn("parser.add_argument('--reach-check'", src)
        self.assertIn("parser.add_argument('--place-max-yaw-error', type=float, default=3.0", src)
        # The map only orders candidates; MoveIt IK (with joint margin) decides.
        probe = src[src.index('    def reach_ik_ok('):]
        probe = probe[:probe.index('\n    def ', 10)]
        self.assertIn("self.compute_ik(client, xyz, quat, measured)", probe)
        self.assertIn("self.require_joint_margin('reach check', values)", probe)
        # Pick: exact width grip, map-preferred side first, verified with MoveIt;
        # refused before planning when no empty slot can be placed exactly.
        grasp = src[src.index('    def grasp_yaw_offset_deg('):]
        grasp = grasp[:grasp.index('\n    def ', 10)]
        self.assertLess(grasp.index('karis_reach.grasp_headings(rpy[2])'),
                        grasp.index('fold_yaw_deg(rpy[2]'))
        self.assertIn('self.order_by_map((p.x, p.y), wanted)', grasp)
        self.assertIn('self.reach_ik_ok(', grasp)
        self.assertNotIn('best_exact', grasp)
        check = src[src.index('    def check_pick_placeable('):]
        check = check[:check.index('\n    def ', 10)]
        self.assertIn('self.reach_ik_ok(self.predicted_wrist(part, h), h,', check)
        self.assertNotIn('best_exact', check)
        prep = src[src.index('    def prepare_pick('):]
        self.assertLess(prep.index('self.check_pick_placeable(object_id)'),
                        prep.index('self.make_plan(object_id)'))
        # Place: both exact slot headings (map order) +/- the allowed error,
        # refusal with advice only after MoveIt finds nothing.
        place = src[src.index('    def plan_place('):]
        place = place[:place.index('\n    def ', 10)]
        # Steady placement: slots are read before the approach is planned, and the
        # moved-tray check still compares with the live slot.
        self.assertLess(prep.index('self.remember_slots()'),
                        prep.index('self.make_plan(object_id)'))
        self.assertIn('hole_id, hole_xyz, object_target, target_wrist', place)
        self.assertIn('slot_heading = align_ref_yaw + self.place_yaw_offset_deg', place)
        self.assertIn('karis_reach.place_headings(slot_heading - grip_err)', place)
        # The pick-time check must look at the same (offset) slot heading.
        self.assertIn('return ref + self.place_yaw_offset_deg, tray_xy', src)
        self.assertIn('client.place_yaw_offset_deg = float(args.place_yaw_offset)', src)
        self.assertIn('for h in ordered for d in small]', place)
        self.assertIn('if chosen is None and reach_place:', place)
        # The placement offset turns with the hand, in the place and the pick check.
        self.assertIn('off = place_offset_xy(yaw_try)', place)
        self.assertIn('off = place_offset_xy(h)', check)
        self.assertNotIn('PLACE_OFFSET_XY', place + check)
        turned = kr.rotate_xy((0.013, -0.001), 10.0)
        self.assertAlmostEqual(turned[0], 0.01298, places=4)
        self.assertAlmostEqual(turned[1], 0.00127, places=4)   # further left
        self.assertEqual(kr.rotate_xy((0.013, -0.001), 0.0), (0.013, -0.001))
        self.assertIn('self.reach_refusal(', place)
        self.assertNotIn('best_exact', place)
        self.assertIn('if self.place_symmetry_search and not reach_place:', place)
        self.assertIn("pickup_part_yaw_raw_deg=picked_part_yaw_raw", src)
        self.assertIn("elif command == 'advise':", src)


if __name__ == '__main__':
    unittest.main()
