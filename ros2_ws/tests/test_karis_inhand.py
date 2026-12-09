import math
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
import karis_inhand as ki  # noqa: E402

RIGHT_WRIST_Q = (-math.sqrt(0.5), 0.0, 0.0, math.sqrt(0.5))


def close(a, b, tol=1e-9):
    return all(abs(x - y) < tol for x, y in zip(a, b))


class InHandTest(unittest.TestCase):
    def test_relative_compose_round_trip(self):
        fp, fq = (0.2, -0.25, 0.15), ki.qnorm((0.1, -0.6, 0.2, 0.7))
        p, q = (0.43, -0.19, -0.03), ki.qnorm((0.3, 0.1, -0.4, 0.8))
        rp, rq = ki.relative(fp, fq, p, q)
        bp, bq = ki.compose(fp, fq, rp, rq)
        self.assertTrue(close(bp, p))
        self.assertLess(ki.angle_deg(bq, q), 1e-6)

    def test_palm_down_and_show_turn(self):
        palm = ki.rotate(RIGHT_WRIST_Q, (0.0, 1.0, 0.0))     # palm = wrist +Y
        self.assertTrue(close(palm, (0.0, 0.0, -1.0), 1e-9))  # faces down
        shown = ki.show_orientation(RIGHT_WRIST_Q, 90.0)
        palm = ki.rotate(shown, (0.0, 1.0, 0.0))
        self.assertTrue(close(palm, (0.0, 1.0, 0.0), 1e-9))   # robot's left
        fingers = ki.rotate(shown, (1.0, 0.0, 0.0))
        self.assertTrue(close(fingers, (1.0, 0.0, 0.0), 1e-9))  # forearm axis kept

    def test_symmetric_twin(self):
        q = ki.axis_angle((0.0, 0.0, 1.0), 10.0)
        twin = ki.flip_z180(q)
        self.assertAlmostEqual(ki.angle_deg(q, twin), 180.0, places=6)
        ref = ki.axis_angle((0.0, 0.0, 1.0), 185.0)
        self.assertLess(ki.angle_deg(ki.nearest_symmetric(q, ref), ref), 6.0)

    def test_heading_and_summary(self):
        yaw, tilt = ki.x_axis_heading(ki.axis_angle((0.0, 0.0, 1.0), 30.0))
        self.assertAlmostEqual(yaw, 30.0, places=6)
        self.assertAlmostEqual(tilt, 0.0, places=6)
        a = ki.axis_angle((0.0, 0.0, 1.0), 2.0)
        b = ki.axis_angle((0.0, 0.0, 1.0), -2.0)
        s = ki.summarize([((0.0, 0.0, 0.0), a), ((0.002, 0.0, 0.0), b),
                          ((0.001, 0.0, 0.0), a)])
        self.assertAlmostEqual(s['p'][0], 0.001)
        self.assertLess(s['spread_mm'], 1.01)
        self.assertLess(s['spread_deg'], 3.0)


if __name__ == '__main__':
    unittest.main()
