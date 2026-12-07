#!/usr/bin/env python3
"""Source-contract tests for G1_CORRECTION_FALLBACK_BAND_V1 (no ROS needed).

Run from ros2_ws/tests:  python3 -m unittest test_correction_fallback
"""
import ast
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
ACTION = ROOT / 'src/g1_xr_bridge/ros2_headless_moveit_action.py'
LAUNCHER = ROOT / 'scripts/run_g1_precise.sh'


def body(text, name):
    start = text.index(f'    def {name}(')
    end = text.find('\n    def ', start + 10)
    return text[start:end if end > 0 else len(text)]


class FallbackBandTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.text = ACTION.read_text(encoding='utf-8')
        ast.parse(cls.text)
        cls.correct = body(cls.text, '_correct_wrist')

    def test_only_non_safety_endings_become_unconverged(self):
        unconverged = [line for line in self.correct.splitlines() if "'unconverged:" in line
                       or "f'unconverged:" in line]
        self.assertEqual(len(unconverged), 3, unconverged)
        for reason in ('8-second time budget', 'stalled after pass', '5-pass safety limit'):
            self.assertTrue(any(reason in line for line in unconverged), reason)
        # Safety stops still raise immediately.
        for safety in ('single-step cap', 'Hardware tracking watchdog triggered during correction',
                       'Hardware tracking watchdog triggered while correcting',
                       'Adaptive wrist response unsafe', 'increased pose error'):
            line = next(l for l in self.correct.splitlines() if safety in l)
            self.assertIn('raise CorrectionError', line + self.correct.split(safety)[0][-60:])

    def test_fallback_is_off_by_default_and_checked_after_hold(self):
        self.assertIn("os.environ.get('G1_CORRECTION_FALLBACK_POS_TOL_M', '0')", self.text)
        self.assertIn("if partial and self.correction_fallback_pos <= 0.0:", self.text)
        self.assertIn("raise CorrectionError(outcome.split(':', 1)[1])", self.text)
        partial = self.text[self.text.index('if partial:\n'):]
        partial = partial[:partial.index('return result')]
        self.assertIn("state_after.get('source') != 'hold'", partial)
        self.assertIn('corrected_errors[w][0] <= self.correction_fallback_pos', partial)
        self.assertIn('corrected_errors[w][1] <= self.correction_fallback_rot', partial)
        self.assertIn('np.max(np.abs(dq)) > 0.12', partial)
        self.assertIn('WRIST_CORRECTION_PARTIAL', partial)
        self.assertIn('0.0 <= self.correction_fallback_pos <= 0.01', self.text)

    def test_launcher_uses_the_original_band(self):
        launcher = LAUNCHER.read_text(encoding='utf-8')
        self.assertIn('G1_CORRECTION_FALLBACK_POS_TOL_M="${G1_CORRECTION_FALLBACK_POS_TOL_M:-0.005}"', launcher)
        self.assertIn('G1_CORRECTION_FALLBACK_ROT_TOL_DEG="${G1_CORRECTION_FALLBACK_ROT_TOL_DEG:-2.0}"', launcher)


if __name__ == '__main__':
    unittest.main()
