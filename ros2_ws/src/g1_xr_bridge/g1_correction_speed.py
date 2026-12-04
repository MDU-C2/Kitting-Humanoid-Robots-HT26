"""G1_CORRECTION_SPEED_FILTER_V1: joint-speed watchdog used during wrist correction.

Original behaviour (default, G1_CORRECTION_SPEED_FILTER=0): abort on the first
encoder sample where any arm joint moves faster than 0.12 rad/s.

Filtered (G1_CORRECTION_SPEED_FILTER=1): a wrist joint held by static friction
can stay ~0.02 rad from its target and then release in a few milliseconds
(stick-slip). That gives one or two samples above 0.12 rad/s while the joint
moves only a few mrad, about the size of one correction step. The filter
tolerates such short spikes and still aborts on:
  * 0.12 rad/s in `consecutive` samples in a row (~60 ms at the 20 ms loop), or
  * any single sample above `hard_limit` (0.30 rad/s).
Both thresholds and the original 0.15 rad tracking watchdog are unchanged
otherwise; the filter only decides how many samples it takes.
"""
import os

import numpy as np

SPEED_LIMIT = 0.12
HARD_LIMIT = 0.30
CONSECUTIVE = 3


def filter_enabled():
    text = os.environ.get('G1_CORRECTION_SPEED_FILTER', '0').strip()
    if text not in ('0', '1'):
        raise ValueError('G1_CORRECTION_SPEED_FILTER must be 0 or 1')
    return text == '1'


class SpeedGuard:
    """Call check(velocity) once per encoder sample. Returns None while the
    motion is acceptable, a spike description when a short spike is tolerated,
    and raises `error_type(message)` when the correction must abort."""

    def __init__(self, filtered, error_type, joint_names=None,
                 limit=SPEED_LIMIT, hard_limit=HARD_LIMIT, consecutive=CONSECUTIVE):
        self.filtered = bool(filtered)
        self.error_type = error_type
        self.joint_names = joint_names
        self.limit = float(limit)
        self.hard_limit = float(hard_limit)
        self.consecutive = int(consecutive)
        self.run = 0
        self.tolerated = 0

    def _name(self, index):
        if self.joint_names is None:
            return f'joint{index}'
        return self.joint_names[index]

    def check(self, velocity, message):
        speeds = np.abs(np.asarray(velocity, dtype=float))
        if not np.isfinite(speeds).all():
            raise self.error_type(f'{message} (non-finite joint speed)')
        index = int(np.argmax(speeds))
        peak = float(speeds[index])
        if peak <= self.limit:
            self.run = 0
            return None
        if not self.filtered:
            raise self.error_type(message)
        if peak > self.hard_limit:
            raise self.error_type(f'{message} ({self._name(index)} {peak:.3f}rad/s '
                                  f'> {self.hard_limit:.2f} hard limit)')
        self.run += 1
        if self.run >= self.consecutive:
            raise self.error_type(f'{message} ({self._name(index)} above {self.limit:.2f}rad/s '
                                  f'for {self.run} samples)')
        self.tolerated += 1
        return f'{self._name(index)} {peak:.3f}rad/s sample {self.run}/{self.consecutive}'
