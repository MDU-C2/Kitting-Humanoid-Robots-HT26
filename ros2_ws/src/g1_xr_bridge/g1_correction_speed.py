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

G1_CORRECTION_SPEED_CATCHUP_V1 (G1_CORRECTION_SPEED_CATCHUP=1, needs the
filter): a joint stuck by friction can lag its command by ~0.02-0.03 rad when
the trajectory ends. The first correction step breaks it loose and it closes
that gap at ~0.2 rad/s for ~100 ms, longer than 3 samples. A fast sample is
tolerated for up to `catchup_samples` in a row when EVERY joint above the
limit moves towards its command and still lags it by no more than
`catchup_lag` rad, so the motion is bounded by a gap that already exists.
A catching-up joint may reach `catchup_hard_limit` (0.45 rad/s): with a
12 mrad lead limit a stuck wrist roll released at 0.324 rad/s (p8,
2026-12-07). Still an abort: any sample above 0.30 rad/s that is not
catching up, any sample above 0.45 rad/s, moving away from the command or
past it, a lag above `catchup_lag`, or more than `catchup_samples` fast
samples in a row.
"""
import os

import numpy as np

SPEED_LIMIT = 0.12
HARD_LIMIT = 0.30
CONSECUTIVE = 3
CATCHUP_LAG = 0.04
CATCHUP_SAMPLES = 10
CATCHUP_DEADBAND = 0.001
CATCHUP_HARD_LIMIT = 0.45


def filter_enabled():
    text = os.environ.get('G1_CORRECTION_SPEED_FILTER', '0').strip()
    if text not in ('0', '1'):
        raise ValueError('G1_CORRECTION_SPEED_FILTER must be 0 or 1')
    return text == '1'


def catchup_enabled():
    text = os.environ.get('G1_CORRECTION_SPEED_CATCHUP', '0').strip()
    if text not in ('0', '1'):
        raise ValueError('G1_CORRECTION_SPEED_CATCHUP must be 0 or 1')
    if text == '1' and not filter_enabled():
        raise ValueError('G1_CORRECTION_SPEED_CATCHUP=1 needs G1_CORRECTION_SPEED_FILTER=1')
    return text == '1'


class SpeedGuard:
    """Call check(velocity) once per encoder sample. Returns None while the
    motion is acceptable, a spike description when a short spike is tolerated,
    and raises `error_type(message)` when the correction must abort."""

    def __init__(self, filtered, error_type, joint_names=None,
                 limit=SPEED_LIMIT, hard_limit=HARD_LIMIT, consecutive=CONSECUTIVE,
                 catchup=False, catchup_lag=CATCHUP_LAG, catchup_samples=CATCHUP_SAMPLES,
                 catchup_hard_limit=CATCHUP_HARD_LIMIT):
        if catchup and not filtered:
            raise ValueError('catch-up needs the filtered speed guard')
        if not 0.0 < float(catchup_lag) <= 0.06 or not 3 <= int(catchup_samples) <= 20:
            raise ValueError('catch-up limits outside 0..0.06 rad / 3..20 samples')
        if not float(hard_limit) <= float(catchup_hard_limit) <= 0.5:
            raise ValueError('catch-up hard limit must be between the hard limit and 0.5 rad/s')
        self.catchup_hard_limit = float(catchup_hard_limit)
        self.filtered = bool(filtered)
        self.catchup = bool(catchup)
        self.catchup_lag = float(catchup_lag)
        self.catchup_samples = int(catchup_samples)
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

    def _catching_up(self, velocity, speeds, measured, command):
        """True when every joint above the limit moves towards its command
        and lags it by at most catchup_lag."""
        if measured is None or command is None:
            return False
        lag = np.asarray(command, dtype=float) - np.asarray(measured, dtype=float)
        if lag.shape != speeds.shape or not np.isfinite(lag).all():
            return False
        fast = speeds > self.limit
        toward = np.sign(velocity[fast]) == np.sign(lag[fast])
        behind = np.abs(lag[fast]) > CATCHUP_DEADBAND
        small = np.abs(lag[fast]) <= self.catchup_lag
        return bool(np.all(toward & behind & small))

    def check(self, velocity, message, measured=None, command=None):
        velocity = np.asarray(velocity, dtype=float)
        speeds = np.abs(velocity)
        if not np.isfinite(speeds).all():
            raise self.error_type(f'{message} (non-finite joint speed)')
        index = int(np.argmax(speeds))
        peak = float(speeds[index])
        if peak <= self.limit:
            self.run = 0
            return None
        if not self.filtered:
            raise self.error_type(message)
        catching_up = self.catchup and self._catching_up(velocity, speeds, measured, command)
        hard = self.catchup_hard_limit if catching_up else self.hard_limit
        if peak > hard:
            raise self.error_type(f'{message} ({self._name(index)} {peak:.3f}rad/s '
                                  f'> {hard:.2f} hard limit)')
        self.run += 1
        if catching_up:
            if self.run > self.catchup_samples:
                raise self.error_type(f'{message} ({self._name(index)} catching up for '
                                      f'{self.run} samples > {self.catchup_samples})')
            self.tolerated += 1
            lag = float(np.asarray(command, dtype=float)[index] - np.asarray(measured, dtype=float)[index])
            return (f'{self._name(index)} {peak:.3f}rad/s catching up lag={lag:+.4f}rad '
                    f'sample {self.run}/{self.catchup_samples}')
        if self.run >= self.consecutive:
            raise self.error_type(f'{message} ({self._name(index)} above {self.limit:.2f}rad/s '
                                  f'for {self.run} samples)')
        self.tolerated += 1
        return f'{self._name(index)} {peak:.3f}rad/s sample {self.run}/{self.consecutive}'
