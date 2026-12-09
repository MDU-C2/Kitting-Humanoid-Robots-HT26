#!/usr/bin/env python3
"""KARIS_REACH_V1: reachability maps for the ratblock width grasp.

The maps (karis_reach_maps/ratblock_<arm>.csv) were computed OFFLINE with
cuRobo v2 IK (Eskilstuna GPU, 64 seeds, self-collision checked) for the exact
pre-grasp geometry of test4.py: palm-down hand, wrist offset rotated with the
hand heading, IK at grasp height AND 10 cm above, >= 0.05 rad from every URDF
joint limit, waist 0, other arm at 2_arm_ready. A row = one reachable
(x, y, hand heading) on a 2 cm / 5 deg grid in the pelvis frame.

Conventions (from the robot logs of 2026-12-07):
  * hand heading = pelvis yaw of the palm-down hand (test4 'wrist yaw');
  * the ratblock is gripped across its 30 mm width, so the hand heading is
    the part's long-axis yaw +/- 90 deg (52 mm length grip is not possible);
  * between grid points a pose counts as reachable only if all surrounding
    grid points are (positions within 1.5 cm, the two bracketing headings);
  * the part is 180-deg symmetric, so a slot accepts hand headings
    ref and ref + 180 where ref is the slot/tray alignment yaw test4 uses.

Nothing here talks to ROS or moves anything; test4.py uses it to choose the
hand heading and to refuse/advise before motion. No external dependencies.
"""
import csv
import math
import os

GRID_XY = 0.02
GRID_DEG = 5
MAP_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'karis_reach_maps')


def norm_deg(a):
    """Wrap to [-180, 180)."""
    return (float(a) + 180.0) % 360.0 - 180.0


def ang_diff(a, b):
    return abs(norm_deg(a - b))


class ReachMap:
    def __init__(self, rows, arm):
        self.arm = arm
        self.cells = {}                      # (ix, iy) -> {theta_index: margin}
        for x, y, theta, margin in rows:
            key = (round(x / GRID_XY), round(y / GRID_XY))
            t = round(norm_deg(round(norm_deg(theta) / GRID_DEG) * GRID_DEG) / GRID_DEG)
            self.cells.setdefault(key, {})[t] = margin
        self._ix = sorted({k[0] for k in self.cells})
        self._iy = sorted({k[1] for k in self.cells})

    @classmethod
    def load(cls, arm, path=None):
        path = path or os.path.join(MAP_DIR, f'ratblock_{arm}.csv')
        rows = []
        with open(path, newline='') as f:
            for r in csv.DictReader(line for line in f if not line.startswith('#')):
                if r['arm'] != arm:
                    continue
                if 'ok_grasp' in r and not (r['ok_grasp'] == '1' and r['ok_above'] == '1'):
                    continue
                rows.append((float(r['x']), float(r['y']), float(r['theta']), float(r['margin'])))
        if not rows:
            raise ValueError(f'{path}: no rows for arm {arm}')
        return cls(rows, arm)

    def margin(self, x, y, heading):
        """Joint-limit margin of a reachable pose, or None. Conservative between
        grid points: every grid cell within 1.5 cm AND both grid headings around
        `heading` (unless it is within 0.5 deg of one) must be reachable."""
        h = norm_deg(heading)
        lo = math.floor(h / GRID_DEG)
        if abs(h - lo * GRID_DEG) <= 0.5:
            ts = [lo]
        elif abs(h - (lo + 1) * GRID_DEG) <= 0.5:
            ts = [lo + 1]
        else:
            ts = [lo, lo + 1]
        ts = [round(norm_deg(t * GRID_DEG) / GRID_DEG) for t in ts]   # +180 -> -180
        gx, gy = x / GRID_XY, y / GRID_XY
        neighbours = {(math.floor(gx + dx), math.floor(gy + dy))
                      for dx in (0.0, 0.999) for dy in (0.0, 0.999)}
        near = [(ix, iy) for ix, iy in neighbours
                if math.hypot(ix * GRID_XY - x, iy * GRID_XY - y) <= 0.015 + 1e-9]
        if not near:
            near = [(round(gx), round(gy))]
        values = []
        for key in near:
            cell = self.cells.get(key, {})
            for t in ts:
                m = cell.get(t)
                if m is None:
                    return None
                values.append(m)
        return min(values)

    def headings(self, x, y):
        return [h for h in range(-180, 180, GRID_DEG) if self.margin(x, y, h) is not None]


def grasp_headings(part_yaw_deg):
    """Hand headings that grip the ratblock across its width."""
    return [norm_deg(part_yaw_deg + 90.0), norm_deg(part_yaw_deg - 90.0)]


def place_headings(ref_yaw_deg):
    """Hand headings that put the (180-deg symmetric) part along the slot."""
    return [norm_deg(ref_yaw_deg), norm_deg(ref_yaw_deg + 180.0)]


def best_exact(reach, x, y, headings, max_error_deg=0.0):
    """Best reachable heading within max_error of any wanted heading.
    Returns (heading, error_deg, margin) with the smallest error, then the
    largest margin; None if nothing is reachable."""
    found = []
    steps = [0.0]
    k = 1
    while k * GRID_DEG <= max_error_deg + 1e-9:
        steps += [k * GRID_DEG, -k * GRID_DEG]
        k += 1
    for wanted in headings:
        for s in steps:
            h = norm_deg(wanted + s)
            m = reach.margin(x, y, h)
            if m is not None:
                found.append((abs(s), -m, h))
    if not found:
        return None
    err, neg_m, h = min(found)
    return h, err, -neg_m


def advise(maps, part_xy, part_yaw, slot_xy, slot_ref_yaw, max_error_deg=0.0):
    """Per arm: can it pick the part AND place it in the slot at the exact
    angle? Returns {arm: {'pick': (h, err, m) or None, 'place': ... , 'ok': bool}}."""
    out = {}
    for arm, reach in maps.items():
        pick = None if part_xy is None else best_exact(
            reach, part_xy[0], part_xy[1], grasp_headings(part_yaw), max_error_deg)
        place = None if slot_xy is None else best_exact(
            reach, slot_xy[0], slot_xy[1], place_headings(slot_ref_yaw), max_error_deg)
        ok = (part_xy is None or pick is not None) and (slot_xy is None or place is not None)
        out[arm] = {'pick': pick, 'place': place, 'ok': ok}
    return out


def tray_moves(reach, slot_xy, slot_ref_yaw, tray_xy, max_shift=0.12, max_turn=30.0):
    """Smallest tray moves (translation + turn about the tray centre) that bring
    this slot within exact reach. Returns a list of (dx, dy, dturn_deg, heading)
    sorted by size of the move (turn: 1 deg counts like 0.4 cm)."""
    found = []
    steps_xy = [round(i * GRID_XY, 2) for i in range(-int(max_shift / GRID_XY),
                                                     int(max_shift / GRID_XY) + 1)]
    turns = range(-int(max_turn), int(max_turn) + 1, GRID_DEG)
    rx, ry = slot_xy[0] - tray_xy[0], slot_xy[1] - tray_xy[1]
    for turn in turns:
        a = math.radians(turn)
        sx = tray_xy[0] + rx * math.cos(a) - ry * math.sin(a)
        sy = tray_xy[1] + rx * math.sin(a) + ry * math.cos(a)
        for dx in steps_xy:
            for dy in steps_xy:
                hit = best_exact(reach, sx + dx, sy + dy, place_headings(slot_ref_yaw + turn))
                if hit is not None:
                    cost = math.hypot(dx, dy) + 0.004 * abs(turn)
                    found.append((cost, dx, dy, float(turn), hit[0]))
    found.sort()
    return [(dx, dy, turn, h) for _, dx, dy, turn, h in found]


def steady(reference, live, limit):
    """KARIS_STEADY_PLACE_V1: (value, used_reference, distance). The reference
    (x, y) if it exists and is within `limit` m of the live one, else the live one."""
    if reference is None:
        return tuple(live[:2]), False, None
    d = math.hypot(reference[0] - live[0], reference[1] - live[1])
    if d <= limit:
        return tuple(reference[:2]), True, d
    return tuple(live[:2]), False, d


def rotate_xy(xy, turn_deg):
    """(x, y) turned counter-clockwise by turn_deg."""
    a = math.radians(turn_deg)
    return (xy[0] * math.cos(a) - xy[1] * math.sin(a),
            xy[0] * math.sin(a) + xy[1] * math.cos(a))


def describe_move(dx, dy, turn):
    parts = []
    if abs(dx) > 1e-9:
        parts.append(f'{abs(dx)*100:.0f} cm {"away from" if dx > 0 else "towards"} the robot')
    if abs(dy) > 1e-9:
        parts.append(f'{abs(dy)*100:.0f} cm to the robot\'s {"left" if dy > 0 else "right"}')
    if abs(turn) > 1e-9:
        parts.append(f'turn {abs(turn):.0f} deg {"counter-clockwise" if turn > 0 else "clockwise"} '
                     '(seen from above)')
    return ', '.join(parts) if parts else 'no move needed'


def compact(src, dst, note=''):
    """Keep only reachable rows of a raw builder CSV (arm,x,y,theta,margin)."""
    kept = 0
    with open(src, newline='') as f, open(dst, 'w', newline='') as out:
        out.write('# KARIS_REACH_V1 ratblock reach map (cuRobo v2 IK, 64 seeds, self-collision,\n'
                  '# grasp height AND +10 cm, >= 0.05 rad joint margin, waist 0, other arm at\n'
                  '# 2_arm_ready; 2 cm / 5 deg grid; built with karis_reach_maps/'
                  'build_reach_map_curobo.py). ' + note + '\n')
        w = csv.writer(out)
        w.writerow(['arm', 'x', 'y', 'theta', 'margin'])
        for r in csv.DictReader(f):
            if r['ok_grasp'] == '1' and r['ok_above'] == '1':
                w.writerow([r['arm'], r['x'], r['y'], r['theta'], r['margin']])
                kept += 1
    return kept


if __name__ == '__main__':
    import sys
    if len(sys.argv) >= 4 and sys.argv[1] == 'compact':
        print(f'{compact(sys.argv[2], sys.argv[3], " ".join(sys.argv[4:]))} reachable rows written')
    else:
        print('usage: karis_reach.py compact RAW.csv OUT.csv [note]')
