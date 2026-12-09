#!/usr/bin/env python3
"""KARIS_IK_MARGIN_V1: choose an IK solution that keeps away from joint limits.

The G1 arm has 7 joints, so a wrist pose has a family of solutions (elbow
swivel). KDL returns the first one it finds from the current joint state, and
for targets such as right_far / right_outer that solution put
right_wrist_roll_joint exactly on its URDF limit (0.000-0.007 rad margin).
Wrist correction may move a joint 0.035 rad and keeps 0.015 rad from a bound,
so it then aborts with "Correction too close to a URDF joint bound".

This module only decides which seeds to try and which solution to keep; the
caller runs MoveIt /compute_ik (collision-checked) for every seed. Pure
Python, no ROS.
"""
import math
import random
import xml.etree.ElementTree as ET

# Correction max offset (0.035) + its own bound margin (0.015).
MIN_MARGIN_RAD = 0.05
# Above this, a solution is considered comfortable; then prefer small travel.
PREFERRED_MARGIN_RAD = 0.10
SPREADS_RAD = (0.25, 0.5, 0.8)
# The first solution is kept without trying other seeds only if no joint moves
# more than this (2026-12-08: KDL alternated between 0.95 and 2.0 rad for one
# pick, i.e. a 2.6 s or a 4.6 s approach to the same wrist pose).
COMFORT_TRAVEL_RAD = 1.2


def load_limits(urdf_path, joints):
    """{joint: (lower, upper)} from the URDF; every joint must be revolute."""
    root = ET.parse(urdf_path).getroot()
    found = {}
    for joint in root.findall('joint'):
        name = joint.get('name')
        if name not in joints:
            continue
        limit = joint.find('limit')
        if joint.get('type') != 'revolute' or limit is None:
            raise ValueError(f'{name} has no revolute limits in {urdf_path}')
        low, high = float(limit.get('lower')), float(limit.get('upper'))
        if not (math.isfinite(low) and math.isfinite(high) and low < high):
            raise ValueError(f'{name} has invalid limits {low}..{high}')
        found[name] = (low, high)
    missing = [j for j in joints if j not in found]
    if missing:
        raise ValueError(f'No URDF limits for {missing}')
    return found


def margins(values, limits):
    """{joint: distance to the nearest limit} (negative = outside)."""
    return {j: min(values[j] - lo, hi - values[j]) for j, (lo, hi) in limits.items()}


def min_margin(values, limits):
    joint, value = min(margins(values, limits).items(), key=lambda kv: kv[1])
    return value, joint


def travel(values, current, joints):
    return max(abs(values[j] - current[j]) for j in joints)


def seeds(current, limits, count, rng=None, spreads=SPREADS_RAD):
    """Seed joint dicts around the current state, inside the limits with
    MIN_MARGIN to spare. Deterministic for a given rng."""
    rng = rng or random.Random(0)
    out = []
    for i in range(count):
        spread = spreads[min(i * len(spreads) // max(count, 1), len(spreads) - 1)]
        seed = {}
        for joint, (lo, hi) in limits.items():
            low, high = lo + MIN_MARGIN_RAD, hi - MIN_MARGIN_RAD
            value = current[joint] + rng.uniform(-spread, spread)
            seed[joint] = min(high, max(low, value))
        out.append(seed)
    return out


def choose(solutions, current, limits, min_margin_rad=MIN_MARGIN_RAD,
           preferred_margin_rad=PREFERRED_MARGIN_RAD):
    """Pick one solution from a list of joint dicts.

    1. Solutions with >= preferred margin: the one with the smallest travel.
    2. Otherwise solutions with >= min margin: the one with the largest margin.
    3. Otherwise the largest margin, flagged ok=False (correction may then
       abort at the bound, as before; the motion itself is unchanged).
    Returns (values, info dict).
    """
    if not solutions:
        raise ValueError('No IK solutions to choose from')
    rated = []
    for values in solutions:
        margin, joint = min_margin(values, limits)
        rated.append((margin, joint, travel(values, current, limits), values))
    comfortable = [r for r in rated if r[0] >= preferred_margin_rad]
    if comfortable:
        best = min(comfortable, key=lambda r: r[2])
    else:
        best = max(rated, key=lambda r: r[0])
    margin, joint, moved, values = best
    return values, {
        'ok': margin >= min_margin_rad, 'margin_rad': margin, 'tightest_joint': joint,
        'travel_rad': moved, 'candidates': len(solutions),
    }


def search(solve, current, limits, extra_seeds=12, rng=None,
           min_margin_rad=MIN_MARGIN_RAD, preferred_margin_rad=PREFERRED_MARGIN_RAD):
    """Run IK from the current state and, if that solution is too close to a
    limit or needs a long joint travel, from extra seeds.

    solve(seed_dict) -> (code, values_or_None) where code 1 = success.
    Returns (code, values, info). code is the first call's code if no seed
    found a solution at all.
    """
    code, first = solve(dict(current))
    solutions = []
    if code == 1:
        solutions.append(first)
        margin, _ = min_margin(first, limits)
        comfortable = (margin >= preferred_margin_rad and
                       travel(first, current, limits) <= COMFORT_TRAVEL_RAD)
        if comfortable or extra_seeds <= 0:
            values, info = choose(solutions, current, limits, min_margin_rad, preferred_margin_rad)
            info['seeds_tried'] = 1
            return 1, values, info
    tried = 1
    for seed in seeds(current, limits, extra_seeds, rng):
        tried += 1
        seed_code, values = solve(seed)
        if seed_code == 1:
            solutions.append(values)
    if not solutions:
        return code, None, {'ok': False, 'seeds_tried': tried, 'candidates': 0}
    values, info = choose(solutions, current, limits, min_margin_rad, preferred_margin_rad)
    info['seeds_tried'] = tried
    return 1, values, info
