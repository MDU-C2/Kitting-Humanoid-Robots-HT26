#!/usr/bin/env python3
"""Summarise stage_errors.csv from the G1 motion-error iteration.

KARIS_MOTION_STAGES_V1 -- standard library only, runs anywhere.

  python3 karis_error_report.py /workspace/karis_goal_logs/stage_errors.csv
  python3 karis_error_report.py stage_errors.csv --arm right --labels r0_baseline,r1_tol001

For each run label x arm x link it prints:
  * outcomes per execution
  * per-stage error: mean / p95 / max 3D, mean rotation, mean X/Y/Z (bias)
  * how much each step adds (ik -> planned -> track_end -> settled -> corrected -> final)
  * per-joint offset from the IK solution (mrad), per stage
  * final error per target (pose dependence)
then a round comparison and a suggested --bias-comp-mm.
"""
import argparse
import csv
import json
import math
import sys
from collections import Counter, OrderedDict, defaultdict
from statistics import mean, pstdev

STAGES = ('ik', 'planned', 'track_end', 'settled', 'corrected', 'final')
ARM_PARTS = ('shoulder_pitch', 'shoulder_roll', 'shoulder_yaw', 'elbow',
             'wrist_roll', 'wrist_pitch', 'wrist_yaw')
STEP_MEANING = {
    ('ik', 'planned'): 'planning (joint goal tolerance)',
    ('planned', 'track_end'): 'tracking lag during the trajectory',
    ('track_end', 'settled'): 'settling (gains / gravity offset)',
    ('settled', 'corrected'): 'wrist correction',
    ('settled', 'final'): 'drift after HOLD',
    ('corrected', 'final'): 'drift after corrected HOLD',
    ('planned', 'final'): 'execution total',
}


def percentile(values, pct):
    if not values:
        return float('nan')
    ordered = sorted(values)
    rank = max(1, math.ceil(pct / 100.0 * len(ordered)))
    return ordered[rank - 1]


def fnum(row, key):
    try:
        value = float(row.get(key, ''))
    except ValueError:
        return None
    return value if math.isfinite(value) else None


def link_kind(link):
    return 'wrist' if link.endswith('wrist_yaw_link') else 'palm'


def load(paths):
    rows = []
    for path in paths:
        with open(path, newline='', encoding='utf-8') as stream:
            rows.extend(csv.DictReader(stream))
    return rows


def executions(rows):
    """{execution_id: {stage: row}} preserving order."""
    out = OrderedDict()
    for row in rows:
        out.setdefault(row['execution_id'], {})[row['stage']] = row
    return out


def vector(row):
    return tuple(fnum(row, f'error_{a}_mm') for a in 'xyz')


def stage_stats(execs, stage):
    rows = [e[stage] for e in execs.values() if stage in e]
    d3 = [fnum(r, 'error_3d_mm') for r in rows]
    d3 = [v for v in d3 if v is not None]
    if not d3:
        return None
    axes = [[fnum(r, f'error_{a}_mm') for r in rows] for a in 'xyz']
    rot = [v for v in (fnum(r, 'rotation_error_deg') for r in rows) if v is not None]
    return dict(n=len(d3), mean=mean(d3), p95=percentile(d3, 95), max=max(d3),
                rot=mean(rot) if rot else float('nan'),
                bias=[mean(a) if a else float('nan') for a in axes],
                sd=[pstdev(a) if len(a) > 1 else float('nan') for a in axes])


def step_stats(execs):
    """Mean change in |error| and mean size of the error-vector change per step."""
    result = []
    for a, b in [('ik', 'planned'), ('planned', 'track_end'), ('track_end', 'settled'),
                 ('settled', 'corrected'), ('settled', 'final'), ('corrected', 'final'),
                 ('planned', 'final')]:
        deltas, moves = [], []
        for e in execs.values():
            if a not in e or b not in e:
                continue
            # settled->final only when no correction ran in between
            if (a, b) == ('settled', 'final') and 'corrected' in e:
                continue
            va, vb = vector(e[a]), vector(e[b])
            if None in va or None in vb:
                continue
            deltas.append(fnum(e[b], 'error_3d_mm') - fnum(e[a], 'error_3d_mm'))
            moves.append(math.dist(va, vb))
        if deltas:
            result.append((a, b, len(deltas), mean(deltas), mean(moves)))
    return result


def joint_stats(execs):
    """{stage: {part: (mean, max_abs)}} of measured-minus-IK joint offsets, mrad."""
    out = {}
    for stage in STAGES[1:]:
        per = {}
        for part in ARM_PARTS:
            values = [fnum(e[stage], f'dq_vs_ik_{part}_mrad') for e in execs.values() if stage in e]
            values = [v for v in values if v is not None]
            if values:
                per[part] = (mean(values), max(abs(v) for v in values))
        if per:
            out[stage] = per
    return out


def current_bias(execs):
    seen = Counter()
    for e in execs.values():
        row = next(iter(e.values()))
        try:
            seen[tuple(json.loads(row.get('flags_json') or '{}').get('bias_comp_mm', (0, 0, 0)))] += 1
        except ValueError:
            seen[(0, 0, 0)] += 1
    return list(seen.most_common(1)[0][0]) if seen else [0.0, 0.0, 0.0]


def report_group(label, arm, link, rows):
    execs = executions(rows)
    print(f'\n{"=" * 78}\n{label} | {arm} | {link_kind(link)} ({link}) | {len(execs)} executions')
    outcomes = Counter(next(iter(e.values()))['outcome'] for e in execs.values())
    action = Counter(next(iter(e.values())).get('action_outcome') or 'no_action_record'
                     for e in execs.values())
    print('  outcomes: ' + ', '.join(f'{k}={v}' for k, v in outcomes.items()) +
          ' | action server: ' + ', '.join(f'{k}={v}' for k, v in action.items()))

    print(f"\n  {'stage':10s} {'n':>3s} {'mean3D':>7s} {'p95':>7s} {'max':>7s} {'rot°':>6s}"
          f" {'biasX':>7s} {'biasY':>7s} {'biasZ':>7s}   (mm)")
    stats = {}
    for stage in STAGES:
        s = stage_stats(execs, stage)
        if s is None:
            continue
        stats[stage] = s
        print(f"  {stage:10s} {s['n']:3d} {s['mean']:7.2f} {s['p95']:7.2f} {s['max']:7.2f} "
              f"{s['rot']:6.2f} {s['bias'][0]:+7.2f} {s['bias'][1]:+7.2f} {s['bias'][2]:+7.2f}")
    missing = [s for s in ('track_end', 'settled') if s not in stats]
    if missing:
        print(f'  NOTE: no {"/".join(missing)} rows: the action server did not write '
              'G1_STAGE_LOG_V1 records (restart run_g1.sh after updating the code).')

    steps = step_stats(execs)
    if steps:
        print(f"\n  {'step':22s} {'n':>3s} {'Δ|err|':>8s} {'|Δvec|':>8s}  meaning")
        for a, b, n, delta, move in steps:
            print(f'  {a + " -> " + b:22s} {n:3d} {delta:+8.2f} {move:8.2f}  '
                  f'{STEP_MEANING.get((a, b), "")}')
        single = [s for s in steps if (s[0], s[1]) != ('planned', 'final')]
        if single:
            worst = max(single, key=lambda s: s[4])
            print(f'  -> largest single step: {worst[0]} -> {worst[1]} '
                  f'({STEP_MEANING.get((worst[0], worst[1]), "")}), '
                  f'moves the wrist {worst[4]:.2f} mm on average')

    if link_kind(link) == 'wrist':
        joints = joint_stats(execs)
        if joints:
            order = [s for s in STAGES[1:] if s in joints]
            print('\n  joint offset from IK, mean (max |.|) in mrad:')
            print('  ' + f"{'joint':15s}" + ''.join(f'{s:>18s}' for s in order))
            for part in ARM_PARTS:
                cells = []
                for stage in order:
                    value = joints[stage].get(part)
                    cells.append(f'{value[0]:+8.2f} ({value[1]:5.2f})' if value else ' ' * 18)
                print(f'  {part:15s}' + ''.join(f'{c:>18s}' for c in cells))
            last = order[-1]
            worst_joint = max(joints[last].items(), key=lambda kv: abs(kv[1][0]))
            print(f'  -> largest mean joint offset at {last}: {worst_joint[0]} '
                  f'{worst_joint[1][0]:+.2f} mrad')

        per_target = defaultdict(list)
        for e in execs.values():
            if 'final' in e and fnum(e['final'], 'error_3d_mm') is not None:
                per_target[e['final']['target_id']].append(e['final'])
        if per_target:
            print(f"\n  final error per target: {'target':24s} {'n':>3s} {'mean3D':>7s} "
                  f"{'X':>7s} {'Y':>7s} {'Z':>7s}")
            for target, trows in per_target.items():
                d3 = mean(fnum(r, 'error_3d_mm') for r in trows)
                axes = [mean(fnum(r, f'error_{a}_mm') for r in trows) for a in 'xyz']
                print(f"  {'':24s}{target[:24]:24s} {len(trows):3d} {d3:7.2f} "
                      f'{axes[0]:+7.2f} {axes[1]:+7.2f} {axes[2]:+7.2f}')
    return stats, execs


def suggest_bias(label, arm, execs):
    finals = [e['final'] for e in execs.values() if 'final' in e]
    if len(finals) < 3:
        print(f'\nBias suggestion ({label}/{arm}): need at least 3 final rows.')
        return
    axes = [[fnum(r, f'error_{a}_mm') for r in finals] for a in 'xyz']
    means = [mean(a) for a in axes]
    se = [pstdev(a) / math.sqrt(len(a)) for a in axes]
    old = current_bias(execs)
    new = [o + m for o, m in zip(old, means)]
    significant = [abs(m) > 2 * s for m, s in zip(means, se)]
    print(f'\nBias suggestion ({label}/{arm}, wrist final, n={len(finals)}):')
    print('  residual mean X/Y/Z = ' + ', '.join(
        f'{m:+.2f}±{2*s:.2f}' for m, s in zip(means, se)) + ' mm (±2 SE)')
    if not any(significant):
        print('  No axis has a significant bias (|mean| < 2 SE). Bias compensation not useful.')
        return
    applied = [n if sig else o for n, o, sig in zip(new, old, significant)]
    print(f'  current --bias-comp-mm {old[0]:.2f},{old[1]:.2f},{old[2]:.2f}')
    print(f'  suggested --bias-comp-mm {applied[0]:.2f},{applied[1]:.2f},{applied[2]:.2f}'
          '  (only significant axes changed)')
    spread = math.sqrt(sum(pstdev(a) ** 2 for a in axes))
    print(f'  NOTE: scatter around the mean is {spread:.2f} mm; a constant offset cannot remove it.')


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('csv', nargs='+', help='stage_errors.csv file(s)')
    parser.add_argument('--arm', choices=('left', 'right'))
    parser.add_argument('--link', choices=('wrist', 'palm', 'both'), default='both')
    parser.add_argument('--labels', help='Comma-separated run labels, in comparison order')
    parser.add_argument('--source', choices=('benchmark', 'karis_object', 'all'), default='all')
    args = parser.parse_args()

    rows = load(args.csv)
    if args.arm:
        rows = [r for r in rows if r['arm'] == args.arm]
    if args.source != 'all':
        rows = [r for r in rows if r['source'] == args.source]
    if args.link != 'both':
        rows = [r for r in rows if link_kind(r['link']) == args.link]
    labels = list(OrderedDict.fromkeys(r['run_label'] for r in rows))
    if args.labels:
        wanted = [x.strip() for x in args.labels.split(',') if x.strip()]
        labels = [x for x in wanted if x in labels]
    if not rows or not labels:
        print('No matching rows.')
        return 1

    groups = OrderedDict()
    for row in rows:
        if row['run_label'] in labels:
            groups.setdefault((row['run_label'], row['arm'], row['link']), []).append(row)
    summary = {}
    for (label, arm, link) in sorted(groups, key=lambda k: (labels.index(k[0]), k[1], k[2])):
        stats, execs = report_group(label, arm, link, groups[(label, arm, link)])
        summary[(label, arm, link_kind(link))] = (stats, execs)

    print(f'\n{"=" * 78}\nROUND COMPARISON (final stage; falls back to settled)')
    print(f"  {'label':18s} {'arm':5s} {'link':5s} {'n':>3s} {'mean3D':>7s} {'Δprev':>7s} "
          f"{'p95':>7s} {'rot°':>6s} {'ok%':>5s}")
    previous = {}
    for (label, arm, kind), (stats, execs) in summary.items():
        s = stats.get('final') or stats.get('settled')
        if s is None:
            continue
        ok = sum(1 for e in execs.values() if next(iter(e.values()))['outcome'] == 'success')
        prev = previous.get((arm, kind))
        delta = f'{s["mean"] - prev:+7.2f}' if prev is not None else f'{"":>7s}'
        print(f"  {label[:18]:18s} {arm:5s} {kind:5s} {s['n']:3d} {s['mean']:7.2f} {delta} "
              f"{s['p95']:7.2f} {s['rot']:6.2f} {100.0 * ok / max(1, len(execs)):5.0f}")
        previous[(arm, kind)] = s['mean']

    latest = labels[-1]
    for arm in ('left', 'right'):
        entry = summary.get((latest, arm, 'wrist'))
        if entry:
            suggest_bias(latest, arm, entry[1])
    print('\nAll errors are joint encoders + URDF FK, not external measurement.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
