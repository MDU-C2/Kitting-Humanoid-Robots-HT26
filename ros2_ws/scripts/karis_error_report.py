#!/usr/bin/env python3
"""Summarise per-stage motion errors written by the KARIS planner / benchmark.

  python3 karis_error_report.py /workspace/karis_goal_logs/stage_errors.csv
  python3 karis_error_report.py stage_errors.csv --labels r0_baseline,r1_tol001 --markdown out.md

Sections (per run label, arm and link):
  1. Error vs desired at each stage (mean / p95 / max 3D, signed mean = bias, rotation)
  2. Error ADDED by each step (distance between consecutive stages, same execution)
  3. Per-joint offsets: planned - IK and final - planned (signed mean, rad)
  4. Outcomes (MoveIt success / action-server outcome)
  5. Round comparison of the final wrist error, and a bias-compensation suggestion
No ROS needed; reads CSV only.
"""
import argparse
import csv
import json
import math
import sys
from collections import OrderedDict, defaultdict
from statistics import mean

STAGE_ORDER = ('ik', 'planned', 'track_end', 'settled', 'corrected', 'final')
STEP_MEANING = {
    'ik': 'desired -> IK solution (bias comp / IK accuracy)',
    'planned': 'IK -> planned end (goal tolerance)',
    'track_end': 'planned -> trajectory end (tracking lag)',
    'settled': 'trajectory end -> settled (settling)',
    'corrected': 'settled -> corrected (wrist correction)',
    'final': 'previous -> final after hold (hold drift)',
}


def percentile(values, q):
    ordered = sorted(values)
    if not ordered:
        return float('nan')
    return ordered[min(len(ordered) - 1, max(0, math.ceil(q * len(ordered)) - 1))]


def load(paths):
    rows = []
    for path in paths:
        with open(path, newline='', encoding='utf-8') as stream:
            rows.extend(csv.DictReader(stream))
    if not rows:
        raise SystemExit('No rows found.')
    return rows


def pos(row):
    return tuple(float(row[f'pos_{a}_m']) for a in 'xyz')


def fmt(v, digits=2, signed=False):
    if v is None or (isinstance(v, float) and math.isnan(v)):
        return '-'
    return f'{v:+.{digits}f}' if signed else f'{v:.{digits}f}'


class Report:
    def __init__(self):
        self.lines = []

    def out(self, text=''):
        self.lines.append(text)

    def table(self, header, rows):
        self.out('| ' + ' | '.join(header) + ' |')
        self.out('|' + '|'.join('---' for _ in header) + '|')
        for r in rows:
            self.out('| ' + ' | '.join(str(c) for c in r) + ' |')
        self.out()


def analyse(rows, labels, link_filter, report):
    # executions[(label, arm)][execution_id][(stage, link)] = row
    executions = defaultdict(lambda: defaultdict(dict))
    for r in rows:
        if labels and r['run_label'] not in labels:
            continue
        executions[(r['run_label'], r['arm'])][r['execution_id']][(r['stage'], r['link'])] = r
    order = labels or list(OrderedDict.fromkeys(r['run_label'] for r in rows))
    comparison = []
    for label in order:
        for arm in ('right', 'left'):
            group = executions.get((label, arm))
            if not group:
                continue
            links = sorted({link for ex in group.values() for (_, link) in ex})
            links = [l for l in links if link_filter == 'all' or l.endswith(link_filter)]
            any_row = next(iter(next(iter(group.values())).values()))
            flags = json.loads(any_row.get('flags_json') or '{}')
            report.out(f'## {label or "(no label)"} - {arm} arm - {len(group)} executions')
            report.out()
            report.out('Settings: ' + ', '.join(f'{k}={v}' for k, v in sorted(flags.items())))
            report.out()
            outcome_counts = defaultdict(int)
            for ex in group.values():
                r = next(iter(ex.values()))
                outcome_counts[(r['outcome'], r['action_outcome'])] += 1
            report.out('Outcomes: ' + ', '.join(
                f'{o}/{a}: {n}' for (o, a), n in sorted(outcome_counts.items())))
            report.out()
            for link in links:
                section_stats(label, arm, link, group, report, comparison)
            joint_section(group, arm, report)
    if comparison:
        report.out('## Round comparison - final stage')
        report.out()
        base = {}
        table = []
        for label, arm, link, n, m, p95, mx, rot in comparison:
            key = (arm, link)
            delta = '' if key not in base else fmt(m - base[key], 2, True)
            base.setdefault(key, m)
            table.append((label, arm, link, n, fmt(m), fmt(p95), fmt(mx), fmt(rot), delta))
        report.table(('label', 'arm', 'link', 'n', 'mean 3D mm', 'p95', 'max', 'rot deg',
                      'mean vs first'), table)


def section_stats(label, arm, link, group, report, comparison):
    report.out(f'### {link}')
    report.out()
    table = []
    for stage in STAGE_ORDER:
        values = [ex[(stage, link)] for ex in group.values() if (stage, link) in ex]
        if not values:
            continue
        e3 = [float(r['err_3d_mm']) for r in values]
        rot = [float(r['rot_err_deg']) for r in values]
        bias = [mean(float(r[f'err_{a}_mm']) for r in values) for a in 'xyz']
        table.append((stage, len(values), fmt(mean(e3)), fmt(percentile(e3, 0.95)), fmt(max(e3)),
                      fmt(bias[0], 2, True), fmt(bias[1], 2, True), fmt(bias[2], 2, True),
                      fmt(mean(rot))))
        if stage == 'final':
            comparison.append((label, arm, link, len(values), mean(e3),
                               percentile(e3, 0.95), max(e3), mean(rot)))
            if link.endswith('wrist_yaw_link'):
                flags = json.loads(values[0].get('flags_json') or '{}')
                current = flags.get('bias_comp_mm', [0.0, 0.0, 0.0])
                suggestion = [c + b for c, b in zip(current, bias)]
                report.out(f'Bias suggestion for {arm} (current {current} mm + mean final error): '
                           f'`--bias-comp-mm {suggestion[0]:.1f},{suggestion[1]:.1f},{suggestion[2]:.1f}` '
                           f'(only worthwhile if the signed bias is large vs. its spread)')
                report.out()
    report.table(('stage vs desired', 'n', 'mean 3D mm', 'p95', 'max', 'bias X', 'bias Y',
                  'bias Z', 'rot deg'), table)
    # Error added by each step: distance between consecutive available stages.
    added = defaultdict(list)
    for ex in group.values():
        previous = None
        for stage in STAGE_ORDER:
            row = ex.get((stage, link))
            if row is None:
                continue
            here = pos(row)
            if previous is None:
                desired = tuple(float(row[f'desired_{a}_m']) for a in 'xyz')
                added[stage].append(1000 * math.dist(here, desired))
            else:
                added[stage].append(1000 * math.dist(here, previous))
            previous = here
    report.table(('step', 'n', 'mean mm moved', 'p95', 'max'),
                 [(STEP_MEANING[s], len(added[s]), fmt(mean(added[s])),
                   fmt(percentile(added[s], 0.95)), fmt(max(added[s])))
                  for s in STAGE_ORDER if added.get(s)])


def joint_section(group, arm, report):
    pairs = (('planned', 'ik', 'planned - IK'), ('settled', 'planned', 'settled - planned'),
             ('final', 'planned', 'final - planned'))
    diffs = {name: defaultdict(list) for *_, name in pairs}
    joint_names = []
    for ex in group.values():
        q = {}
        for (stage, link), row in ex.items():
            if link.endswith('wrist_yaw_link') and row.get('joints_json'):
                q[stage] = json.loads(row['joints_json'])
        for a, b, name in pairs:
            if a in q and b in q:
                for j in q[b]:
                    if j in q[a]:
                        diffs[name][j].append(q[a][j] - q[b][j])
                        if j not in joint_names:
                            joint_names.append(j)
    if not joint_names:
        return
    report.out(f'### Per-joint signed mean offset ({arm}, rad; |mean| >> spread means systematic)')
    report.out()
    rows = []
    for j in joint_names:
        cells = [j.replace(f'{arm}_', '').replace('_joint', '')]
        for *_, name in pairs:
            v = diffs[name].get(j)
            cells.append('-' if not v else f'{mean(v):+.4f} (±{(max(v)-min(v))/2:.4f})')
        rows.append(cells)
    report.table(('joint',) + tuple(name for *_, name in pairs), rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('csv', nargs='+')
    parser.add_argument('--labels', default='', help='Comma-separated run labels, in comparison order.')
    parser.add_argument('--link', default='all', choices=('all', 'wrist_yaw_link', 'palm_force_sensor'))
    parser.add_argument('--markdown', default='', help='Also write the report to this .md file.')
    parser.add_argument('--successful-only', action='store_true',
                        help='Ignore executions MoveIt reported as failed.')
    args = parser.parse_args()
    rows = load(args.csv)
    if args.successful_only:
        rows = [r for r in rows if r['outcome'] == 'success']
    labels = [l.strip() for l in args.labels.split(',') if l.strip()]
    report = Report()
    report.out('# G1 motion error report (encoder FK, not external metrology)')
    report.out()
    analyse(rows, labels, args.link, report)
    text = '\n'.join(report.lines)
    print(text)
    if args.markdown:
        with open(args.markdown, 'w', encoding='utf-8') as stream:
            stream.write(text + '\n')
        print(f'\nWritten: {args.markdown}', file=sys.stderr)
    return 0


if __name__ == '__main__':
    sys.exit(main())
