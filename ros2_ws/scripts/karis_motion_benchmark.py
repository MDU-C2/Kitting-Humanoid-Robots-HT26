#!/usr/bin/env python3
"""Repeatable G1 wrist-accuracy benchmark: fixed targets, per-stage errors.

Runs the SAME list of wrist poses (karis_benchmark_targets.json) every test round
so error changes come from code/settings, not from different object positions or
perception noise. KARIS is not needed.

For every target and repeat:
  1. (optional) return to the SRDF home pose (default 2_arm_ready) - same start state
  2. collision-checked IK for the target (minus optional bias compensation)
  3. MoveIt plan-only, shown in RViz (/display_planned_path), waypoints re-checked
  4. the operator types execute (or skip / quit) - NOTHING moves without it
  5. per-stage errors logged to the stage CSV (see karis_motion_stages.py)

Analyse with:  python3 karis_error_report.py /workspace/karis_goal_logs/stage_errors.csv

Same physical prerequisites as karis_object_review_execute.py: the MoveIt-XR
pipeline is running, a trained operator watches the robot with an independent stop.
"""
import argparse
import json
import math
import sys
import time
from pathlib import Path

import rclpy
from moveit_msgs.msg import DisplayTrajectory
from moveit_msgs.srv import GetPositionIK

from karis_object_review_execute import ObjectPlanner, DEFAULT_PICK_OFFSETS_M
from karis_motion_stages import (StageRecorder, print_stage_summary,
                                 add_motion_error_args, validate_motion_error_args)

DEFAULT_TARGETS = Path(__file__).with_name('karis_benchmark_targets.json')
DEFAULT_SRDF = '/workspace/src/g1_moveit_config/config/g1.srdf'


def load_targets(path, arm, only=None):
    data = json.loads(Path(path).read_text(encoding='utf-8'))
    if data.get('frame') != 'pelvis':
        raise ValueError('Benchmark targets must be in the pelvis frame')
    targets = [t for t in data['targets'] if t['arm'] == arm]
    if only:
        wanted = set(only)
        targets = [t for t in targets if t['name'] in wanted]
        missing = wanted - {t['name'] for t in targets}
        if missing:
            raise ValueError(f'Unknown target(s) for {arm}: {sorted(missing)}')
    for t in targets:
        if len(t['xyz']) != 3 or len(t['quat']) != 4 or not all(
                math.isfinite(float(v)) for v in (*t['xyz'], *t['quat'])):
            raise ValueError(f'Invalid target {t.get("name")}')
    if not targets:
        raise ValueError(f'No benchmark targets for arm {arm}')
    return targets


def ask(prompt):
    """Return 'execute', 'skip' or 'quit'. Only the full word executes."""
    while True:
        try:
            answer = input(prompt).strip().lower()
        except EOFError:
            return 'quit'
        if answer in ('execute', 'skip', 'quit'):
            return answer
        if answer in ('s', 'q'):
            return {'s': 'skip', 'q': 'quit'}[answer]
        print('Type execute (approve physical motion), skip, or quit.')


class Benchmark:
    def __init__(self, planner, args):
        self.p = planner
        self.args = args
        self.group = f'{planner.arm}_arm'
        self.recorder = (StageRecorder(planner, args.stage_log, args.action_stage_log,
                                       args.run_label, 'bench') if args.stage_log else None)
        self.ik_client = planner.service(GetPositionIK, '/compute_ik')
        self.results = []

    def show(self, trajectory):
        display = DisplayTrajectory()
        display.trajectory = [trajectory]
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline:
            self.p.display_pub.publish(display)
            rclpy.spin_once(self.p.node, timeout_sec=0.1)

    def check_start(self, trajectory):
        state = self.p.measured_state(timeout=3.0)
        q = dict(zip(state.name, state.position))
        jt = trajectory.joint_trajectory
        first = dict(zip(jt.joint_names, jt.points[0].positions))
        mismatch = max(abs(q[j] - first[j]) for j in self.p.joints)
        if mismatch > self.p.max_start_error:
            raise RuntimeError(f'Arm moved since planning ({mismatch:.4f} rad); replan.')

    def approve_and_run(self, trajectory, label):
        """Show, re-check, ask, execute. Returns (decision, success, sent_wall)."""
        self.show(trajectory)
        self.p.valid_at_selected_waypoints(trajectory)
        jt = trajectory.joint_trajectory
        stamp = jt.points[-1].time_from_start
        print(f'{label}: {len(jt.points)} points, {stamp.sec + stamp.nanosec*1e-9:.2f}s. '
              'Review in RViz (/display_planned_path).')
        decision = ask(f'{label} -> execute / skip / quit: ')
        if decision != 'execute':
            return decision, False, None
        self.check_start(trajectory)
        sent_wall = time.time()
        ok = self.p.execute_named_trajectory(trajectory, label)
        return decision, ok, sent_wall

    def go_home(self):
        home = self.args.home
        if home == 'none':
            return 'execute'
        if self.p.near_named_pose(self.group, home, tolerance_rad=0.02):
            print(f'Already at {home}.')
            return 'execute'
        trajectory = self.p.plan_named_pose(self.group, home)
        decision, ok, _ = self.approve_and_run(trajectory, f'HOME {home}')
        if decision == 'execute' and not ok:
            raise RuntimeError(f'Home motion {home} did not succeed; stopping benchmark.')
        return decision

    def run_target(self, target, repeat):
        name = target['name']
        label = f'[{repeat}] {name}'
        desired_xyz = tuple(float(v) for v in target['xyz'])
        desired_quat = tuple(float(v) for v in target['quat'])
        ik_xyz = self.p.ik_target(desired_xyz)
        measured = self.p.measured_state()
        code, ik = self.p.compute_ik(self.ik_client, ik_xyz, desired_quat, measured)
        if code != 1:
            print(f'{label}: no collision-free IK (MoveIt code {code}); target skipped.')
            self.results.append((name, repeat, 'ik_failed', None))
            return 'skip'
        ik_joints = {j: float(ik[j]) for j in self.p.joints}
        trajectory = self.p.plan_joint_goal(self.group, ik_joints, label)
        decision, ok, sent_wall = self.approve_and_run(trajectory, label)
        if decision != 'execute':
            self.results.append((name, repeat, decision, None))
            return decision
        rows = None
        if self.recorder is not None:
            try:
                rows = self.recorder.record(
                    target_name=name, repeat=repeat, desired_xyz=desired_xyz,
                    desired_quat=desired_quat, ik_joints=ik_joints,
                    trajectory=trajectory, sent_wall=sent_wall, moveit_success=ok,
                    extra_flags={'home': self.args.home,
                                 'target_previously_executed': target.get('previously_executed')})
                print_stage_summary(rows)
            except Exception as exc:  # telemetry only
                print(f'WARNING: stage logging failed for {label}: {exc}')
        final = next((r for r in rows or [] if r['stage'] == 'final'
                      and r['link'].endswith('wrist_yaw_link')), None)
        self.results.append((name, repeat, 'success' if ok else 'failed',
                             float(final['err_3d_mm']) if final else None))
        return 'execute'

    def run(self, targets):
        for repeat in range(1, self.args.repeats + 1):
            for target in targets:
                print(f'\n===== repeat {repeat}/{self.args.repeats}: {target["name"]} =====')
                if not target.get('previously_executed', True):
                    print('NOTE: this target has never been executed before; review RViz carefully.')
                try:
                    if self.go_home() == 'quit':
                        return
                    if self.run_target(target, repeat) == 'quit':
                        return
                except RuntimeError as exc:
                    print(f'ERROR at {target["name"]}: {exc}', file=sys.stderr)
                    self.results.append((target['name'], repeat, 'error', None))
                    if 'timeout' in str(exc):
                        print('Execution outcome unknown; stopping benchmark.', file=sys.stderr)
                        return

    def summary(self):
        print('\n=== BENCHMARK SUMMARY (final wrist error, encoder FK) ===')
        errors = [e for *_, e in self.results if e is not None]
        for name, repeat, status, err in self.results:
            text = f'{err:6.2f} mm' if err is not None else '     -   '
            print(f'  {name:24s} repeat {repeat}: {status:10s} {text}')
        if errors:
            ordered = sorted(errors)
            p95 = ordered[min(len(ordered) - 1, math.ceil(0.95 * len(ordered)) - 1)]
            print(f'  n={len(errors)} mean={sum(errors)/len(errors):.2f} mm '
                  f'p95={p95:.2f} mm max={max(errors):.2f} mm')
        if self.args.stage_log:
            print(f'Full per-stage analysis: python3 {Path(__file__).with_name("karis_error_report.py")} '
                  f'{self.args.stage_log}')


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--arm', choices=('left', 'right'), required=True)
    parser.add_argument('--targets', default=str(DEFAULT_TARGETS))
    parser.add_argument('--only', default='', help='Comma-separated target names to run.')
    parser.add_argument('--repeats', type=int, default=2, help='Passes over all targets (1..5).')
    parser.add_argument('--home', default='2_arm_ready',
                        help='SRDF arm pose to return to before every target, or "none".')
    parser.add_argument('--srdf', default=DEFAULT_SRDF)
    parser.add_argument('--velocity-scaling', type=float, default=1.0)
    parser.add_argument('--acceleration-scaling', type=float, default=1.0)
    parser.add_argument('--max-start-error', type=float, default=0.06)
    parser.add_argument('--ik-timeout', type=float, default=1.5)
    add_motion_error_args(parser)
    args = parser.parse_args()
    validate_motion_error_args(parser, args)
    if not args.run_label:
        parser.error('--run-label is required for benchmarks (e.g. r0_baseline)')
    if not 1 <= args.repeats <= 5:
        parser.error('--repeats must be 1..5')
    for name, value in (('--velocity-scaling', args.velocity_scaling),
                        ('--acceleration-scaling', args.acceleration_scaling)):
        if not math.isfinite(value) or not 0.0 < value <= 1.0:
            parser.error(f'{name} must be in (0,1]')
    only = [n.strip() for n in args.only.split(',') if n.strip()]
    targets = load_targets(args.targets, args.arm, only)

    print(f'BENCHMARK {args.run_label}: arm={args.arm}, {len(targets)} targets x {args.repeats} repeats, '
          f'home={args.home}')
    print(f'Goal joint tolerance={args.goal_joint_tolerance:.4f} rad, bias={args.bias_comp_mm} mm, '
          f'velocity={args.velocity_scaling:.0%}')
    print(f'Stage CSV: {args.stage_log or "disabled"}; action stage log: {args.action_stage_log}')
    print('Each motion requires typing execute after RViz review.')

    offsets = DEFAULT_PICK_OFFSETS_M[args.arm]
    planner = None
    try:
        planner = ObjectPlanner(
            args.arm, offsets['height'], offsets['wrist_backoff'], offsets['side_offset'],
            300.0, args.max_start_error, args.velocity_scaling, args.acceleration_scaling,
            1, args.ik_timeout, None, srdf_path=args.srdf,
            goal_tolerance=args.goal_joint_tolerance, bias_comp_m=args.bias_comp_m,
            stage_log=None, action_stage_log=args.action_stage_log,
            run_label=args.run_label, require_karis=False,
            node_name='karis_motion_benchmark')
        if args.arm == 'left' and planner.left_palm_axis != 'minus-y':
            raise RuntimeError('Left benchmark requires the minus-y palm axis')
        if not planner.execution_setting():
            raise RuntimeError('/move_group allow_trajectory_execution is FALSE')
        if args.home != 'none':
            planner.load_srdf_states()
            if (f'{args.arm}_arm', args.home) not in planner.srdf_states:
                raise RuntimeError(f'SRDF has no {args.arm}_arm/{args.home} pose')
        bench = Benchmark(planner, args)
        try:
            bench.run(targets)
        except KeyboardInterrupt:
            print('\nInterrupted.')
        bench.summary()
        return 0
    except (RuntimeError, ValueError) as exc:
        print(f'ERROR: {exc}', file=sys.stderr)
        return 2
    finally:
        if planner is not None:
            planner.close()
        elif rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
