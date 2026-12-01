#!/usr/bin/env python3
"""Fixed-target wrist motion-error benchmark for the G1 (KARIS_MOTION_STAGES_V1).

Runs the SAME pelvis-frame wrist targets every round, so differences between
rounds come from code/config changes, not from perception noise. For each
target and repeat:

  1. return the arm to SRDF 2_arm_ready (identical start pose every time);
  2. IK -> MoveIt joint-space plan -> RViz review;
  3. move ONLY after the operator types execute (skip / quit also accepted).

Every executed target move writes stage rows (ik, planned, track_end,
settled, corrected, final) for wrist and palm to the stage CSV. Analyse with
karis_error_report.py. No KARIS objects are needed.

All planner safeguards (plan age, start-state match, collision recheck of
waypoints, allow_trajectory_execution) are reused from
karis_object_review_execute.py, which must be in the same folder together
with karis_motion_stages.py.
"""
import argparse
import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import karis_motion_stages as stages  # noqa: E402
import karis_object_review_execute as karis  # noqa: E402

import rclpy  # noqa: E402
from moveit_msgs.msg import DisplayTrajectory, RobotState  # noqa: E402
from moveit_msgs.srv import GetPositionIK  # noqa: E402

HOME = '2_arm_ready'
HOME_ACCEPT_RAD = 0.05  # a failed home move still counts if every joint is this close


def default_srdf():
    here = Path(__file__).resolve().parent
    for candidate in (here / 'g1.srdf',
                      here.parent / 'src/g1_moveit_config/config/g1.srdf',
                      Path('/workspace/src/g1_moveit_config/config/g1.srdf')):
        if candidate.is_file():
            return str(candidate)
    return None


def ask(prompt):
    """Return 'execute', 'skip' or 'quit'. Nothing else moves the robot."""
    while True:
        try:
            answer = input(f'{prompt} [execute / skip / quit]: ').strip().lower()
        except EOFError:
            return 'quit'
        if answer in ('execute', 'skip', 'quit'):
            return answer
        if answer in ('q', 'exit'):
            return 'quit'
        print('Type exactly execute, skip or quit.')


class Benchmark:
    def __init__(self, args):
        self.args = args
        self.planner = karis.ObjectPlanner(
            arm=args.arm, height=0.10, wrist_backoff=0.20, side_offset=0.0,
            max_plan_age=args.max_plan_age, max_start_error=args.max_start_error,
            velocity_scaling=args.velocity_scaling,
            acceleration_scaling=args.acceleration_scaling,
            max_ik_trials=1, ik_timeout=args.ik_timeout,
            goal_log='/dev/null', srdf_path=args.srdf, max_step_attempts=1,
            require_objects=False, **karis.motion_error_kwargs(args))
        self.group = f'{args.arm}_arm'
        self.counts = {'executed': 0, 'skipped': 0, 'failed': 0}
        self.auto_moves = 0

    def auto_or_ask(self, prompt, trajectory):
        """--auto-execute: move without typing only if the plan is a short,
        direct joint path; anything else falls back to the typed prompt."""
        if not self.args.auto_execute:
            return ask(prompt)
        jt = trajectory.joint_trajectory
        points = [(tuple(p.positions),
                   p.time_from_start.sec + p.time_from_start.nanosec * 1e-9)
                  for p in jt.points]
        problems = stages.direct_path_problems(
            tuple(jt.joint_names), points, max_detour_rad=self.args.auto_max_detour,
            max_duration_s=self.args.auto_max_duration,
            max_joint_travel_rad=self.args.auto_max_travel)
        if problems:
            print('AUTO-EXECUTE HELD: plan is not a short direct motion:')
            for reason in problems:
                print(f'  - {reason}')
            return ask(prompt)
        duration = points[-1][1]
        print(f'AUTO: direct path, {duration:.1f} s. Moving in {self.args.auto_delay:.0f} s '
              '(Ctrl-C to stop the benchmark; physical stop if the arm is moving).')
        time.sleep(self.args.auto_delay)
        self.auto_moves += 1
        return 'execute'

    def show(self, trajectory, measured):
        display = DisplayTrajectory()
        start = RobotState()
        start.joint_state = measured
        display.trajectory_start = start
        display.trajectory = [trajectory]
        deadline = time.monotonic() + 1.5
        while time.monotonic() < deadline:
            self.planner.display_pub.publish(display)
            rclpy.spin_once(self.planner.node, timeout_sec=0.2)

    def go_home(self):
        """Returns False if the operator quit."""
        if self.planner.near_named_pose(self.group, HOME, tolerance_rad=0.02):
            print(f'Already at {HOME} (all joints within 0.02 rad).')
            return True
        measured = self.planner.measured_state()
        trajectory = self.planner.plan_named_pose(self.group, HOME)
        self.show(trajectory, measured)
        answer = self.auto_or_ask(f'Return {self.args.arm} arm to {HOME}? Review RViz first',
                                  trajectory)
        if answer == 'quit':
            return False
        if answer == 'skip':
            print('Home skipped: this run starts from a different pose than the others.')
            return True
        if not self.planner.execute_named_trajectory(trajectory, f'{self.group}/{HOME}'):
            # Wrist correction can abort a home move on its own safety checks
            # (e.g. residual joint speed after a large wrist_roll turn). Home
            # needs no mm accuracy: continue if the arm stopped close to it.
            deadline = time.monotonic() + 1.5
            while time.monotonic() < deadline:
                rclpy.spin_once(self.planner.node, timeout_sec=0.1)
            if self.planner.near_named_pose(self.group, HOME, tolerance_rad=HOME_ACCEPT_RAD):
                print(f'Home move reported failure, but all joints are within '
                      f'{HOME_ACCEPT_RAD} rad of {HOME}; continuing.')
                return True
            raise RuntimeError(f'Could not reach {HOME}; stopping the benchmark.')
        return True

    def plan_target(self, target, repeat):
        planner = self.planner
        measured = planner.measured_state()
        desired = tuple(float(v) for v in target['xyz'])
        quat = tuple(target['quat_xyzw'])
        ik_xyz = stages.ik_target_xyz(desired, planner.bias_comp_mm)
        client = planner.service(GetPositionIK, '/compute_ik')
        code, values = planner.compute_ik(client, ik_xyz, quat, measured)
        if code != 1:
            raise RuntimeError(f"IK failed for {target['id']} (MoveIt code {code})")
        response = planner.plan_joint_goal(values, f"benchmark_{target['id']}")
        trajectory = response.planned_trajectory.joint_trajectory
        planner.plan = karis.StoredPlan(
            object_id=target['id'], xyz=desired, approach_xyz=desired,
            made_at=time.monotonic(), trajectory=response.planned_trajectory,
            trajectory_start=response.trajectory_start,
            joint_names=tuple(trajectory.joint_names),
            chosen_backoff=0.0, chosen_height=0.0, chosen_side_offset=0.0,
            chosen_yaw_deg=float(target.get('yaw_deg', 0.0)),
            object_reference=None, wrist_quaternion=quat,
            ik_joints={j: float(values[j]) for j in planner.joints},
            ik_xyz=ik_xyz, benchmark=True, repeat=repeat)
        planner.publish_plan()
        planner.publish_markers()

    def run(self):
        targets = stages.load_targets(self.args.targets, self.args.arm, self.args.only)
        total = len(targets) * self.args.repeats
        print(f'\nBenchmark {self.args.run_label}: {len(targets)} {self.args.arm} targets '
              f'x {self.args.repeats} repeats = {total} target moves (+ home moves).')
        for repeat in range(1, self.args.repeats + 1):
            for index, target in enumerate(targets, 1):
                print(f"\n=== [{repeat}/{self.args.repeats}] {index}/{len(targets)} "
                      f"{target['id']}: xyz=({target['xyz'][0]:+.4f}, {target['xyz'][1]:+.4f}, "
                      f"{target['xyz'][2]:+.4f}) yaw={target.get('yaw_deg', 0):+.1f}deg ===")
                if not target.get('executed_before', True):
                    print('WARNING: this target has NEVER been executed. Check clearances in RViz.')
                if not self.go_home():
                    return self.finish(quit_early=True)
                try:
                    self.plan_target(target, repeat)
                except RuntimeError as exc:
                    print(f"PLAN FAILED for {target['id']}: {exc}")
                    self.counts['failed'] += 1
                    continue
                answer = self.auto_or_ask(f"Move to {target['id']}? Review RViz first",
                                          self.planner.plan.trajectory)
                if answer == 'quit':
                    self.planner.plan = None
                    return self.finish(quit_early=True)
                if answer == 'skip':
                    self.planner.plan = None
                    self.counts['skipped'] += 1
                    continue
                try:
                    ok = self.planner.execute()
                except RuntimeError as exc:
                    print(f'EXECUTION NOT COMPLETED: {exc}')
                    if 'timeout' in str(exc):
                        print('Action outcome unknown; stopping the benchmark.')
                        return self.finish(quit_early=True)
                    ok = False
                self.counts['executed' if ok else 'failed'] += 1
        if self.args.home_at_end:
            self.go_home()
        return self.finish()

    def finish(self, quit_early=False):
        print(f"\nBenchmark {'stopped' if quit_early else 'finished'}: "
              f"{self.counts['executed']} executed, {self.counts['skipped']} skipped, "
              f"{self.counts['failed']} failed/aborted"
              f"{f', {self.auto_moves} moves auto-executed' if self.args.auto_execute else ''}.")
        if self.planner.stage_recorder is not None:
            print('Analyse with:\n  python3 /workspace/scripts/karis_error_report.py '
                  f'{self.planner.stage_recorder.csv_path}')
        return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--arm', choices=('left', 'right'), required=True)
    parser.add_argument('--targets', default=str(Path(__file__).resolve().with_name(
                        'karis_benchmark_targets.json')))
    parser.add_argument('--only', default=None,
                        help='Comma-separated target ids to run (default all for the arm)')
    parser.add_argument('--repeats', type=int, default=2, help='Passes over the targets (1..5)')
    parser.add_argument('--srdf', default=default_srdf(), help='SRDF with 2_arm_ready')
    parser.add_argument('--velocity-scaling', type=float, default=1.0)
    parser.add_argument('--acceleration-scaling', type=float, default=1.0)
    parser.add_argument('--ik-timeout', type=float, default=1.5)
    parser.add_argument('--max-plan-age', type=float, default=90.0)
    parser.add_argument('--max-start-error', type=float, default=0.06)
    parser.add_argument('--home-at-end', action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument('--auto-execute', action='store_true',
                        help='Move without typing when the plan is a short direct joint path; '
                             'other plans still ask. Someone must stand at the robot.')
    parser.add_argument('--auto-max-detour', type=float, default=0.10,
                        help='rad a joint may leave its start/goal range (auto only)')
    parser.add_argument('--auto-max-travel', type=float, default=3.0,
                        help='rad one joint may travel start->goal to auto-execute '
                             '(home moves turn wrist_roll ~1.7 rad)')
    parser.add_argument('--auto-max-duration', type=float, default=15.0,
                        help='s a plan may last to auto-execute')
    parser.add_argument('--auto-delay', type=float, default=3.0,
                        help='s between showing the plan and moving (auto only)')
    karis.add_motion_error_arguments(parser)
    args = parser.parse_args()
    karis.validate_motion_error_arguments(parser, args)
    if args.run_label == 'karis':
        parser.error('Give every benchmark round its own --run-label, e.g. r0_baseline')
    if not 1 <= args.repeats <= 5:
        parser.error('--repeats must be 1..5')
    for name in ('velocity_scaling', 'acceleration_scaling'):
        value = getattr(args, name)
        if not math.isfinite(value) or not 0.0 < value <= 1.0:
            parser.error(f'--{name.replace("_", "-")} must be in (0,1]')
    if not args.srdf:
        parser.error('SRDF not found; pass --srdf /workspace/src/g1_moveit_config/config/g1.srdf')
    try:
        stages.load_targets(args.targets, args.arm, args.only)
    except (OSError, ValueError) as exc:
        parser.error(str(exc))
    for name, low, high in (('auto_max_detour', 0.0, 0.3), ('auto_max_travel', 0.1, 3.5),
                            ('auto_max_duration', 1.0, 30.0),
                            ('auto_delay', 1.0, 10.0)):
        value = getattr(args, name)
        if not math.isfinite(value) or not low <= value <= high:
            parser.error(f'--{name.replace("_", "-")} must be in [{low}, {high}]')
    karis.print_motion_error_configuration(args)
    if args.auto_execute:
        print('AUTO-EXECUTE: direct plans move without typing '
              f'(detour <= {args.auto_max_detour:.2f} rad, <= {args.auto_max_duration:.0f} s, '
              f'{args.auto_delay:.0f} s delay). Other plans still ask.')
        try:
            confirm = input('Someone at the robot with the physical stop? Type auto to continue: ')
        except EOFError:
            confirm = ''
        if confirm.strip().lower() != 'auto':
            print('Not confirmed; stopping.')
            return 1
    else:
        print('Every motion (home and target) needs a typed execute. Keep the physical stop ready.')

    benchmark = None
    try:
        benchmark = Benchmark(args)
        return benchmark.run()
    except (RuntimeError, ValueError) as exc:
        print(f'ERROR: {exc}', file=sys.stderr)
        return 2
    except KeyboardInterrupt:
        print('\nInterrupted. Use the physical stop if the arm is still moving.')
        return 130
    finally:
        if benchmark is not None:
            benchmark.planner.close()
        elif rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
