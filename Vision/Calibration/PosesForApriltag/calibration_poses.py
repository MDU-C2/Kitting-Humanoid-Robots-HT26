#!/usr/bin/env python3
"""Supervised fixed-wrist-pose motion for AprilTag calibration."""

import argparse
import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import karis_motion_stages as stages


def ask(prompt):
    while True:
        try:
            answer = input(
                f'{prompt} [execute / skip / quit]: '
            ).strip().lower()
        except EOFError:
            return 'quit'

        if answer in ('execute', 'skip', 'quit'):
            return answer

        print('Type execute, skip or quit.')


def load_targets(path, arm, only):
    targets = stages.load_targets(path, arm)

    for t in targets:
        ident = t['id']

        if not isinstance(ident, str) or not ident.isascii() or not ident.isdecimal() or str(int(ident)) != ident or not 1 <= int(ident) <= 2147483647:
            raise ValueError(
                'Pose IDs must be positive canonical integer strings.'
            )

    if only:
        wanted = {s.strip() for s in only.split(',') if s.strip()}

        if not wanted or wanted - {t['id'] for t in targets}:
            raise ValueError('Unknown or empty --only selection')

        targets = [t for t in targets if t['id'] in wanted]

    if not targets:
        raise ValueError(f'No configured targets for {arm} arm')

    return targets


def recording_pause(ident):
    print(f'Pose {ident}: execution succeeded. Confirm stationary arm and visible tag.')
    print(f'Record measurements using pose_id {ident}, then disable recording.')

    while True:
        answer = input(
            'Press ENTER after recording, or type quit: '
        ).strip().lower()

        if answer == '':
            return True

        if answer == 'quit':
            return False


class CalibrationMotion:

    def __init__(self, args):
        import karis_object_review_execute as karis
        from moveit_msgs.srv import GetPositionIK

        self.karis = karis
        self.ik_service = GetPositionIK
        self.args = args

        self.planner = karis.ObjectPlanner(
            arm=args.arm,
            height=0.10,
            wrist_backoff=0.20,
            side_offset=0.0,
            max_plan_age=90.0,
            max_start_error=0.06,
            velocity_scaling=args.velocity_scaling,
            acceleration_scaling=args.acceleration_scaling,
            max_ik_trials=1,
            ik_timeout=1.5,
            goal_log='/dev/null',
            max_step_attempts=1,
            require_objects=False,
            stage_log=None,
            bias_comp_mm=(0., 0., 0.)
        )

    def store_plan(self, ident, xyz, quat, trajectory, start, values=None):

        self.planner.plan = self.karis.StoredPlan(
            object_id=ident,
            xyz=xyz,
            approach_xyz=xyz,
            made_at=time.monotonic(),
            trajectory=trajectory,
            trajectory_start=start,
            joint_names=tuple(
                trajectory.joint_trajectory.joint_names
            ),
            chosen_backoff=0.,
            chosen_height=0.,
            chosen_side_offset=0.,
            chosen_yaw_deg=0.,
            object_reference=None,
            wrist_quaternion=quat,
            ik_joints=values,
            ik_xyz=xyz,
            benchmark=True
        )

        self.planner.publish_plan()

    def plan_target(self, target):
        p = self.planner
        p.plan = None

        measured = p.measured_state()

        xyz = tuple(target['xyz'])
        quat = tuple(target['quat_xyzw'])

        client = p.service(
            self.ik_service,
            '/compute_ik'
        )

        code, values = p.compute_ik(
            client,
            xyz,
            quat,
            measured
        )

        if code != 1:
            raise RuntimeError(
                f'IK failed (MoveIt code {code})'
            )

        result = p.plan_joint_goal(
            values,
            f"calibration_{target['id']}"
        )

        self.store_plan(
            target['id'],
            xyz,
            quat,
            result.planned_trajectory,
            result.trajectory_start,
            {j: float(values[j]) for j in p.joints}
        )

        p.publish_markers()

    def approve(self, prompt):
        answer = ask(prompt + ' — review RViz first')

        if answer != 'execute':
            self.planner.plan = None
            return answer

        if self.args.plan_only:
            print('PLAN ONLY: no execution requested.')
            self.planner.plan = None
            return 'skip'

        if not self.planner.execute():
            raise RuntimeError(
                'Execution unsuccessful; sequence stopped.'
            )

        return 'execute'

    def run(self, targets):

        for target in targets:

            ident = target['id']

            print(
                f"\nPose {ident}: {target.get('label', '')} | "
                f"XYZ={target['xyz']} | "
                f"quaternion={target['quat_xyzw']}"
            )

            print('Confirm recording is disabled before any movement.')

            if not target.get('executed_before', False):
                print(
                    'WARNING: target not marked as previously executed.'
                )

            try:
                self.plan_target(target)

            except RuntimeError as exc:
                self.planner.plan = None

                print(
                    f'Planning failed for pose {ident}: {exc}. '
                    'Stopping sequence.'
                )

                return 2

            answer = self.approve(
                f'Move to calibration pose {ident}?'
            )

            if answer == 'quit':
                return 0

            if answer == 'skip':
                continue

            if not recording_pause(ident):
                return 0

        return 0


def main():

    parser = argparse.ArgumentParser(description=__doc__)

    parser.add_argument(
        '--arm',
        choices=('left', 'right'),
        required=True
    )

    parser.add_argument(
        '--targets',
        default=str(
            Path(__file__).resolve().with_name(
                'calibration_targets.json'
            )
        )
    )

    parser.add_argument(
        '--only',
        help='Comma-separated pose IDs, in file order'
    )

    parser.add_argument(
        '--velocity-scaling',
        type=float,
        default=0.1
    )

    parser.add_argument(
        '--acceleration-scaling',
        type=float,
        default=0.1
    )

    parser.add_argument(
        '--plan-only',
        action='store_true',
        help='Never send an execution goal'
    )

    parser.add_argument(
        '--validate-only',
        action='store_true',
        help='Validate JSON without ROS'
    )

    args = parser.parse_args()

    for value in (
        args.velocity_scaling,
        args.acceleration_scaling
    ):
        if not math.isfinite(value) or not 0 < value <= 1:
            parser.error('Scaling factors must be in (0,1]')

    try:
        targets = load_targets(
            args.targets,
            args.arm,
            args.only
        )

    except (OSError, ValueError, TypeError, KeyError) as exc:
        parser.error(str(exc))

    print(
        f'Validated {len(targets)} targets for {args.arm}: '
        f'{[t["id"] for t in targets]}'
    )

    if args.validate_only:
        return 0

    import rclpy

    motion = None

    try:
        print(
            'Keep the physical stop ready; clear the workspace '
            'and disable competing arm controllers.'
        )

        motion = CalibrationMotion(args)

        return motion.run(targets)

    except (KeyboardInterrupt, EOFError):
        print(
            '\nInterrupted. Use physical stop if motion has not stopped.'
        )
        return 130

    except (RuntimeError, ValueError, OSError) as exc:
        print(
            f'ABORT: {exc}. Verify robot is stopped; '
            'do not assume cancellation.',
            file=sys.stderr
        )
        return 2

    finally:
        if motion is not None:
            motion.planner.close()

        elif rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
