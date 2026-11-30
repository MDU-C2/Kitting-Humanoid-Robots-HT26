#!/usr/bin/env python3
"""Read-only MoveIt IK diagnostic for the Unitree G1."""

import argparse
import math
import sys
import time

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time

from geometry_msgs.msg import PoseStamped
from moveit_msgs.srv import GetPositionIK
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformListener


JOINT_NAMES = (
    "shoulder_pitch",
    "shoulder_roll",
    "shoulder_yaw",
    "elbow",
    "wrist_roll",
    "wrist_pitch",
    "wrist_yaw",
)


def wait_for_future(node, future, timeout):
    rclpy.spin_until_future_complete(
        node, future, timeout_sec=timeout
    )
    return future.result() if future.done() else None


def run_ik(node, client, joints, label, xyz, quat, arm):
    request = GetPositionIK.Request()
    ik = request.ik_request

    ik.group_name = f"{arm}_arm"
    ik.ik_link_name = f"{arm}_wrist_yaw_link"
    ik.robot_state.joint_state = joints
    ik.robot_state.is_diff = True
    ik.avoid_collisions = True

    ik.pose_stamped = PoseStamped()
    ik.pose_stamped.header.frame_id = "pelvis"
    ik.pose_stamped.header.stamp = Time().to_msg()

    position = ik.pose_stamped.pose.position
    position.x, position.y, position.z = xyz

    orientation = ik.pose_stamped.pose.orientation
    orientation.x, orientation.y, orientation.z, orientation.w = quat

    ik.timeout = Duration(seconds=3.0).to_msg()

    future = client.call_async(request)
    response = wait_for_future(node, future, 9.0)

    if response is None:
        print(f"{label}: SERVICE TIMEOUT")
        return

    code = int(response.error_code.val)

    print(f"\n{label}")
    print(f"  IK error code: {code}")

    if code != 1:
        print("  NO VALID COLLISION-CHECKED IK SOLUTION")
        return

    print("  SUCCESS")

    solution = dict(
        zip(
            response.solution.joint_state.name,
            response.solution.joint_state.position,
        )
    )

    for joint in JOINT_NAMES:
        name = f"{arm}_{joint}_joint"

        if name in solution:
            print(f"  {name}: {solution[name]:+.4f} rad")


def main():
    parser = argparse.ArgumentParser(
        description="Read-only G1 MoveIt IK diagnostic"
    )

    parser.add_argument(
        "--arm", choices=["left", "right"], default="left"
    )
    parser.add_argument("--x", type=float, default=0.534)
    parser.add_argument("--y", type=float, default=0.181)
    parser.add_argument("--z", type=float, default=-0.019)
    parser.add_argument(
        "--approach-height", type=float, default=0.15
    )

    args = parser.parse_args()

    values = (args.x, args.y, args.z, args.approach_height)

    if not all(math.isfinite(v) for v in values):
        parser.error("Coordinates must be finite")

    if not 0 < args.approach_height <= 0.4:
        parser.error("Approach height must be between 0 and 0.4 m")

    rclpy.init()
    node = Node("karis_moveit_ik_probe")

    try:
        samples = []

        node.create_subscription(
            JointState,
            "/joint_states",
            samples.append,
            10,
        )

        deadline = time.monotonic() + 8.0

        while not samples and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)

        if not samples:
            print("ERROR: No /joint_states received")
            return 2

        joints = samples[-1]

        if len(joints.name) != len(joints.position):
            print("ERROR: Invalid joint-state message")
            return 2

        expected = [
            f"{args.arm}_{name}_joint"
            for name in JOINT_NAMES
        ]

        if any(name not in joints.name for name in expected):
            print("ERROR: Missing arm joints")
            return 2

        buffer = Buffer()
        listener = TransformListener(
            buffer, node, spin_thread=False
        )

        wrist_link = f"{args.arm}_wrist_yaw_link"
        transform = None

        deadline = time.monotonic() + 8.0

        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.15)

            if buffer.can_transform(
                "pelvis",
                wrist_link,
                Time(),
                timeout=Duration(seconds=0),
            ):
                transform = buffer.lookup_transform(
                    "pelvis",
                    wrist_link,
                    Time(),
                )
                break

        if transform is None:
            print("ERROR: Wrist TF unavailable")
            return 2

        t = transform.transform.translation
        r = transform.transform.rotation

        current_xyz = (t.x, t.y, t.z)
        current_quat = (r.x, r.y, r.z, r.w)

        approach_xyz = (
            args.x,
            args.y,
            args.z + args.approach_height,
        )

        print("\n=== G1 MOVEIT IK DIAGNOSTIC ===")
        print("Arm:", args.arm)
        print("Current wrist XYZ:", current_xyz)
        print("Current wrist quaternion:", current_quat)
        print("Object XYZ:", (args.x, args.y, args.z))
        print("Approach XYZ:", approach_xyz)

        print("\nExecution: DISABLED")
        print("Collision checking: ENABLED")
        print("Note: Only modeled obstacles are checked.")

        client = node.create_client(
            GetPositionIK, "/compute_ik"
        )

        if not client.wait_for_service(timeout_sec=8.0):
            print("ERROR: /compute_ik unavailable")
            return 2

        run_ik(
            node,
            client,
            joints,
            "TEST 1: CURRENT WRIST",
            current_xyz,
            current_quat,
            args.arm,
        )

        run_ik(
            node,
            client,
            joints,
            "TEST 2: OBJECT APPROACH",
            approach_xyz,
            current_quat,
            args.arm,
        )

        print("\nDiagnostic complete. No movement requested.")
        return 0

    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
