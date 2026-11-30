#!/usr/bin/env python3
"""Read-only joint-state/collision diagnostic and PLAN-ONLY MoveIt joint-space probe.

Run inside the G1 ROS 2 Humble container with its configured CycloneDDS environment.
This script does NOT start the XR controller and NEVER requests trajectory execution.
The trial motion is constrained to <= 3 degrees in one arm joint, and is NOT a
validated physical safe-start trajectory.
"""
import argparse
import math
import sys
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint
from moveit_msgs.srv import GetStateValidity

ARM_JOINTS = {
    side: [f"{side}_{part}_joint" for part in (
        "shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow",
        "wrist_roll", "wrist_pitch", "wrist_yaw")]
    for side in ("left", "right")
}


def await_future(node, fut, timeout):
    rclpy.spin_until_future_complete(node, fut, timeout_sec=timeout)
    if not fut.done():
        return None
    return fut.result()


def main():
    ap = argparse.ArgumentParser(description="G1 MoveIt validation and joint-space planning test (NO EXECUTION)")
    ap.add_argument("--arm", choices=("left", "right"), default="left")
    ap.add_argument("--joint", default="", help="Full joint name (default: <arm>_shoulder_pitch_joint)")
    ap.add_argument("--delta-deg", type=float, default=2.0,
                    help="Small signed offset in degrees (maximum absolute 3 degrees)")
    ap.add_argument("--planning-time", type=float, default=8.0)
    args = ap.parse_args()
    if not math.isfinite(args.delta_deg) or abs(args.delta_deg) > 3.0 or args.delta_deg == 0:
        ap.error("--delta-deg must be nonzero and within [-3,3]")
    if not 1.0 <= args.planning_time <= 30.0:
        ap.error("--planning-time must be between 1 and 30 seconds")
    joints = ARM_JOINTS[args.arm]
    joint = args.joint or f"{args.arm}_shoulder_pitch_joint"
    if joint not in joints:
        ap.error("--joint must be one of: " + ", ".join(joints))

    rclpy.init()
    node = Node("karis_moveit_plan_probe")
    try:
        got = []
        node.create_subscription(JointState, "/joint_states", got.append, 10)
        deadline = time.monotonic() + 8.0
        while not got and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
        if not got:
            print("FAIL: /joint_states not received within 8 seconds")
            return 2
        state = got[-1]
        if len(state.name) != len(state.position):
            print("FAIL: joint state name/position lengths differ")
            return 2
        q = dict(zip(state.name, state.position))
        absent = [name for name in joints if name not in q]
        if absent:
            print("FAIL: missing arm joints:", ", ".join(absent))
            return 2
        if any(not math.isfinite(q[name]) for name in joints):
            print("FAIL: non-finite arm joint angles")
            return 2
        print("Received measured arm joints:")
        for name in joints:
            print(f"  {name}: {q[name]:+.5f} rad")
        hand_names = [n for n in q if n.startswith(("left_", "right_")) and any(
            x in n for x in ("thumb", "index", "middle", "ring", "little"))]
        if not hand_names:
            print("WARNING: no Inspire finger joint states in /joint_states; full-hand collision validation incomplete.")

        service = node.create_client(GetStateValidity, "/check_state_validity")
        if not service.wait_for_service(timeout_sec=5.0):
            print("FAIL: /check_state_validity unavailable. Is move_group running?")
            return 2
        req = GetStateValidity.Request()
        req.group_name = args.arm + "_arm"
        req.robot_state.joint_state = state
        req.robot_state.is_diff = True  # Keep unspecified joints from MoveIt's current robot state
        try:
            response = await_future(node, service.call_async(req), 10.0)
        except Exception as exc:
            print("FAIL: state validity service raised:", exc)
            return 2
        if response is None:
            print("FAIL: state validity service timed out")
            return 2
        print("Current measured state valid for", req.group_name, ":", response.valid)
        for contact in list(response.contacts)[:15]:
            print("  collision:", contact.contact_body_1, "<->", contact.contact_body_2)
        if not response.valid:
            print("STOP: current state invalid; not attempting joint-space planning.")
            return 3
        print("NOTE: Validity only covers objects presently represented in MoveIt's planning scene.")

        client = ActionClient(node, MoveGroup, "/move_action")
        if not client.wait_for_server(timeout_sec=10.0):
            print("FAIL: /move_action has no reachable server")
            return 2

        goal = MoveGroup.Goal()
        request = goal.request
        request.group_name = args.arm + "_arm"
        request.num_planning_attempts = 3
        request.allowed_planning_time = args.planning_time
        request.max_velocity_scaling_factor = 0.1
        request.max_acceleration_scaling_factor = 0.1
        request.start_state.is_diff = True
        request.workspace_parameters.header.frame_id = "pelvis"
        constraint = Constraints()
        delta_rad = math.radians(args.delta_deg)
        for name in joints:
            item = JointConstraint()
            item.joint_name = name
            item.position = float(q[name]) + (delta_rad if name == joint else 0.0)
            item.tolerance_above = 0.01
            item.tolerance_below = 0.01
            item.weight = 1.0
            constraint.joint_constraints.append(item)
        request.goal_constraints = [constraint]
        goal.planning_options.plan_only = True
        goal.planning_options.replan = False
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True
        print(f"Sending PLAN-ONLY request: {joint} {args.delta_deg:+.2f} deg; execution=False")
        handle = await_future(node, client.send_goal_async(goal), 10.0)
        if handle is None or not handle.accepted:
            print("FAIL: MoveGroup goal rejected or timed out")
            return 2
        result = await_future(node, handle.get_result_async(), args.planning_time + 20.0)
        if result is None:
            print("FAIL: MoveGroup result timed out; no execution was requested")
            return 2
        moveit_result = result.result
        code = moveit_result.error_code.val
        traj = moveit_result.planned_trajectory.joint_trajectory
        print(f"MoveIt error_code={code} (1=SUCCESS)")
        print(f"Planning time reported: {moveit_result.planning_time:.3f} s")
        print(f"Planned joint trajectory: {len(traj.points)} points; {len(traj.joint_names)} joints")
        if traj.points:
            duration = traj.points[-1].time_from_start
            print(f"Last waypoint time: {duration.sec + duration.nanosec*1e-9:.3f} s")
        print("PHYSICAL EXECUTION: NOT REQUESTED")
        if code == 1:
            print("PASS: basic joint-space planning works; object-target failure can be isolated to IK/pose/collision constraints.")
            return 0
        print("FAIL: even a near-current joint-space goal could not be planned; inspect move_group log and goal validity.")
        return 4
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
