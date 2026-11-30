#!/usr/bin/env python3
"""Plan (never execute) a fixed G1 right-arm IK solution and show it in RViz.

Diagnostic goal only. Does not assert clearance around an unmodeled table or hands.
"""
import sys
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rcl_interfaces.srv import GetParameters
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, DisplayTrajectory, JointConstraint

# Collision-checked IK solution from the user's right-arm 'palm down' test
# at wrist pelvis XYZ=(0.2500, -0.1224, 0.0953), quat=(-.7071,0,0,.7071).
JOINT_GOAL = {
    "right_shoulder_pitch_joint": -0.7037,
    "right_shoulder_roll_joint": -0.5653,
    "right_shoulder_yaw_joint": 1.2301,
    "right_elbow_joint": 0.2295,
    "right_wrist_roll_joint": -0.1800,
    "right_wrist_pitch_joint": 0.8370,
    "right_wrist_yaw_joint": -0.5898,
}


def wait_future(node, future, secs):
    rclpy.spin_until_future_complete(node, future, timeout_sec=secs)
    if not future.done():
        raise TimeoutError(f"Timed out after {secs} s")
    result = future.result()
    if result is None:
        raise RuntimeError(f"ROS future returned no result: {future.exception()}")
    return result


def main():
    rclpy.init()
    node = Node("karis_rviz_plan_only_probe")
    try:
        # A redundant safety guard in addition to planning_options.plan_only.
        cli = node.create_client(GetParameters, "/move_group/get_parameters")
        if not cli.wait_for_service(timeout_sec=8):
            raise RuntimeError("/move_group/get_parameters unavailable")
        req = GetParameters.Request()
        req.names = ["allow_trajectory_execution"]
        response = wait_future(node, cli.call_async(req), 8)
        if len(response.values) != 1 or response.values[0].type != 1:
            raise RuntimeError("Cannot verify allow_trajectory_execution is Boolean")
        if response.values[0].bool_value:
            raise RuntimeError("ABORTED: MoveIt execution is enabled. Start planning-only MoveIt first")
        print("Verified /move_group allow_trajectory_execution=False", flush=True)

        action = ActionClient(node, MoveGroup, "/move_action")
        if not action.wait_for_server(timeout_sec=8):
            raise RuntimeError("/move_action unavailable")

        goal = MoveGroup.Goal()
        goal.request.group_name = "right_arm"
        goal.request.num_planning_attempts = 5
        goal.request.allowed_planning_time = 15.0
        goal.request.max_velocity_scaling_factor = 0.1
        goal.request.max_acceleration_scaling_factor = 0.1
        goal.request.start_state.is_diff = True  # Ask MoveIt to use current state

        constraints = Constraints()
        constraints.name = "diagnostic_palm_down_right_arm_ik"
        for joint_name, position in JOINT_GOAL.items():
            c = JointConstraint()
            c.joint_name = joint_name
            c.position = position
            c.tolerance_above = 0.01
            c.tolerance_below = 0.01
            c.weight = 1.0
            constraints.joint_constraints.append(c)
        goal.request.goal_constraints = [constraints]
        goal.planning_options.plan_only = True
        goal.planning_options.replan = False
        goal.planning_options.look_around = False
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True

        print("Planning ONLY: measured current configuration -> fixed right-arm IK solution")
        print("Target was computed for wrist XYZ=(0.2500,-0.1224,0.0953), palm-down candidate")
        print("There is NO modelled table clearance guarantee. NO motor commands will be sent.")
        handle = wait_future(node, action.send_goal_async(goal), 10)
        if not handle.accepted:
            raise RuntimeError("MoveGroup rejected the goal")
        wrapped = wait_future(node, handle.get_result_async(), 40)
        result = wrapped.result
        print(f"MoveIt error_code={result.error_code.val} (1=SUCCESS); planning_time={result.planning_time:.3f}s")
        pts = result.planned_trajectory.joint_trajectory.points
        if result.error_code.val != 1 or not pts:
            print("No successful trajectory to visualize. Inspect MoveIt logs/RViz planning scene.")
            return 2
        print(f"Planned trajectory: {len(pts)} waypoints; joints={result.planned_trajectory.joint_trajectory.joint_names}")

        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        publisher = node.create_publisher(DisplayTrajectory, "/display_planned_path", qos)
        display = DisplayTrajectory()
        display.trajectory_start = result.trajectory_start
        display.trajectory.append(result.planned_trajectory)
        print("Publishing /display_planned_path for RViz (ghost only).")
        deadline = time.monotonic() + 6.0
        while time.monotonic() < deadline:
            publisher.publish(display)
            rclpy.spin_once(node, timeout_sec=0.2)
        print("Finished. Trajectory was NOT executed.")
        return 0
    except (TimeoutError, RuntimeError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
