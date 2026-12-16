#!/usr/bin/env python3
"""Adaptive KARIS object ID -> MoveIt plan -> RViz review -> explicit execution.

Designed for the existing G1/ROS 2 Humble container and ROS graph.
  - 'list' discovers KARIS objects.
  - Enter OBJECT_ID directly (or 'plan OBJECT_ID') to plan a wrist pre-grasp.
  - ONLY successful, confirmed MoveIt executions with fresh final wrist TF log object, desired wrist, actual wrist and pose errors to CSV + bullseye SVG.
  - 'execute' is the one explicit physical-approval command for THE SAME stored trajectory (no second typed confirmation).
  - 'discard' forgets the plan without writing a log; 'quit' exits.
  - 'pick OBJECT_ID' previews the grasp approach in RViz; 'execute_pick' runs
    the approved approach, pre-grip, grip, then lifts the held object 10 cm.
  - 'list' works again after pickup so the operator can select a fresh hole ID.
    'place HOLE_ID' previews a single collision-checked MoveIt joint-space
    trajectory directly to the release wrist pose (default --place-strategy direct).
    The optional --place-strategy staged retains the two-stage above-hole
    transfer and freshly replanned Cartesian vertical descent.
    The estimated held-object center is 1 cm ABOVE the detected hole center.
  - 'execute_place' executes the reviewed placement trajectory, checks arrival,
    then opens the hand using the SRDF hand_home pose.
  - 'pick OBJECT_ID' followed by 'execute_pp' runs one supervised automatic
    ratblock_chamfer cycle: pick, grip, lift, find its unique centre-mode
    ratblock_chamfer_hole, plan direct place, release. It will not guess a hole
    if none or multiple fresh matching detections are present. The complete
    place path is planned only AFTER pickup, so it is not reviewed beforehand.
  - Cartesian lift and optional staged descent use separate configurable
    speed/acceleration scalings (not clamped by the overall MoveIt scalings).
  - Pick/place can be independently approved, or combined via execute_pp.
    Hole positions are read dynamically from KARIS, not fixed tray coordinates.
  - Defaults: 100% MoveIt velocity/acceleration scaling; arm-specific accuracy
    logs and calibrated wrist offsets; one IK candidate; left hand -Y down
    and left execution available via explicit execute.
  - The approach goes through a CHECKPOINT (default 10 cm above the grasp wrist pose,
    --approach-checkpoint-height), then descends straight onto the object. Planning
    verifies the straight descent AND the lift back, so the post-grip lift follows
    a path already known to be feasible.
  - Hand yaw is LIMITED (--max-hand-yaw, default 20 deg) or can be fixed
    (--fixed-hand-yaw). Large wrist yaw rotations leave the wrist near a joint
    limit, which made the straight-up Cartesian lift after the grip fail
    (fraction < 1.0). Keeping the hand yaw in a comfortable range avoids that,
    at the cost of the hand not being fully aligned with strongly rotated
    objects.

No G1 controller is started here. No execution is requested by object/hole selection, 'plan', 'pick' or 'place'.
Right wrist +Y points downward; with mirrored Inspire FTP left-hand mounting,
left wrist -Y points downward instead. Review the real palm in RViz first.
The planner searches feasible wrist-backoff, clearance and modest yaw alternatives
when collision-checked IK fails and --max-ik-trials > 1. The arm-specific
preferred backoff is an empirical wrist offset, not a palm/fingertip TCP. The signed pelvis-Y
side offset is fixed for each planning run (not automatically searched). Automatic IK
search does NOT establish that the hand is aligned for a grasp. The table and
objects may not be in the MoveIt collision scene. Kitting mode does NOT add tray or carried-object collision geometry.
The saved grasp-to-wrist transform is approximate, so 1 cm object-center
clearance does NOT guarantee 1 cm physical clearance of the object's bottom.
Physical placement requires verified object dimensions, tray geometry,
release clearance, and direct supervision.
"""

import argparse
import copy
import csv
import json
import uuid
from datetime import datetime, timezone
from pathlib import Path
from xml.sax.saxutils import escape
import xml.etree.ElementTree as ET
import math
import pickle
import os
import signal
import subprocess
import sys
import threading
import time
from dataclasses import dataclass
from statistics import median, mean

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Pose, PoseStamped
from rcl_interfaces.srv import GetParameters
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (Constraints, DisplayTrajectory, JointConstraint,
                             RobotTrajectory)
from moveit_msgs.srv import (GetCartesianPath, GetPositionFK, GetPositionIK,
                             GetStateValidity)
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosidl_runtime_py.utilities import get_message
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint
from tf2_ros import Buffer, TransformListener
from rclpy.time import Time
from visualization_msgs.msg import Marker

import karis_ik_margin as ik_margin
import karis_reach
import karis_inhand
import karis_tag

# KARIS_IK_MARGIN_V1: if the first IK solution is <0.10 rad from a joint limit
# (or IK fails from the current state), try KARIS_IK_MARGIN_SEEDS extra seeds
# (default 12, 0 = original single call) for the SAME wrist pose and keep a
# solution with room to move (see karis_ik_margin.py).
def _ik_margin_seeds():
    text = os.environ.get('KARIS_IK_MARGIN_SEEDS', '12')
    value = int(text)
    if not 0 <= value <= 40:
        raise SystemExit(f'KARIS_IK_MARGIN_SEEDS must be 0..40, got {text}')
    return value


IK_MARGIN_SEEDS = _ik_margin_seeds()


# G1_PRECISE_PLACE_V1: object and place goals use a tight joint tolerance
# around the IK solution. 0.01 rad gave ~2.9 mm wrist error from planning
# alone; 0.001 brought it to ~0.3 mm (benchmark r1). Named poses keep 0.01.
# KARIS_GOAL_JOINT_TOLERANCE overrides it (0.0005..0.05 rad).
def _goal_joint_tolerance():
    text = os.environ.get('KARIS_GOAL_JOINT_TOLERANCE', '0.001')
    value = float(text)
    if not math.isfinite(value) or not 0.0005 <= value <= 0.05:
        raise SystemExit(f'KARIS_GOAL_JOINT_TOLERANCE must be 0.0005..0.05 rad, got {text}')
    return value


GOAL_JOINT_TOLERANCE_RAD = _goal_joint_tolerance()
IK_URDF_NAME = 'g1_29dof_with_inspire_hand_ftp.urdf'


def arm_urdf_path():
    try:
        from ament_index_python.packages import get_package_share_directory
        path = os.path.join(get_package_share_directory('g1_description'), 'urdf', IK_URDF_NAME)
        if os.path.isfile(path):
            return path
    except Exception:  # noqa: BLE001 - fall back to the source tree
        pass
    path = os.path.join('/workspace/src/g1_description/urdf', IK_URDF_NAME)
    if os.path.isfile(path):
        return path
    raise RuntimeError(f'{IK_URDF_NAME} not found (needed for KARIS_IK_MARGIN_SEEDS)')

TOPIC = '/karis/object_poses_base'
ARM_PARTS = (
    'shoulder_pitch', 'shoulder_roll', 'shoulder_yaw', 'elbow',
    'wrist_roll', 'wrist_pitch', 'wrist_yaw'
)
# Inspire FTP palms are mounted with MIRRORED wrist-frame normals:
# the nominal palmar direction is +Y on the right, -Y on the left.
# Right wrist Rx(-90deg): +Y points down in pelvis.
# Left wrist Rx(+90deg): -Y points down in pelvis.
# Confirm the actual robot's hand attachment against RViz/its URDF;
# the hardware may use a customized robot description.
RIGHT_WRIST_Q = (-math.sqrt(0.5), 0.0, 0.0, math.sqrt(0.5))
LEFT_WRIST_Q = (+math.sqrt(0.5), 0.0, 0.0, math.sqrt(0.5))


def quat_to_rpy_deg(q):
    """Return ZYX (yaw-pitch-roll) Euler angles in degrees from (x, y, z, w)."""
    x, y, z, w = q
    n = math.sqrt(x*x + y*y + z*z + w*w)
    if not math.isfinite(n) or n < 1e-9:
        raise ValueError('Invalid object quaternion')
    x, y, z, w = x/n, y/n, z/n, w/n
    roll = math.atan2(2*(w*x + y*z), 1 - 2*(x*x + y*y))
    pitch = math.asin(max(-1.0, min(1.0, 2*(w*y - z*x))))
    yaw = math.atan2(2*(w*z + x*y), 1 - 2*(y*y + z*z))
    return tuple(math.degrees(v) for v in (roll, pitch, yaw))


class PlanningFailed(RuntimeError):
    """Raised ONLY when planning failed before any motion was sent."""


def quat_mul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw*bx + ax*bw + ay*bz - az*by,
            aw*by - ax*bz + ay*bw + az*bx,
            aw*bz + ax*by - ay*bx + az*bw,
            aw*bw - ax*bx - ay*by - az*bz)


def quat_from_rpy_deg(roll, pitch, yaw):
    r, p, y = (math.radians(v) / 2.0 for v in (roll, pitch, yaw))
    cr, sr, cp, sp, cy, sy = (math.cos(r), math.sin(r), math.cos(p),
                              math.sin(p), math.cos(y), math.sin(y))
    return (sr*cp*cy - cr*sp*sy, cr*sp*cy + sr*cp*sy,
            cr*cp*sy - sr*sp*cy, cr*cp*cy + sr*sp*sy)


def quat_to_matrix(q):
    x, y, z, w = q
    n = math.sqrt(x*x + y*y + z*z + w*w)
    x, y, z, w = x/n, y/n, z/n, w/n
    return ((1 - 2*(y*y + z*z), 2*(x*y - z*w), 2*(x*z + y*w)),
            (2*(x*y + z*w), 1 - 2*(x*x + z*z), 2*(y*z - x*w)),
            (2*(x*z - y*w), 2*(y*z + x*w), 1 - 2*(x*x + y*y)))


def mat_vec(m, v):
    return tuple(sum(m[i][j]*v[j] for j in range(3)) for i in range(3))


def mat_t_vec(m, v):
    return tuple(sum(m[j][i]*v[j] for j in range(3)) for i in range(3))


def fold_yaw_deg(yaw, period):
    """Fold yaw into [-period/2, period/2) for symmetric objects."""
    return (yaw + period/2.0) % period - period/2.0


def object_rpy_deg(obj):
    """Return object (roll, pitch, yaw), or None when orientation is unavailable."""
    if not bool(getattr(obj, 'has_orientation', False)):
        return None
    q = obj.pose.orientation
    quat = (float(q.x), float(q.y), float(q.z), float(q.w))
    if not all(math.isfinite(v) for v in quat):
        return None
    try:
        return quat_to_rpy_deg(quat)
    except ValueError:
        return None
# Arm-specific, operator-selected wrist offsets (pelvis frame, metres).
# X = object X - wrist_backoff; Y = object Y + side_offset;
# Z = object Z + height. This is a wrist-link pre-grasp, not palm TCP.
# One IK trial is the default so calibration values are not silently changed.
DEFAULT_PICK_OFFSETS_M = {
    'right': {'wrist_backoff': 0.245, 'side_offset': -0.032, 'height': 0.088},
    'left':  {'wrist_backoff': 0.233, 'side_offset': +0.0225, 'height': 0.085},
}


@dataclass
class StoredPlan:
    object_id: str
    xyz: tuple
    approach_xyz: tuple
    made_at: float
    trajectory: object
    trajectory_start: object
    joint_names: tuple
    chosen_backoff: float
    chosen_height: float
    chosen_side_offset: float
    chosen_yaw_deg: float
    object_reference: object
    wrist_quaternion: tuple
    # Optional checkpoint ABOVE the grasp wrist pose (None = direct approach).
    checkpoint_xyz: object = None
    checkpoint_quat: object = None
    descent_trajectory: object = None  # RViz preview of checkpoint -> grasp


@dataclass
class CarriedObject:
    object_id: str
    class_name: str
    pickup_xyz: tuple
    wrist_to_object_offset: tuple  # Grasp wrist XYZ minus picked object center, pelvis.
    wrist_quaternion: tuple
    status: str  # 'grasped', 'lifted', or 'placement_reached'
    # Object yaw at pickup, folded to its symmetry period (deg); None if unknown.
    pickup_object_yaw_deg: object = None
    # KARIS_REACH_V1: raw part long-axis yaw at pickup (deg, not folded).
    pickup_part_yaw_raw_deg: object = None
    # KARIS_INHAND_V1: full part orientation seen before the pick (x, y, z, w).
    pickup_part_quat: object = None


@dataclass
class PlannedPlacement:
    hole_id: str
    hole_xyz: tuple
    target_object_xyz: tuple
    target_wrist_xyz: tuple
    travel_xyz: tuple
    transfer_trajectory: object
    descent_trajectory: object
    made_at: float
    start_wrist_xyz: tuple
    wrist_quaternion: tuple
    # Object whose yaw the release wrist yaw was aligned to (re-checked on execute).
    align_id: object = None
    align_yaw_deg: object = None
    # KARIS_PLACE_JOINT_LOWER_V1: 'cartesian' or 'joint'; the live re-plan uses
    # the SAME method as the reviewed preview.
    lower_mode: str = 'cartesian'
    # The slot position the placement aimed at (the one read at READY when it was
    # remembered; the live one during planning is half hidden by the raised arm).
    aimed_hole_xyz: object = None


# Fine-tune of the part's release position (pelvis frame, m); also used by the
# reach check so it looks at the same spot.
# Correction added to every slot position (x forward, y left), plus a
# part that turns with the hand (PLACE_HAND_XY).
# 2026-12-08: y +0.009 -> -0.004 (two placements landed 1.0 and 1.5 cm too far
# left) -> -0.009 (the next one was still 0.5 cm too far left).
# With the 10 deg hand turn below: y -0.009 -> -0.002 (landed 7.5 mm too far
# right; -0.002 was confirmed), x 0.009 (5 mm too close) / 0.014 (5 mm too far).
# Both runs give the same ideal wrist position; these values reproduce it with
# KARIS_STEADY_PLACE_V1 (slot read before the pick, calibrated grip offset).
# 2026-12-08/09, offset turning with the hand: y +0.005 landed about right at
# tray yaw 0, 2 mm too far left at -5 deg, 1 mm too far left at +11.5 deg (no
# trend with the tray angle) -> +0.004. (-0.001 had been right before a restart
# of the robot and PCs on 2026-12-08; the cause of that shift is unknown.)
# 2026-12-11, far show pose with the measured grip: (0.013, 0.004) landed 20 mm
# too far right and 4 mm too close (several runs) -> (0.024, 0.021), then 2 mm
# more to the right.
# Then 2 mm right, 1 mm closer and 2 deg counter-clockwise more.
# Then 2 mm more to the right.
# 2026-12-11, 'noglare' show pose, tray -3.4 deg, hand at +18.5 deg: landed 5 mm too
# far and 10 mm too far left (user), and about 7 deg too far CCW (camera) ->
# (0.0142, 0.0071) and -3 deg. The 'far' pose had (0.0213, 0.0157) and +2 deg.
# Then 2 mm closer (the wrist feedback at the release pushed the part 2 mm out).
# 2026-12-11: turning the whole offset with the hand was wrong for other headings.
# Split in two, offset(h) = R(h) * PLACE_HAND_XY + PLACE_OFFSET_XY:
#  - hand part: cancels INHAND_BIAS_XY again (that bias came from the calibrated
#    grip, which holds the camera's error at the table, not the hand's);
#  - fixed pelvis part: the camera's error at the tray.
# The ideal offsets from three runs (hand +18.5 / +10.1 / +5.6 deg: (12.1, 11.6),
# (12.7, 8.1), (13.5, 5.4) mm) fit within 1 mm; turning it all missed by 3 mm.
# 0.0315 cancels INHAND_BIAS_XY; +3 mm: the opening fingers drag the part 3 mm
# forward, so lower it INTO the slot instead of 3 mm short of it.
PLACE_HAND_XY = (0.0345, 0.0)
# Hand at +11.5 deg: 2 mm too far left -> y 0.0022 to 0.0002.
# 2026-12-14: nearly always 5 mm too far from the robot (user) -> x -0.023.
# 2026-12-15: twice 2 mm too far (far edge up in the slot, user) -> x -0.025.
# 2026-12-15: then twice too close (edge, user) -> x -0.024.
PLACE_OFFSET_XY = (-0.0240, -0.0008)
# The part hung with its left end 3 mm too high (two placements, 2026-12-11): roll
# the hand about its forward axis, pivoting on the part (+ = left side up). 0 = off.
# 2026-12-11: with -3 deg still 2 mm; and the far long side 3-4 mm too high -> pitch.
PLACE_ROLL_DEG = -5.0
PLACE_PITCH_DEG = 0.0                  # + = fingers (far side) down; 6 and 3 made it worse
PLACE_PIVOT_UP_M = 0.088               # wrist above the part centre
# Added to the release heading when the grip angle was measured (+ = CCW from above).
INHAND_YAW_OFFSET_DEG = -1.0
# Grip angle the look usually measures (-15 to -21 deg on 2026-12-11).
INHAND_TYPICAL_GRIP_DEG = -20.0
STEADY_SLOT_LIMIT_M = 0.010
STEADY_GRIP_LIMIT_M = 0.015
STEADY_SLOT_MAX_AGE_S = 900.0
# Ratblock placement: extra hand turn (deg, counter-clockwise from above). The
# right hand left the part about 10 deg clockwise of the slot in every placement
# on 2026-12-08 although the wrist was within 1 deg. Not measured for the left.
PLACE_YAW_OFFSET_DEG = {'right': 10.0, 'left': 0.0}
# Sideways pick correction per degree of hand yaw (m/deg). 2026-12-08: the grip
# was 5 mm too far right at +15 deg and too far left at -24 deg, good at 0 deg.
PICK_SIDE_PER_DEG = {'right': 0.00033, 'left': 0.0}
# Beyond this yaw the correction stops growing (untested there).
PICK_YAW_CORRECTION_LIMIT_DEG = 45.0
# KARIS_INHAND_V1: show the held part to the camera after the lift.
# Hand turn about the forearm for 'show ROLL X Y Z' (plain 'show' uses
# SHOW_JOINTS). The RViz pose confirmed the palm is wrist +Y, so + turns it up
# toward the head camera; -110 was hardly reachable.
SHOW_ROLL_DEG = 110.0
# Where the held part is shown (pelvis, m), in the head camera's view. Lifting
# it straight up from the pick spot took it out of the picture; (0.40, -0.06,
# 0.10) brought the hand close to the table, and with -110 deg put the wrist in
# front of the chest (no IK). show ROLL X Y Z overrides it.
SHOW_PART_XYZ = (0.42, -0.13, 0.15)
SHOW_RETURN = False        # after a measurement, place straight from the show pose
# After the look: straight up this much, then turn directly to above the hole.
SHOW_LIFT_M = 0.13
SHOW_LIFT_MIN_M = 0.10     # less than this reachable -> back to the raised pose instead
# 2026-12-15: the pick lift already goes this much higher (one motion, no stop).
PICK_LIFT_INCLUDES_SHOW_RAISE = False  # True made a 3.3 rad show turn that hit the tray (2026-12-15)
PICK_EXTRA_LIFT_M = 0.20  # on top of lift_height (0.10): 30 cm in one straight lift
SHOW_RAISE_M = 0.20       # straight up from the lift pose before the turn
# 2026-12-16: a raise accepted at 8 of 20 cm let the 3 rad turn hit the table. The turn
# now needs at least this much straight raise; otherwise no show (the part is put back).
SHOW_RAISE_MIN_M = 0.15
# 2026-12-16 (user): the lift right after the grasp goes 5 cm higher (10 -> 15 cm), so the
# show raise and turn start higher above the table. Only the pick lift; --lift-height
# keeps its other uses.
PICK_LIFT_EXTRA_M = 0.05
SHOW_SETTLE_S = 0.5        # wait before measuring
SHOW_MEASURE_S = 1.5       # measuring time
# Camera bias of the in-hand part position, palm-down hand frame (along the hand,
# sideways), from 2026-12-10: measured (+215.9, +25.8) mm while the part really
# sat at (+242.4, +26.6) (calibrated grip placed it 6 mm right at heading +25 deg).
# 2026-12-10 r8/r9 (same grip): placed 5 mm too far from the robot -> along -0.0315;
# r10 (tray ~5 cm further right): 10 mm too far -> tried -0.0415, then r11 was
# 10 mm too close: r10 was an outlier; with -0.0265 three of four runs were +5 mm.
INHAND_BIAS_XY = (-0.0315, -0.0008)
LOOSE_GOAL_FLAG = '/tmp/g1_loose_goal_once'  # read and removed by the action server
# Arm motions that keep the precise wrist feedback; all others are loose.
STRICT_GOAL_LABELS = ('approach/descend', 'place/cartesian_lower',
                      'nudge/descend', 'nudge/push')
INHAND_MAX_SHIFT_M = 0.020  # larger differences to the calibrated grip: not used
INHAND_GATE_M = 0.08      # part detections further than this from where the part
                           # should be are ignored (the detector also boxes the hand
                           # itself, ~8 cm closer to the wrist)
# Show pose set by hand in RViz on 2026-12-09 (palm and part facing the head
# camera, part mid-picture). Arm joints only: the camera sits on the torso, so
# the view is the same whatever the waist does.
# 'near' (2026-12-09): hand close to the camera; its measurements needed the
# INHAND_BIAS_XY above (~26-31 mm along the hand, ~21 mm high), likely depth error
# at short range. Kept so it can be selected again.
SHOW_JOINTS_NEAR = {'right': {
    'right_shoulder_pitch_joint': -0.3290, 'right_shoulder_roll_joint': -0.8711,
    'right_shoulder_yaw_joint': 0.1124, 'right_elbow_joint': 0.0533,
    'right_wrist_roll_joint': 1.2150, 'right_wrist_pitch_joint': 0.4368,
    'right_wrist_yaw_joint': 0.5994}}
# 'far' (2026-12-10): set in RViz, part ~43 cm from the camera near the image
# centre (was 39 cm, top right). Needs an RF-DETR model trained on its images.
SHOW_JOINTS_FAR = {'right': {
    'right_shoulder_pitch_joint': -0.2171, 'right_shoulder_roll_joint': -0.1636,
    'right_shoulder_yaw_joint': 0.4059, 'right_elbow_joint': 0.2992,
    'right_wrist_roll_joint': 1.5656, 'right_wrist_pitch_joint': 0.2211,
    'right_wrist_yaw_joint': 0.4650}}
# 'noglare' (2026-12-11): set in RViz from 'far'; the lamp shone into the camera
# off the part's top face there. Part ~37 cm from the camera, mid-picture.
SHOW_JOINTS_NOGLARE = {'right': {
    'right_shoulder_pitch_joint': -0.2142, 'right_shoulder_roll_joint': -0.1694,
    'right_shoulder_yaw_joint': 0.3592, 'right_elbow_joint': 0.2855,
    'right_wrist_roll_joint': 1.4669, 'right_wrist_pitch_joint': 0.2402,
    'right_wrist_yaw_joint': 0.7524}}
SHOW_POSES = {'near': SHOW_JOINTS_NEAR, 'far': SHOW_JOINTS_FAR,
              'noglare': SHOW_JOINTS_NOGLARE}
SHOW_POSE = 'noglare'
SHOW_JOINTS = SHOW_POSES[SHOW_POSE]
# The raised pose of the last show, for 'show_up' (also after a planner restart).
SHOW_RAISED_FILE = '/tmp/g1_show_raised.json'
# Slots and tray angle seen before the last pick (for adopt_held after a restart).
SLOT_MEMORY_FILE = '/tmp/g1_slot_memory.pkl'
# KARIS_NUDGE_V1: after a placement, look where the part lies and push it into the
# slot with the fingers ('nudge').
LAST_PLACE_FILE = '/tmp/g1_last_place.json'
NUDGE_SEATED_Z_M = 0.006      # seated: 3-5 mm above the slot reading; on the edge 7-17
# The height reading is not reliable (2026-12-14: three seated parts read 8..14 mm
# high). The slot leaves about 2 mm play, so a part within this of the slot centre
# (along and sideways) is down in it whatever the height says.
NUDGE_SEATED_XY_M = 0.0035
NUDGE_SEATED_XY_MAX_DZ_M = 0.014  # seated parts read 8-14 mm high; above this it sits on the edge
NUDGE_MAX_M = 0.040           # further off than this: not a nudge
NUDGE_Z_M = 0.004             # push this far above the release height (tips touched the tray)
NUDGE_UP_M = 0.06             # hand lowered from / raised to this above the release
# One push each: (finger curl rad, end (along, left), push direction (along, left)).
# End: wrist in mm from the release pose, along = where the fingers point, where the
# fingers just touch a seated part. 'pull' is measured (2026-12-11), the others follow
# from it: part centre 216 / +30 mm in the wrist frame, part 30 x 52 mm, and the URDF
# fingers (curl 0.66: tips 223..231 along, index +33, little -35 left). The hand goes
# down NUDGE_GAP_MM plus the part's error before the end. The thumb stays open
# (hand_home): closing it sweeps the part sideways.
NUDGE_GAP_MM = 20.0
# The left finger was nearer to the part than the right one (about 8 deg): turn the hand
# clockwise (seen from above) about the part, so the row of fingers is parallel to it.
NUDGE_TURN_DEG = -8.0
NUDGE_PART_MM = (216.0, 30.0)   # seated part centre in the wrist frame (along, left)
NUDGE_STROKES = {
    'pull':    (0.6632, (-2.0, 0.0), (-1.0, 0.0)),
    'forward': (0.9000, (-4.0, 0.0), (1.0, 0.0)),
    # -40 stopped 5 mm short (2026-12-11).
    'left':    (0.6632, (-20.0, -34.0), (0.0, 1.0)),
    'right':   (0.6632, (-5.0, 78.0), (0.0, -1.0)),
}
# Per-stroke height change (m) on top of NUDGE_Z_M. Right touched the part too high
# (2026-12-14, the user: about 15 mm), so it goes 12 mm lower.
NUDGE_STROKE_DZ = {'right': -0.010, 'forward': -0.003}
# Per-stroke gap before the part (mm). Forward with curled fingers could not descend
# 23 mm before the part (the knuckles over it), so it starts further back.
NUDGE_STROKE_GAP_MM = {'forward': 30.0}
# 'nudge side' (the normal cycle): push only sideways, and only if the part is off by
# at least NUDGE_SIDE_MIN_M sideways and at most NUDGE_SIDE_ALONG_MAX_M along the
# fingers; otherwise it says REPICK and the cycle picks the part up again.
NUDGE_SIDE_MIN_M = 0.002
NUDGE_SIDE_ALONG_MAX_M = 0.004
# KARIS_NO_CAMERA_REPICK_V1 (2026-12-15): the camera after the release is off by up to
# ~4 mm sideways and 4-9 mm in height on parts that sit perfectly (user), and once
# picked a perfect part out of the slot again. Re-pick from the tray only when the part
# is clearly far from the slot; otherwise leave it (push sideways first if it can).
NUDGE_REPICK_XY_M = 0.012
NUDGE_REPICK_DZ_M = 0.020
# The bias above was measured in the near pose. The far pose (r12, 2026-12-10)
# measured the part at nearly the same wrist-frame spot (x 219 / y 69 / z 29 mm vs
# 216 / 60 / 28), so the error does not depend on the view: same bias.
INHAND_BIAS_BY_POSE = {'near': INHAND_BIAS_XY, 'far': INHAND_BIAS_XY,
                       'noglare': INHAND_BIAS_XY}  # not measured separately yet
INHAND_BIAS_XY = INHAND_BIAS_BY_POSE[SHOW_POSE]
INHAND_LOG = '/workspace/karis_goal_logs/inhand_measurements.jsonl'
# 2026-12-10: after a placement (and release) the arm goes back to READY_POSE by
# itself: straight up first so the fingers leave the slot, then joint space.
AUTO_READY_AFTER_PLACE = True
READY_POSE = '3_arm_ready'
READY_RETREAT_M = 0.08
# 'ready' after a restart passes through this SRDF pose first, so the arm does
# not sweep through the table on its way from the robot's start pose. Skipped
# (with a message) while it is not defined in the SRDF.
READY_VIA_POSE = '0_arm_clear'
# 2026-12-10: song looped on the robot speaker from 'above the hole' until the
# arm is back in READY_POSE (or the placement stops). Off by default (2026-12-14);
# turn it on with KARIS_PLACE_SONG=1 (or a file name in robot_audio/sounds).
_song = os.environ.get('KARIS_PLACE_SONG', '0').strip()
PLACE_SONG = '' if _song in ('', '0') else ('MLG_NOSCOPE.wav' if _song == '1' else _song)
SONG_DIR = Path(__file__).resolve().parent / 'robot_audio'
SONG_PYTHON = '/opt/mamba/envs/xr/bin/python'  # has unitree_sdk2py
SONG_IFACE = os.environ.get('G1_INTERFACE', 'enx50a03000b0dc')
SONG_VOLUME = 100
SONG_LEAD_S = 4.0  # start this long before the arm is above the hole
# KARIS_TAG_V1 (karis_tag.py): the wrist AprilTag corrects the camera's poses.
# 'tagcalib' measures the correction (start of each session); it is applied to every
# object pose while the calibration is younger than TAG_CALIB_MAX_AGE_S.
# KARIS_TAG=0 turns it off.
TAG_ENABLED = os.environ.get('KARIS_TAG', '1').strip() != '0'
TAG_CALIB_MAX_AGE_S = 8 * 3600.0
TAG_STATE = {'active': False}
# The fixed pelvis place offset (PLACE_OFFSET_XY) held the camera's error at the
# tray; with the tag correction that error is gone, so it starts at zero.
PLACE_OFFSET_XY_TAG = (0.0, 0.0)
# Limits for a calibration to be used.
TAG_CALIB_MAX_SHIFT_M = 0.05
TAG_CALIB_MAX_TURN_DEG = 6.0
TAG_CALIB_MAX_RMS_MM = 6.0
TAG_CALIB_MIN_SAMPLES = 5
# The calibration moves are short and above the tray: wrist floor 14 cm (not 18;
# five poses were refused at 17 cm on 2026-12-14). Fingertips stay above 10 cm.
TAG_CALIB_WRIST_FLOOR_M = 0.14
# Apply only the sideways (x, y) part of the correction. The first calibration
# (6 poses at 17..24 cm) moved the tray 14 mm down: an extrapolation 20 cm below the
# poses, too uncertain to lower a held part by. Height and angles stay as measured.
TAG_CORRECT_XY_ONLY = True
# Apply the correction to the object poses? Off (2026-12-14): the calibration found
# camera and arm within 3 mm of each other (11 poses above the tray) without it, and
# with it plus PLACE_OFFSET_XY_TAG the part landed 22 mm too far. The old place
# offset is not a camera error. KARIS_TAG_APPLY=1 turns it on. The tag still
# measures the hand above the hole (a report).
TAG_APPLY = os.environ.get('KARIS_TAG_APPLY', '0').strip() == '1'
TAG_LOG = '/workspace/karis_goal_logs/tag_checks.jsonl'
# KARIS_FOLLOW_LEGS_V1 (2026-12-14): after every placement the tray "moved" 2..10 mm
# relative to the pelvis though nobody touched it: the robot balances on its legs and
# the upper body (camera and arm) shifts as the arm reaches out. The slot is read at
# READY (the tray is never read with the arm over it); the leg joints give how the
# pelvis moved on the (still) feet until the release, and the lowering follows.
# KARIS_FOLLOW_LEGS=0 turns it off.
FOLLOW_LEGS = os.environ.get('KARIS_FOLLOW_LEGS', '1').strip() != '0'
LEG_MEMORY_FILE = '/tmp/g1_leg_memory.json'
FOLLOW_LEGS_MAX_M = 0.015
FOLLOW_LEGS_AGREE_M = 0.005
# KARIS_PUTDOWN_V1: release height above the grasp when putting a badly held part back.
PUTDOWN_ABOVE_GRASP_M = 0.015  # a slipped part hangs lower (20 deg: corner ~9 mm, 30 deg: 13 mm)
PUTDOWN_MAX_GRASP_Z_M = 0.10   # table grasps are at wrist z ~0.05..0.07
# KARIS_PLACE_LEARN_V1: after each placement the camera measures part minus slot
# (both by the camera, close together: every error of the chain shows up there).
# The next placement moves by -PLACE_LEARN_GAIN times that. Steps at most
# PLACE_LEARN_STEP_M, total at most PLACE_LEARN_MAX_M; only the first look after a
# placement counts, only if the part is near the slot. Reset by tagcalib, after
# PLACE_LEARN_MAX_AGE_S, or with 'learnreset'. KARIS_PLACE_LEARN=0 turns it off.
PLACE_LEARN = os.environ.get('KARIS_PLACE_LEARN', '1').strip() != '0'
PLACE_LEARN_FILE = '/tmp/g1_place_learn.json'
# Exists -> the learned correction is used but not changed (camera bias after a move).
PLACE_LEARN_FROZEN_FILE = '/tmp/g1_place_learn_frozen'

# KARIS_RESULTS_LOG_V1: one JSON line per event, tagged with the cycle and attempt
# that the cycle driver (logcycle.sh) writes to CYCLE_CONTEXT_FILE.
EVENT_LOG = os.environ.get('KARIS_EVENT_LOG', '/workspace/karis_goal_logs/events.jsonl')
CYCLE_CONTEXT_FILE = '/tmp/g1_cycle_context.json'


def _event_json(v):
    if hasattr(v, 'tolist'):
        return v.tolist()
    if hasattr(v, 'item'):
        return v.item()
    return str(v)


def log_event(kind, **data):
    try:
        with open(CYCLE_CONTEXT_FILE) as f:
            ctx = json.load(f)
    except (OSError, ValueError):
        ctx = {}
    rec = {'t': time.time(), 'kind': kind, 'cycle': ctx.get('cycle'),
           'attempt': ctx.get('attempt')}
    rec.update(data)
    try:
        os.makedirs(os.path.dirname(EVENT_LOG), exist_ok=True)
        with open(EVENT_LOG, 'a', encoding='utf-8') as f:
            f.write(json.dumps(rec, default=_event_json) + '\n')
    except (OSError, TypeError, ValueError) as exc:
        print(f'EVENT LOG: not written ({exc}).')
PLACE_LEARN_GAIN = 0.5
PLACE_LEARN_STEP_M = 0.008
PLACE_LEARN_MAX_M = 0.025
PLACE_LEARN_MAX_AGE_S = 8 * 3600.0
PLACE_LEARN_USE_M = 0.025    # part farther than this from the slot: not learned
PLACE_LEARN_USE_DZ_M = 0.020  # or higher than this (tipped over)
PLACE_LEARN_RESET_M = 0.030


def place_learn_load():
    try:
        with open(PLACE_LEARN_FILE) as f:
            d = json.load(f)
        if time.time() - float(d['time']) > PLACE_LEARN_MAX_AGE_S:
            return (0.0, 0.0), 0
        return (float(d['x']), float(d['y'])), int(d.get('n', 0))
    except (OSError, ValueError, KeyError):
        return (0.0, 0.0), 0


def place_learn_save(xy, n, hole=None):
    if hole is None:  # keep the stored slot position
        try:
            with open(PLACE_LEARN_FILE) as f:
                hole = json.load(f).get('hole')
        except (OSError, ValueError):
            hole = None
    with open(PLACE_LEARN_FILE, 'w') as f:
        json.dump({'x': xy[0], 'y': xy[1], 'n': n, 'time': time.time(), 'hole': hole}, f)


def place_learn_check_hole(hole_xyz):
    """The learned correction belongs to how the robot stands: if the slot is now
    more than PLACE_LEARN_RESET_M from where it was learned (robot restarted or
    moved), start again."""
    try:
        with open(PLACE_LEARN_FILE) as f:
            d = json.load(f)
    except (OSError, ValueError):
        d = {}
    old = d.get('hole')
    if old is None or math.dist(old[:2], hole_xyz[:2]) > PLACE_LEARN_RESET_M:
        if old is not None and (abs(d.get('x', 0.0)) + abs(d.get('y', 0.0))) > 0:
            print(f'LEARN: the slot is {math.dist(old[:2], hole_xyz[:2])*1000:.0f} mm from '
                  'where the correction was learned (robot moved); reset.')
        place_learn_save((0.0, 0.0), 0, list(hole_xyz))
# Palm-down release orientation (a real placement, 2026-12-14) and the poses shown
# to the camera: wrist (x, y, z) pelvis, extra yaw about pelvis z, roll about the
# hand's forward axis (deg). Above the tray area, never below 15 cm.
TAG_CALIB_QUAT = (-0.7209, -0.1545, 0.1416, 0.6606)
# 2026-12-14 first run: seen at +15..+20 deg yaw and with +-12 deg roll; not at 0,
# -15, -20 deg yaw (tag turned away); 15/16 cm high refused (dip guard). So: yaw
# 0..+25 with roll, 17..24 cm.
TAG_CALIB_POSES = [
    ((0.26, -0.20, 0.20), 20.0, 0.0),
    ((0.22, -0.12, 0.20), 15.0, 0.0),
    ((0.21, -0.18, 0.20), 0.0, 12.0),
    ((0.21, -0.22, 0.22), 0.0, -12.0),
    ((0.24, -0.24, 0.20), 15.0, 0.0),
    ((0.19, -0.15, 0.20), 15.0, 0.0),
    ((0.25, -0.14, 0.18), 10.0, 10.0),
    ((0.20, -0.24, 0.18), 10.0, -10.0),
    ((0.23, -0.18, 0.24), 20.0, 0.0),
    ((0.18, -0.20, 0.22), 5.0, 12.0),
    ((0.26, -0.18, 0.17), 25.0, 0.0),
    ((0.22, -0.20, 0.19), 10.0, 0.0),
]
# Wait before retrying an aborted hand motion (longer than the bridge's 2 s lease).
HAND_RETRY_WAIT_S = 0.5


def set_place_offset(x, y):
    global PLACE_OFFSET_XY
    PLACE_OFFSET_XY = (float(x), float(y))


def place_offset_xy(heading_deg):
    """Placement correction in pelvis XY for a release hand heading (deg)."""
    hand = karis_reach.rotate_xy(PLACE_HAND_XY, heading_deg)
    fixed = PLACE_OFFSET_XY_TAG if TAG_STATE['active'] else PLACE_OFFSET_XY
    learn = place_learn_load()[0] if PLACE_LEARN else (0.0, 0.0)
    return (hand[0] + fixed[0] + learn[0], hand[1] + fixed[1] + learn[1])


def placement_waypoints(current_wrist_xyz, hole_xyz, wrist_offset, clearance_m,
                        travel_clearance_m=0.10):
    """Compute an above-slot wrist pose and its final vertical descent target.

    All XYZ quantities use the pelvis frame. The travel clearance is a
    minimum wrist-height difference relative to the release wrist pose,
    not a guaranteed physical object-to-tray clearance. The joint-space
    transfer need not stay at this height at every intermediate point.
    """
    if not all(math.isfinite(v) for v in (*current_wrist_xyz, *hole_xyz, *wrist_offset)):
        raise ValueError('Non-finite hole/wrist/grasp coordinates')
    object_xyz = (hole_xyz[0], hole_xyz[1], hole_xyz[2] + clearance_m)
    release_xyz = tuple(object_xyz[i] + wrist_offset[i] for i in range(3))
    travel_z = max(current_wrist_xyz[2], release_xyz[2] + travel_clearance_m)
    above = (release_xyz[0], release_xyz[1], travel_z)
    return object_xyz, release_xyz, above


def future_result(node, future, timeout, label):
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    if not future.done():
        raise RuntimeError(f'{label}: timeout after {timeout:.1f}s')
    if future.exception() is not None:
        raise RuntimeError(f'{label}: {future.exception()}')
    value = future.result()
    if value is None:
        raise RuntimeError(f'{label}: empty response')
    return value


# Each CSV ROW represents one *successfully executed and measured* goal.
# Keep V7's --goal-log CLI option as a backwards-compatible alias.
ACCURACY_FIELDS = (
    'execution_id', 'timestamp_utc', 'object_id', 'arm', 'frame_id',
    'object_x_m', 'object_y_m', 'object_z_m',
    'object_qx', 'object_qy', 'object_qz', 'object_qw', 'object_orientation_valid',
    'desired_link', 'desired_x_m', 'desired_y_m', 'desired_z_m',
    'desired_qx', 'desired_qy', 'desired_qz', 'desired_qw',
    'actual_link', 'actual_x_m', 'actual_y_m', 'actual_z_m',
    'actual_qx', 'actual_qy', 'actual_qz', 'actual_qw',
    'error_x_mm', 'error_y_mm', 'error_z_mm', 'error_3d_mm',
    'rotation_error_deg', 'within_15mm', 'tf_stamp_sec', 'tf_stamp_nanosec',
    'source', 'chosen_backoff_m', 'chosen_height_m', 'chosen_yaw_deg',
)


MOVEIT_CODES = {1: 'SUCCESS', 99999: 'FAILURE', -1: 'PLANNING_FAILED',
                -2: 'INVALID_MOTION_PLAN', -3: 'PLAN_INVALIDATED_BY_ENVIRONMENT_CHANGE',
                -4: 'CONTROL_FAILED', -5: 'UNABLE_TO_ACQUIRE_SENSOR_DATA',
                -6: 'TIMED_OUT', -7: 'PREEMPTED', -10: 'START_STATE_IN_COLLISION',
                -11: 'START_STATE_VIOLATES_PATH_CONSTRAINTS', -12: 'GOAL_IN_COLLISION',
                -31: 'NO_IK_SOLUTION'}
ACTION_STATUS = {0: 'UNKNOWN', 1: 'ACCEPTED', 2: 'EXECUTING', 3: 'CANCELING',
                 4: 'SUCCEEDED', 5: 'CANCELED', 6: 'ABORTED'}


def orientation_error_deg(desired, actual):
    def unit(q):
        if len(q) != 4 or not all(math.isfinite(float(v)) for v in q):
            raise ValueError('Invalid wrist quaternion')
        norm = math.sqrt(sum(float(v)*float(v) for v in q))
        if norm < 1e-9:
            raise ValueError('Zero-norm wrist quaternion')
        return [float(v)/norm for v in q]
    qa, qb = unit(desired), unit(actual)
    dot = min(1.0, abs(sum(a*b for a,b in zip(qa,qb))))
    return math.degrees(2 * math.acos(dot))


def accuracy_row(plan, arm, measured_xyz, measured_q, tf_stamp):
    if not all(math.isfinite(float(v)) for v in (*measured_xyz, *measured_q)):
        raise ValueError('Nonfinite measured wrist TF')
    obj = plan.object_reference
    valid_orientation = bool(getattr(obj, 'has_orientation', False))
    obj_q = None
    if valid_orientation:
        q = obj.pose.orientation
        obj_q = (float(q.x), float(q.y), float(q.z), float(q.w))
        valid_orientation = all(math.isfinite(v) for v in obj_q)
    dx, dy, dz = [(a-b)*1000 for a,b in zip(measured_xyz,plan.approach_xyz)]
    error = math.sqrt(dx*dx + dy*dy + dz*dz)
    row = {k:'' for k in ACCURACY_FIELDS}
    row.update(
        execution_id=uuid.uuid4().hex[:12],
        timestamp_utc=datetime.now(timezone.utc).isoformat(timespec='milliseconds'),
        object_id=plan.object_id, arm=arm, frame_id='pelvis',
        object_orientation_valid=str(valid_orientation).lower(),
        desired_link=f'{arm}_wrist_yaw_link', actual_link=f'{arm}_wrist_yaw_link',
        error_x_mm=f'{dx:+.3f}',error_y_mm=f'{dy:+.3f}',error_z_mm=f'{dz:+.3f}',
        error_3d_mm=f'{error:.3f}',
        rotation_error_deg=f'{orientation_error_deg(plan.wrist_quaternion,measured_q):.3f}',
        within_15mm=str(error <= 15.0).lower(),
        tf_stamp_sec=tf_stamp.sec,tf_stamp_nanosec=tf_stamp.nanosec,
        source='robot_state_publisher TF derived from /joint_states (not independent metrology)',
        chosen_backoff_m=f'{plan.chosen_backoff:.4f}',
        chosen_height_m=f'{plan.chosen_height:.4f}',
        chosen_yaw_deg=f'{plan.chosen_yaw_deg:+.1f}',
    )
    for prefix, xyz in [('object',plan.xyz),('desired',plan.approach_xyz),('actual',measured_xyz)]:
        for axis,val in zip('xyz',xyz):
            row[f'{prefix}_{axis}_m'] = f'{val:+.7f}'
    for prefix,q in [('object',obj_q if valid_orientation else None),
                     ('desired',plan.wrist_quaternion),('actual',measured_q)]:
        if q is not None:
            for axis,val in zip(('qx','qy','qz','qw'),q):
                row[f'{prefix}_{axis}'] = f'{val:+.9f}'
    return row


def bullseye_svg(csv_path, svg_path):
    """Three centered signed-error projections for *executed* goals only."""
    with Path(csv_path).open(newline='',encoding='utf-8') as f:
        samples = list(csv.DictReader(f))
    if not samples:
        return
    for r in samples:
        if not all(k in r for k in ('error_x_mm','error_y_mm','error_z_mm','error_3d_mm')):
            raise ValueError('Not an execution-accuracy CSV')
    samples = samples[-120:]
    coords = [tuple(float(r['error_'+a+'_mm']) for a in 'xyz') for r in samples]
    max_abs = max(abs(v) for xyz in coords for v in xyz)
    limit = max(25, int(math.ceil(max_abs*1.20 / 5))*5)
    W,H = 1150,610
    size=285
    top=151
    panels=[(64,0,1,'X / Y','X','Y'), (430,0,2,'X / Z','X','Z'), (796,1,2,'Y / Z','Y','Z')]
    parts=[f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}" width="{W}" height="{H}">',
           '<rect width="100%" height="100%" fill="#ffffff"/>',
           '<text x="35" y="35" font-family="sans-serif" font-size="24" font-weight="bold" fill="#14233a">G1 wrist execution error · bullseye</text>',
           '<text x="35" y="58" font-family="sans-serif" font-size="14" fill="#536579">Actual wrist TF minus desired MoveIt wrist goal, in pelvis · mm · successful executions only</text>',
           '<text x="35" y="82" font-family="sans-serif" font-size="13" fill="#536579">Center = perfect goal match. Rings = 5, 10, 15 mm; overall 15 mm tolerance applies to the 3D error.</text>']
    for left,ia,ib,title,axis_a,axis_b in panels:
        center_x=left+size/2
        center_y=top+size/2
        scale=(size/2-15)/limit
        parts.append(f'<text x="{left}" y="131" font-family="sans-serif" font-size="18" fill="#14233a">{title} error</text>')
        parts.append(f'<rect x="{left}" y="{top}" width="{size}" height="{size}" fill="#fafcff" stroke="#b1bfcc"/>')
        # Keep meaningful reference rings even when the scale expands for outliers.
        ring_values = [5,10,15]
        for ring in ring_values:
            rad = ring*scale
            parts.append(f'<circle cx="{center_x:.2f}" cy="{center_y:.2f}" r="{rad:.2f}" fill="none" stroke="#8b9eb3" stroke-width="1.2" stroke-dasharray="4 3"/>')
        parts.append(f'<line x1="{left}" y1="{center_y:.2f}" x2="{left+size}" y2="{center_y:.2f}" stroke="#94a7bc"/>')
        parts.append(f'<line x1="{center_x:.2f}" y1="{top}" x2="{center_x:.2f}" y2="{top+size}" stroke="#94a7bc"/>')
        parts.append(f'<circle cx="{center_x:.2f}" cy="{center_y:.2f}" r="2.6" fill="#101827"/>')
        parts.append(f'<text x="{left}" y="{top+size+20}" font-family="sans-serif" font-size="12" fill="#536579">{-limit:+d} mm</text>')
        parts.append(f'<text x="{left+size}" y="{top+size+20}" text-anchor="end" font-family="sans-serif" font-size="12" fill="#536579">{limit:+d} mm</text>')
        parts.append(f'<text x="{center_x:.2f}" y="{top+size+42}" text-anchor="middle" font-family="sans-serif" font-size="13" fill="#14233a">{axis_a} error (mm) →</text>')
        parts.append(f'<text x="{left-8}" y="{top+15}" text-anchor="end" font-family="sans-serif" font-size="12" fill="#536579">+{axis_b}</text>')
        parts.append(f'<text x="{left-8}" y="{top+size-2}" text-anchor="end" font-family="sans-serif" font-size="12" fill="#536579">−{axis_b}</text>')
        for idx,(r,xyz) in enumerate(zip(samples,coords)):
            x=center_x+xyz[ia]*scale
            y=center_y-xyz[ib]*scale
            latest=(idx==len(samples)-1)
            color='#d25736' if latest else '#427ca2'
            radius=6.3 if latest else 3.3
            opacity='1' if latest else '0.48'
            label=escape(f"{r.get('timestamp_utc','')}: {r.get('object_id','')} — ΔX={xyz[0]:+.2f}, ΔY={xyz[1]:+.2f}, ΔZ={xyz[2]:+.2f} mm | 3D={r.get('error_3d_mm','?')} mm")
            parts.append(f'<circle cx="{x:.2f}" cy="{y:.2f}" r="{radius}" fill="{color}" stroke="white" stroke-width="{1.1 if latest else 0.5}" opacity="{opacity}"><title>{label}</title></circle>')
    latest=samples[-1]
    e=[float(latest['error_'+a+'_mm']) for a in 'xyz']
    total=float(latest['error_3d_mm'])
    rotation=float(latest['rotation_error_deg'])
    all_dist=[float(r['error_3d_mm']) for r in samples]
    n15=sum(d<=15 for d in all_dist)
    parts.append('<rect x="35" y="518" width="1080" height="72" rx="8" fill="#eef4f8"/>')
    parts.append(f'<text x="53" y="544" font-family="sans-serif" font-size="15" font-weight="bold" fill="#14233a">Latest: ΔX={e[0]:+.1f} · ΔY={e[1]:+.1f} · ΔZ={e[2]:+.1f} mm</text>')
    parts.append(f'<text x="53" y="572" font-family="sans-serif" font-size="14" fill="#14233a">3D error = {total:.1f} mm · orientation error = {rotation:.1f}°</text>')
    parts.append(f'<text x="637" y="544" font-family="sans-serif" font-size="15" fill="#14233a">Executed samples shown: {len(samples)}</text>')
    parts.append(f'<text x="637" y="572" font-family="sans-serif" font-size="14" fill="#14233a">Within 15 mm: {n15}/{len(samples)} · mean 3D error: {mean(all_dist):.1f} mm</text>')
    parts.append('</svg>')
    Path(svg_path).write_text('\n'.join(parts),encoding='utf-8')


def append_execution_accuracy(csv_path, plan, arm, actual_xyz, actual_quat, tf_stamp):
    path=Path(csv_path).expanduser()
    path.parent.mkdir(parents=True,exist_ok=True)
    # Do not corrupt existing V6/V7 files with a different CSV schema.
    if path.exists() and path.stat().st_size:
        with path.open(newline='',encoding='utf-8') as f:
            existing_fields=next(csv.reader(f),[])
        if tuple(existing_fields) != ACCURACY_FIELDS:
            raise ValueError(f'Existing CSV {path} uses a different schema. '
                             'Choose a new --accuracy-log filename, e.g. left_execution_accuracy.csv')
    row=accuracy_row(plan,arm,actual_xyz,actual_quat,tf_stamp)
    with path.open('a',newline='',encoding='utf-8') as f:
        writer=csv.DictWriter(f,fieldnames=ACCURACY_FIELDS)
        if f.tell()==0:
            writer.writeheader()
        writer.writerow(row)
    svg_path=path.with_name(path.stem+'_bullseye.svg')
    html_path=path.with_name(path.stem+'_3d.html')
    try:
        bullseye_svg(path,svg_path)
    except (OSError,ValueError,KeyError) as exc:
        print(f'WARNING: Accuracy CSV recorded, bullseye update failed: {exc}')
    try:
        accuracy_3d_html([path],html_path)
    except (OSError,ValueError,KeyError) as exc:
        print(f'WARNING: Accuracy CSV recorded, 3D HTML update failed: {exc}')
    return path,svg_path,row


def accuracy_3d_html(csv_paths, html_path):
    # Generate a self-contained, interactive 3D error-cloud report. No third-party dependencies.
    observations = []
    for csv_path in csv_paths:
        with Path(csv_path).open(newline='', encoding='utf-8') as file:
            for row in csv.DictReader(file):
                try:
                    e = tuple(float(row['error_' + a + '_mm']) for a in 'xyz')
                    distance = float(row['error_3d_mm'])
                    if not all(math.isfinite(v) for v in (*e, distance)):
                        continue
                    observations.append({
                        'x': e[0], 'y': e[1], 'z': e[2], 'r': distance,
                        'arm': row.get('arm', 'unknown'),
                        'object': row.get('object_id', ''),
                        'time': row.get('timestamp_utc', ''),
                        'id': row.get('execution_id', ''),
                        'rot': row.get('rotation_error_deg', ''),
                    })
                except (KeyError, ValueError, TypeError):
                    continue
    if not observations:
        raise ValueError('Accuracy 3D report needs at least one valid execution error row.')
    observations.sort(key=lambda row: row['time'])
    # Escape markup-sensitive chars even inside the inert JSON script tag.
    packed = json.dumps(observations, separators=(',', ':'), ensure_ascii=True).replace('<','\\u003c').replace('>','\\u003e').replace('&','\\u0026')
    html = r'''<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>G1 wrist execution accuracy · interactive 3D</title>
<style>
:root{color-scheme:dark;font-family:system-ui,-apple-system,Segoe UI,Roboto,Arial,sans-serif;background:#0d1725;color:#e7eef8}
*{box-sizing:border-box}body{margin:0;padding:22px}.wrap{max-width:1180px;margin:auto}h1{font-size:clamp(22px,3vw,32px);margin:0 0 5px}
.sub{color:#a8bed3;margin:0 0 20px;font-size:14px;line-height:1.55}.top{display:grid;grid-template-columns:repeat(4,minmax(0,1fr));gap:12px;margin-bottom:16px}
.stat{background:#17283b;border:1px solid #29435a;border-radius:12px;padding:15px}.stat strong{display:block;font-size:26px;font-variant-numeric:tabular-nums}.stat span{font-size:12px;color:#bed0df}
.panel{background:#122337;border:1px solid #29435a;border-radius:16px;overflow:hidden}.controls{display:flex;flex-wrap:wrap;gap:14px;align-items:center;padding:15px;border-bottom:1px solid #29435a}
.controls label{display:flex;gap:10px;align-items:center;font-size:14px}select,button,input{accent-color:#90bdea}select,button{background:#233a52;color:#fff;border:1px solid #3a5870;border-radius:7px;padding:8px 10px;font-size:14px;cursor:pointer}
button:focus-visible,select:focus-visible,input:focus-visible,canvas:focus-visible{outline:2px solid #9ad2ff;outline-offset:2px}.legend{display:flex;gap:15px;align-items:center;flex-wrap:wrap;font-size:13px;color:#c5d5e4}
.dot{display:inline-block;width:10px;height:10px;border-radius:50%;margin-right:5px}.left{background:#c798ff}.right{background:#ffbd77}.target{background:#fff}
canvas{display:block;width:100%;height:auto;aspect-ratio:1.65;background:radial-gradient(ellipse at center,#203951 0,#101f31 75%);touch-action:pan-y;cursor:grab}canvas:active{cursor:grabbing}
.under{display:grid;grid-template-columns:1fr 1fr;gap:16px;margin-top:15px}.info{padding:17px;line-height:1.55}.info h2{font-size:16px;margin:0 0 9px}.info p{color:#b7cce0;font-size:13px;margin:6px 0}.mono{font-variant-numeric:tabular-nums;font-family:ui-monospace,SFMono-Regular,Consolas,monospace;font-size:13px;overflow-wrap:anywhere}
.note{font-size:13px;color:#9eb5c9;margin:15px 3px 0;line-height:1.55}@media(max-width:680px){body{padding:12px}.top{grid-template-columns:repeat(2,1fr)}.under{grid-template-columns:1fr}.controls{gap:11px}}
</style></head><body><main class="wrap">
<h1>G1 wrist execution accuracy · 3D</h1>
<p class="sub">Each dot = one completed MoveIt execution. Coordinates are <strong>actual wrist TF − desired wrist goal</strong> in pelvis, in millimetres. Centre (0,0,0) means perfect agreement.</p>
<div class="top"><div class="stat"><strong id="count">—</strong><span>Executions</span></div><div class="stat"><strong id="avg">—</strong><span>Mean 3D error</span></div><div class="stat"><strong id="within">—</strong><span>Within 5 mm in 3D</span></div><div class="stat"><strong id="maxerr">—</strong><span>Worst 3D error</span></div></div>
<section class="panel"><div class="controls"><label>Show <select id="arm"><option value="all">Both arms</option><option value="left">Left arm</option><option value="right">Right arm</option></select></label><label>Zoom <input id="zoom" type="range" min="60" max="180" value="100" step="5"></label><button type="button" id="reset">Reset 3D view</button><span class="legend"><span><i class="dot left"></i>Left</span><span><i class="dot right"></i>Right</span><span><i class="dot target"></i>Goal</span></span></div>
<canvas id="chart" tabindex="0" role="img" aria-label="Interactive 3D scatter plot of the signed wrist position errors in X Y Z. Drag to rotate; use zoom control to enlarge."></canvas></section>
<div class="under"><section class="panel info"><h2>Selected execution</h2><div id="selected" class="mono">Click a dot to inspect its measured error.</div></section><section class="panel info"><h2>Mean signed error · bias</h2><div id="bias" class="mono">—</div><p>XYZ axes: X red, Y green, Z blue. Dashed 5, 10 and 15 mm spheres are guide surfaces, not 1D tolerances.</p></section></div>
<p class="note">Drag left/right/up/down to rotate. Click a measurement point to inspect it; select an arm to filter. These are robot_state_publisher TF estimates derived from joint feedback and the kinematic model, not independent external metrology. Logging occurs after MoveIt reports success; that does not establish a 5 mm controller acceptance criterion.</p>
<script type="application/json" id="samples">__DATA__</script>
<script>
(()=>{
'use strict';
const root=document, data=JSON.parse(root.getElementById('samples').textContent),
canvas=root.getElementById('chart'),ctx=canvas.getContext('2d'), filter=root.getElementById('arm'),zoom=root.getElementById('zoom');
const colors={left:'#c798ff',right:'#ffbd77'}, ac={x:'#ff737c',y:'#79dda0',z:'#82b9ff'};
let yaw=-0.68,pitch=-0.52,selected=null,marks=[],drag=null;
const round=(v,n=2)=>Number(v).toFixed(n), signed=v=>(v>=0?'+':'')+round(v), get=()=>data.filter(d=>filter.value==='all'||d.arm===filter.value);
function sz(){const rect=canvas.getBoundingClientRect(),dpr=Math.min(window.devicePixelRatio||1,2);canvas.width=Math.max(300,Math.round(rect.width*dpr));canvas.height=Math.max(230,Math.round(rect.width/1.65*dpr));ctx.setTransform(dpr,0,0,dpr,0,0);return [canvas.width/dpr,canvas.height/dpr];}
function updateStats(){const arr=get(),n=arr.length,mean=(key)=>n?arr.reduce((a,d)=>a+d[key],0)/n:0;
root.getElementById('count').textContent=String(n);root.getElementById('avg').textContent=n?round(mean('r'))+' mm':'—';
root.getElementById('within').textContent=n?arr.filter(d=>d.r<=5).length+'/'+n:'—';
root.getElementById('maxerr').textContent=n?round(Math.max(...arr.map(d=>d.r)))+' mm':'—';
root.getElementById('bias').textContent=n?'X '+signed(mean('x'))+' mm  ·  Y '+signed(mean('y'))+' mm  ·  Z '+signed(mean('z'))+' mm':'No records';
if(selected&&!arr.includes(selected))selected=null;updateSelected();}
function updateSelected(){const el=root.getElementById('selected');if(!selected){el.textContent='Click a dot to inspect its measured error.';return;}
const d=selected;el.textContent=d.arm.toUpperCase()+' · '+d.object+'\n'+
'X '+signed(d.x)+' mm  |  Y '+signed(d.y)+' mm  |  Z '+signed(d.z)+' mm\n'+
'3D '+round(d.r)+' mm  |  rotation '+d.rot+'°\n'+d.time+'\nExecution '+d.id;el.style.whiteSpace='pre-line';}
function render(){const [w,h]=sz(), arr=get(), canvasSize=Math.min(w,h), span=Math.max(18,...data.flatMap(d=>[Math.abs(d.x),Math.abs(d.y),Math.abs(d.z)]))*1.2;
const sc=canvasSize*0.38/span*(Number(zoom.value)/100),cx=w*0.50,cy=h*0.50,co=Math.cos(yaw),si=Math.sin(yaw),cp=Math.cos(pitch),sp=Math.sin(pitch);
function point(x,y,z){const xx=x*co-y*si,yy=x*si+y*co;return {x:cx+xx*sc,y:cy-(yy*cp-z*sp)*sc,depth:yy*sp+z*cp};}
function line(a,b,stroke,width=1,dash=[]){ctx.strokeStyle=stroke;ctx.lineWidth=width;ctx.setLineDash(dash);ctx.beginPath();ctx.moveTo(a.x,a.y);ctx.lineTo(b.x,b.y);ctx.stroke();ctx.setLineDash([]);}
function sphere(r,alpha){const planes=[[0,1],[0,2],[1,2]];ctx.lineWidth=1;ctx.strokeStyle='rgba(166,189,212,'+alpha+')';ctx.setLineDash([4,6]);for(const [a,b] of planes){ctx.beginPath();for(let j=0;j<=100;j++){const t=j*Math.PI*2/100,v=[0,0,0];v[a]=r*Math.cos(t);v[b]=r*Math.sin(t);const p=point(...v);if(!j)ctx.moveTo(p.x,p.y);else ctx.lineTo(p.x,p.y);}ctx.stroke();}ctx.setLineDash([]);}
ctx.clearRect(0,0,w,h);for(const r of [15,10,5])sphere(r,r===5?0.70:r===15?0.42:0.28);
for(const [axis,v] of Object.entries({x:[1,0,0],y:[0,1,0],z:[0,0,1]})){
const end=span*0.80;line(point(...v.map(x=>-x*end)),point(...v.map(x=>x*end)),ac[axis],2.1);const p=point(...v.map(x=>x*end));ctx.fillStyle=ac[axis];ctx.font='bold 16px system-ui';ctx.fillText(axis.toUpperCase()+'+',p.x+6,p.y-4);}
const origin=point(0,0,0);ctx.fillStyle='#fff';ctx.beginPath();ctx.arc(origin.x,origin.y,5.5,0,Math.PI*2);ctx.fill();
marks=arr.map(d=>({d,p:point(d.x,d.y,d.z)})).sort((a,b)=>a.p.depth-b.p.depth);
for(const {d,p} of marks){ctx.globalAlpha=d===selected?1:0.86;ctx.fillStyle=colors[d.arm]||'#f9db81';ctx.beginPath();ctx.arc(p.x,p.y,d===selected?8:5.5,0,Math.PI*2);ctx.fill();ctx.globalAlpha=1;ctx.strokeStyle=d===selected?'#fff':'rgba(255,255,255,.55)';ctx.lineWidth=d===selected?2.3:0.9;ctx.stroke();}
ctx.fillStyle='#d4e4f2';ctx.font='13px system-ui';ctx.fillText('Origin = desired wrist position  •  rings: 5 / 10 / 15 mm',15,h-16);
}
filter.addEventListener('change',()=>{updateStats();render()});zoom.addEventListener('input',render);
root.getElementById('reset').addEventListener('click',()=>{yaw=-0.68;pitch=-0.52;zoom.value=100;render()});
canvas.addEventListener('pointerdown',e=>{drag={id:e.pointerId,x:e.clientX,y:e.clientY,moved:false};canvas.setPointerCapture(e.pointerId)});
canvas.addEventListener('pointermove',e=>{if(!drag||drag.id!==e.pointerId)return;const dx=e.clientX-drag.x,dy=e.clientY-drag.y;if(Math.abs(dx)+Math.abs(dy)>1){drag.moved=true;yaw+=dx*.009;pitch=Math.max(-1.43,Math.min(1.43,pitch+dy*.009));render();}drag.x=e.clientX;drag.y=e.clientY});
canvas.addEventListener('pointerup',e=>{if(!drag||drag.id!==e.pointerId)return;if(!drag.moved){const rect=canvas.getBoundingClientRect(),x=e.clientX-rect.left,y=e.clientY-rect.top;let best=null,dist=16**2;for(const m of marks){const dd=(m.p.x-x)**2+(m.p.y-y)**2;if(dd<dist){best=m.d;dist=dd;}}if(best){selected=best;updateSelected();render();}}drag=null});
canvas.addEventListener('keydown',e=>{if(e.key==='ArrowLeft')yaw-=.12;else if(e.key==='ArrowRight')yaw+=.12;else if(e.key==='ArrowUp')pitch=Math.min(1.43,pitch+.12);else if(e.key==='ArrowDown')pitch=Math.max(-1.43,pitch-.12);else return;e.preventDefault();render()});
window.addEventListener('resize',render);updateStats();render();
})();
</script></main></body></html>
'''
    html = html.replace('__DATA__', packed)
    Path(html_path).write_text(html, encoding='utf-8')
    return Path(html_path)


class ObjectPlanner:
    def __init__(self, arm, height, wrist_backoff, side_offset, max_plan_age, max_start_error,
                 velocity_scaling, acceleration_scaling, max_ik_trials, ik_timeout, goal_log,
                 left_palm_axis='minus-y', allow_left_execution=True,
                 srdf_path=None, max_step_attempts=3,
                 tray_config=None, lift_height=0.10, release_clearance=0.02,
                 cartesian_velocity_scaling=0.30, cartesian_acceleration_scaling=0.20,
                 place_strategy='direct', follow_object_yaw=True,
                 yaw_period_deg=90.0, yaw_reference_deg=0.0,
                 rotate_offset_with_yaw=True,
                 max_hand_yaw_deg=20.0, fixed_hand_yaw_deg=None,
                 min_lift=None, lift_max_tilt_deg=8.0, lift_max_yaw_deg=25.0,
                 lift_ik_trials=24, lift_max_lateral=0.02,
                 approach_checkpoint_height=0.10,
                 align_place_yaw=True, max_place_yaw_deg=30.0,
                 place_align_object=None, place_yaw_search_deg=10.0,
                 place_symmetry_search=True,
                 place_checkpoint_height=0.06,
                 place_velocity_scaling=0.40, place_acceleration_scaling=0.25,
                 arrival_tolerance_rad=0.05, release_tolerance=0.010,
                 side_offset_per_deg=0.0, backoff_per_deg=0.0):
        rclpy.init()
        self.node = Node('karis_object_review_execute')
        self.arm = arm
        self.left_palm_axis = left_palm_axis
        self.allow_left_execution = allow_left_execution
        self.height = height
        self.wrist_backoff = wrist_backoff
        self.side_offset = side_offset  # Signed Y displacement in pelvis frame (m)
        self.max_plan_age = max_plan_age
        self.max_start_error = max_start_error
        self.velocity_scaling = velocity_scaling
        self.acceleration_scaling = acceleration_scaling
        self.cartesian_velocity_scaling = cartesian_velocity_scaling
        self.cartesian_acceleration_scaling = cartesian_acceleration_scaling
        self.place_strategy = place_strategy
        self.follow_object_yaw = follow_object_yaw
        self.yaw_period_deg = yaw_period_deg
        self.yaw_reference_deg = yaw_reference_deg
        self.rotate_offset_with_yaw = rotate_offset_with_yaw
        # Comfortable hand-yaw envelope (pelvis Z, degrees). The folded object
        # yaw is clamped to +/- max_hand_yaw_deg so the wrist does not end up
        # near a joint limit, where the vertical Cartesian lift cannot finish.
        self.max_hand_yaw_deg = max_hand_yaw_deg
        # If set, the hand yaw is ALWAYS this value (object yaw ignored).
        self.fixed_hand_yaw_deg = fixed_hand_yaw_deg
        # Lift fallbacks (the full lift_height is always attempted first):
        #  stage 3 may change the wrist orientation by up to these amounts.
        self.min_lift = min_lift            # None = never accept a partial lift
        self.lift_max_tilt_deg = lift_max_tilt_deg
        self.lift_max_yaw_deg = lift_max_yaw_deg
        self.lift_ik_trials = lift_ik_trials
        self.lift_max_lateral = lift_max_lateral
        # Checkpoint height above the grasp wrist pose (m); 0 disables it.
        self.approach_checkpoint_height = approach_checkpoint_height
        # Place yaw: align the wrist with a target object's yaw (e.g. the slot
        # tray 'bricka_1') instead of using a fixed 0 deg.
        self.align_place_yaw = align_place_yaw
        self.max_place_yaw_deg = max_place_yaw_deg
        self.place_align_object = place_align_object
        self.place_yaw_search_deg = place_yaw_search_deg
        self.place_symmetry_search = bool(place_symmetry_search)
        # Checkpoint ABOVE the release pose (m): the arm first goes there, then
        # descends straight to the release pose (staged strategy).
        self.place_checkpoint_height = place_checkpoint_height
        # Speed caps for joint-space transfers while holding a part.
        self.place_velocity_scaling = place_velocity_scaling
        self.place_acceleration_scaling = place_acceleration_scaling
        # An arm trajectory that the controller ABORTS (CONTROL_FAILED) is treated
        # as arrived if every joint is within this many rad of the planned end
        # (gravity sag under load can violate the controller's goal tolerance).
        self.arrival_tolerance_rad = arrival_tolerance_rad
        # Largest wrist error (m) from the release pose that still allows opening the hand.
        self.release_tolerance = release_tolerance
        # Yaw-dependent pick offset, in the object's frame (m per degree of hand yaw):
        #  side:    + shifts to the hand's right when the hand yaws right (yaw < 0)
        #  backoff: + increases the backoff when yaw > 0, decreases it when yaw < 0
        self.side_offset_per_deg = side_offset_per_deg
        self.backoff_per_deg = backoff_per_deg
        self.max_ik_trials = max_ik_trials
        self.ik_timeout = ik_timeout
        self.goal_log = goal_log
        self.srdf_path = srdf_path
        self.max_step_attempts = max_step_attempts
        # --tray-config is accepted for older launcher compatibility but ignored:
        # tray-hole positions come from fresh, manually selected KARIS IDs.
        self.lift_height = lift_height
        self.release_clearance = release_clearance
        self.pick_target = None
        self.carry = None  # CarriedObject; preserved across 'list' commands.
        self.placement = None  # PlannedPlacement; one-shot manual execute_place.
        self.last_release_target = None  # wrist target of the last execute_place
        self.srdf_states = None  # Loaded on first manual pickup, not for plain planning.
        # Hands and body can publish on separate /joint_states messages.
        self.latest_joint_values = {}
        self.latest_joint_at = {}
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self.node, spin_thread=False)
        self.joints = tuple(f'{arm}_{part}_joint' for part in ARM_PARTS)
        self.plan = None
        self.object_msg = None
        self.last_message_at = 0.0
        self.has_live_object_stream = False
        self.last_state = None
        self.last_state_at = 0.0
        self.class_anchors = {}  # helps follow a re-numbered detection without guessing
        self.cam_corr = None  # KARIS_TAG_V1 correction C (4x4, pelvis), or None
        self.tag_y = None     # tag in the wrist frame (4x4)
        self.tag_scale = 1.0  # true tag size / TAG_SIZE_M
        self.tag_c = None     # the calibrated correction (applied only with TAG_APPLY)
        self.tag_cam = None
        if TAG_ENABLED:
            data = karis_tag.load(TAG_CALIB_MAX_AGE_S)
            if data is not None:
                self.use_tag_calib(data['C'], data['Y'], data['scale'], data['Y_raw'])
                age = (time.time() - data['time']) / 60.0
                print(f'TAG: using the calibration from {age:.0f} min ago '
                      f'(rms {data.get("rms_after_mm", float("nan")):.1f} mm).')
            else:
                print('TAG: no fresh calibration; run tagcalib (arm at READY, hand empty).')
            try:  # subscribe now, so the first check has images
                self.tag_camera()
            except Exception as exc:
                print(f'TAG: no detector ({exc}).')

        # /joint_states is deliberately two publishers: body and FTP hands.
        # Filter for a complete body message, using BEST_EFFORT for compatibility.
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.node.create_subscription(JointState, '/joint_states', self.on_state, qos)
        self.display_pub = self.node.create_publisher(
            DisplayTrajectory, '/display_planned_path',
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.marker_pub = self.node.create_publisher(
            Marker, '/karis/manual_plan_markers',
            QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))

        # Discover the custom object message type *after* DDS graph discovery.
        self.discover_object_type()

    def discover_object_type(self):
        print(f'Waiting for {TOPIC} ROS 2 discovery ...', flush=True)
        deadline = time.monotonic() + 18.0
        types = set()
        while time.monotonic() < deadline:
            types = {typ for name, typs in self.node.get_topic_names_and_types()
                     if name == TOPIC for typ in typs}
            if types:
                break
            rclpy.spin_once(self.node, timeout_sec=0.2)
        if len(types) != 1:
            raise RuntimeError(f'{TOPIC} not found or ambiguous: {sorted(types)}; '
                               'check dual-network ROS setup and whether Kim publishes KARIS.')
        msg_type = get_message(next(iter(types)))
        self.node.create_subscription(
            msg_type, TOPIC, self.on_objects,
            QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
        print(f'Discovered {TOPIC} [{next(iter(types))}]')

    def on_objects(self, msg):
        received = time.monotonic()
        # Two spatially separated arrivals demonstrate a live stream rather
        # than an old message still waiting in a DDS receive queue.
        if self.last_message_at and received - self.last_message_at >= 0.12:
            self.has_live_object_stream = True
        if self.cam_corr is not None and msg.header.frame_id == 'pelvis':
            for obj in msg.objects:
                karis_tag.correct_pose(self.cam_corr, obj.pose, TAG_CORRECT_XY_ONLY)
                if hasattr(obj, 'box_pose'):
                    karis_tag.correct_pose(self.cam_corr, obj.box_pose, TAG_CORRECT_XY_ONLY)
        self.object_msg = msg
        self.last_message_at = received

    def on_state(self, msg):
        if len(msg.name) != len(msg.position):
            return
        q = dict(zip(msg.name, msg.position))
        seen = time.monotonic()
        for name, value in q.items():
            if math.isfinite(value):
                self.latest_joint_values[name] = float(value)
                self.latest_joint_at[name] = seen
        if all(name in q and math.isfinite(q[name]) for name in self.joints):
            self.last_state = msg
            self.last_state_at = time.monotonic()

    def new_objects(self, seconds=6.0):
        self.object_msg = None
        self.last_message_at = 0.0
        self.has_live_object_stream = False
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.15)
            if (self.object_msg is not None and self.has_live_object_stream
                    and time.monotonic() - self.last_message_at < 0.5):
                return self.object_msg
        raise RuntimeError(f'No verified live {TOPIC} stream in {seconds:.0f}s')

    def measured_state(self, timeout=5.0):
        self.last_state = None
        self.last_state_at = 0.0
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.15)
            if self.last_state is not None:
                return self.last_state
        raise RuntimeError('No fresh complete G1 arm /joint_states')

    def find_object(self, name):
        # A live ObjectPoseArray can contain a tracked object with an old
        # per-object age_s. Wait briefly for a fresh observation of the
        # *same* ID rather than refusing the first stale frame. Never
        # loosen the original 2-second per-object age threshold.
        msg = self.new_objects()
        if msg.header.frame_id != 'pelvis':
            raise RuntimeError(f'Expected KARIS frame pelvis, got {msg.header.frame_id!r}')
        objects = [obj for obj in msg.objects if obj.object_id == name]
        if not objects:
            seen = ', '.join(obj.object_id for obj in msg.objects)
            raise RuntimeError(f'Object {name!r} not in latest detection. Found: {seen}')

        obj = objects[0]
        age = float(getattr(obj, 'age_s', 0.0))
        if not math.isfinite(age) or age < 0.0:
            raise RuntimeError(f'{name} has invalid KARIS age_s={age}')
        if age > 2.0:
            print(f'{name}: age_s={age:.2f} exceeds 2.00s; '
                  'waiting up to 8s for a fresh update of this ID ...')
            deadline = time.monotonic() + 8.0
            last_checked_at = self.last_message_at
            while time.monotonic() < deadline:
                rclpy.spin_once(self.node, timeout_sec=0.15)
                if self.last_message_at <= last_checked_at:
                    continue
                last_checked_at = self.last_message_at
                msg = self.object_msg
                if msg.header.frame_id != 'pelvis':
                    raise RuntimeError('KARIS reference frame changed while waiting')
                candidates = [item for item in msg.objects if item.object_id == name]
                if not candidates:
                    continue
                obj = candidates[0]
                age = float(getattr(obj, 'age_s', 0.0))
                if math.isfinite(age) and 0.0 <= age <= 2.0:
                    print(f'{name}: refreshed with age_s={age:.2f}; planning.')
                    break
            else:
                raise RuntimeError(
                    f'{name}: no fresh observation of this ID after 8s '
                    f'(last reported age_s={age:.2f}). No plan requested. '
                    'Use list to inspect IDs and age_s; check whether '
                    'KARIS is still refreshing that tracked object.')

        position = obj.pose.position
        xyz = (float(position.x), float(position.y), float(position.z))
        if not all(math.isfinite(v) for v in xyz):
            raise RuntimeError('KARIS object position is not finite')
        class_key = self.normalized_class(obj.class_name)
        self.class_anchors[class_key] = xyz
        return obj, xyz

    @staticmethod
    def normalized_class(value):
        return ''.join(c for c in str(value).lower() if c.isalnum())

    def plan_by_class(self, class_name):
        # Object IDs can change after a track is lost. A class label is stable,
        # but a class can occur multiple times. Never silently select a random
        # instance of a multiply-detected class.
        wanted = self.normalized_class(class_name)
        if not wanted:
            raise RuntimeError('Usage: plan-class CLASS_NAME')
        msg = self.new_objects()
        candidates = []
        for obj in msg.objects:
            if self.normalized_class(obj.class_name) != wanted:
                continue
            age = float(getattr(obj, 'age_s', 0.0))
            if not math.isfinite(age) or not (0 <= age <= 2.0):
                continue
            p = obj.pose.position
            xyz = (float(p.x), float(p.y), float(p.z))
            if all(math.isfinite(v) for v in xyz):
                candidates.append((obj.object_id, xyz))
        if not candidates:
            raise RuntimeError(f'No fresh objects of class {class_name!r}. Use list.')
        if len(candidates) == 1:
            chosen = candidates[0]
        else:
            previous_xyz = self.class_anchors.get(wanted)
            if previous_xyz is None:
                raise RuntimeError(f'{len(candidates)} objects share class {class_name!r}: '
                                   + ', '.join(item[0] for item in candidates)
                                   + '. Select the exact ID first with plan OBJECT_ID.')
            ranked = sorted((math.dist(xyz, previous_xyz), obj_id, xyz)
                            for obj_id, xyz in candidates)
            if ranked[0][0] > 0.30 or ranked[1][0] - ranked[0][0] < 0.05:
                raise RuntimeError('Class re-identification is ambiguous or moved too far; '
                                   'use list and plan EXACT_OBJECT_ID instead.')
            chosen = (ranked[0][1], ranked[0][2])
        print(f'Class {class_name!r} -> current detected ID {chosen[0]} '
              '(checked for ambiguity).')
        self.make_plan(chosen[0])

    def list_objects(self):
        msg = self.new_objects()
        print(f'\nKARIS objects [{msg.header.frame_id}]:')
        for obj in msg.objects:
            p = obj.pose.position
            reported_age = float(getattr(obj, 'age_s', 0.0))
            age_text = f'{reported_age:.2f}s' if math.isfinite(reported_age) else 'invalid'
            print(f'  {obj.object_id:42s}  class={str(getattr(obj, "class_name", "?")):24s}  '
                  f'{p.x:+.3f} {p.y:+.3f} {p.z:+.3f} m  '
                  f'conf={obj.confidence:.2f} mode={obj.mode} age_s={age_text}')
        if not msg.objects:
            print('  (no detections)')

    def service(self, srv_type, endpoint, timeout=8.0):
        client = self.node.create_client(srv_type, endpoint)
        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f'{endpoint} is unavailable')
        return client

    def wrist_orientation(self, yaw_degrees):
        # Apply pelvis-Z yaw to the arm-specific palm-down wrist orientation.
        # Right nominal palm = wrist +Y; left nominal palm = wrist -Y.
        # Explicit 'plus-y' retains V8 legacy orientation for comparison.
        mirrored_left = (self.arm == 'left' and self.left_palm_axis == 'minus-y')
        base_q = LEFT_WRIST_Q if mirrored_left else RIGHT_WRIST_Q
        half = math.radians(yaw_degrees) / 2.0
        c, t = math.cos(half), math.sin(half)
        x, y, z, w = base_q
        return (c*x - t*y, t*x + c*y, c*z + t*w, c*w - t*z)

    # ---- KARIS_REACH_V1 ------------------------------------------------------
    def load_reach_maps(self):
        self.reach_maps = {}
        for arm in ('right', 'left'):
            try:
                self.reach_maps[arm] = karis_reach.ReachMap.load(arm)
            except (OSError, ValueError) as exc:
                print(f'REACH: no map for the {arm} arm ({exc}).')
        if self.arm in self.reach_maps:
            print(f'REACH: cuRobo reach maps loaded for {sorted(self.reach_maps)}; '
                  'ratblock grips and placements use exact angles from the map.')

    def reach_active(self):
        return (getattr(self, 'reach_check', False) and self.yaw_reference_deg == 0.0
                and self.arm in getattr(self, 'reach_maps', {}))

    def is_ratblock(self, obj):
        return self.normalized_class(getattr(obj, 'class_name', '')) == 'ratblockchamfer'

    def order_by_map(self, xy, headings):
        """Wanted headings, the ones the cuRobo map calls reachable first (largest
        margin), then the rest by distance to the map's reachable window. The
        map is conservative near the body (sphere model), so MoveIt decides."""
        reach = self.reach_maps[self.arm]
        window = reach.headings(*xy)

        def key(h):
            m = reach.margin(xy[0], xy[1], h)
            if m is not None:
                return (0, -m)
            gap = min((karis_reach.ang_diff(h, w) for w in window), default=999.0)
            return (1, gap)
        return sorted(headings, key=key)

    def reach_ik_ok(self, wrist_xyz, heading, rise):
        """MoveIt check that decides: collision-checked IK (margin search) at the
        wrist pose AND `rise` m above it, >= 0.05 rad from every joint limit."""
        client = self.service(GetPositionIK, '/compute_ik')
        measured = self.measured_state()
        quat = self.wrist_orientation(heading)
        for dz in (0.0, rise):
            xyz = (wrist_xyz[0], wrist_xyz[1], wrist_xyz[2] + dz)
            code, values = self.compute_ik(client, xyz, quat, measured)
            if code != 1 or values is None:
                return False
            try:
                self.require_joint_margin('reach check', values)
            except RuntimeError:
                return False
        return True

    def predicted_wrist(self, part_xyz, heading):
        """Wrist pose that holds a part at part_xyz with the calibrated grip."""
        off_x, off_y = self.wrist_offset_xy(self.wrist_backoff, heading)
        return (part_xyz[0] + off_x, part_xyz[1] + off_y, part_xyz[2] + self.height)

    def reach_refusal(self, what, xy, headings, tray=None):
        """Explain why a pick/place cannot be done exactly and what would work."""
        lines = [f'REACH: the {self.arm} arm cannot {what} at ({xy[0]:+.3f}, {xy[1]:+.3f}) '
                 f'with hand heading {" or ".join(f"{h:+.0f}" for h in headings)} deg '
                 '(exact angle; MoveIt IK with joint margin). No motion requested.']
        for arm, reach in self.reach_maps.items():
            if arm != self.arm and karis_reach.best_exact(reach, xy[0], xy[1], headings):
                lines.append(f'  -> the {arm} arm can (cuRobo map): restart the planner '
                             f'with --arm {arm}.')
        if tray is not None:
            ref, tray_xy = tray
            moves = karis_reach.tray_moves(self.reach_maps[self.arm], xy, ref, tray_xy)
            if moves:
                dx, dy, turn, _ = moves[0]
                lines.append('  -> or move the tray (cuRobo map, conservative): '
                             + karis_reach.describe_move(dx, dy, turn))
        reach = self.reach_maps[self.arm]
        lines.append(f'  cuRobo map: {self.arm} arm reaches hand headings '
                     f'{reach.headings(*xy)} deg here (conservative near the body).')
        return '\n'.join(lines)

    def place_reference(self, hole, hole_id):
        """(ref_yaw incl. the hand-turn offset, tray_xy), as plan_place aligns it."""
        label, ref, align_id = self.resolve_place_alignment(hole, hole_id)
        if ref is None:
            return None, None
        tray_xy = (hole.pose.position.x, hole.pose.position.y)
        if align_id is not None:
            try:
                tray, _ = self.find_object(align_id)
                tray_xy = (tray.pose.position.x, tray.pose.position.y)
            except RuntimeError:
                pass
        return ref + self.place_yaw_offset_deg, tray_xy

    def empty_ratblock_holes(self):
        msg = self.new_objects()
        out = []
        for o in msg.objects:
            if not self.hole_matches_object_class(o, 'ratblock_chamfer'):
                continue
            if str(getattr(o, 'mode', '')).lower() not in ('empty', ''):
                continue
            age = float(getattr(o, 'age_s', math.nan))
            if math.isfinite(age) and 0.0 <= age <= 2.0:
                out.append(o)
        return out

    def remember_slots(self):
        """KARIS_STEADY_PLACE_V1: average the empty ratblock slots before the
        pick, while the arm does not cover the tray."""
        self.slot_memory = {}
        self.slot_hole_memory = {}
        if not getattr(self, 'steady_place', False):
            return
        seen = {}
        for _ in range(5):
            for hole in self.empty_ratblock_holes():
                p = hole.pose.position
                seen.setdefault(hole.object_id, []).append((p.x, p.y))
                self.slot_hole_memory[hole.object_id] = copy.deepcopy(hole)
        for hole_id, pts in seen.items():
            if len(pts) < 3:
                continue
            xy = (sum(p[0] for p in pts) / len(pts), sum(p[1] for p in pts) / len(pts))
            if max(math.dist(p, xy) for p in pts) > 0.005:
                print(f'STEADY: {hole_id} reading not stable; not remembered.')
                continue
            self.slot_memory[hole_id] = (xy, time.monotonic())
            print(f'STEADY: remembered {hole_id} at ({xy[0]:+.4f}, {xy[1]:+.4f}) pelvis.')
        # The tray angle too: in the show pose the hand covers the tray.
        self.tray_memory = None
        try:
            trays = [o for o in self.new_objects().objects
                     if str(getattr(o, 'mode', '')).lower() == 'slots'
                     and object_rpy_deg(o) is not None]
        except RuntimeError:
            trays = []
        if len(trays) == 1:
            yaw = object_rpy_deg(trays[0])[2]
            self.tray_memory = (trays[0].object_id, yaw, time.monotonic())
            print(f'STEADY: remembered tray {trays[0].object_id} yaw {yaw:+.1f} deg.')
        # KARIS_FOLLOW_LEGS_V1: how the pelvis stands on the feet while the slot is read.
        try:
            feet = self.feet_in_pelvis()
            with open(LEG_MEMORY_FILE, 'w') as f:
                json.dump({'feet': {k: v.tolist() for k, v in feet.items()},
                           'time': time.time()}, f)
        except Exception as exc:  # never stop a pick for it
            print(f'FOLLOW: leg pose not remembered ({exc}).')
        try:
            with open(SLOT_MEMORY_FILE, 'wb') as f:
                pickle.dump((self.slot_memory, self.slot_hole_memory, self.tray_memory), f)
        except (OSError, pickle.PickleError) as exc:
            print(f'STEADY: slot memory not saved ({exc}).')

    def feet_in_pelvis(self, seconds=0.6):
        """pelvis -> each ankle roll link (4x4), averaged over a short time (the
        robot balances). Legs are in the robot's /joint_states."""
        acc = {}
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.05)
            for side in ('left', 'right'):
                T = karis_tag.tf_matrix(self.tf_buffer, 'pelvis', f'{side}_ankle_roll_link')
                acc.setdefault(side, []).append(T)
        out = {}
        for side, Ts in acc.items():
            T = Ts[len(Ts) // 2].copy()
            T[:3, 3] = karis_tag.np.median([t[:3, 3] for t in Ts], axis=0)
            out[side] = T
        return out

    def follow_legs(self, place):
        """KARIS_FOLLOW_LEGS_V1: the feet stand still on the floor and the tray on the
        table, but the robot balances on its legs, so the pelvis (camera and arm)
        moves between reading the slot at READY and the release. Map the hole through
        the feet: hole_now = T_pelvis_foot(now) * inv(T_pelvis_foot(then)) * hole,
        for both feet, and move the lowering by that."""
        if not FOLLOW_LEGS:
            return
        try:
            with open(LEG_MEMORY_FILE) as f:
                mem = json.load(f)
            if time.time() - float(mem['time']) > STEADY_SLOT_MAX_AGE_S:
                print('FOLLOW: leg memory too old; not followed.')
                return
            now = self.feet_in_pelvis()
        except Exception as exc:
            print(f'FOLLOW: legs not read ({exc}); not followed.')
            return
        np_ = karis_tag.np
        hole = np_.array([*place.hole_xyz, 1.0])
        moved = {}
        for side, then in mem['feet'].items():
            p = now[side] @ np_.linalg.inv(np_.array(then)) @ hole
            moved[side] = (p - hole)[:3]
        d = (moved['left'] + moved['right']) / 2.0
        disagree = float(np_.linalg.norm(moved['left'] - moved['right']))
        print(f'FOLLOW: by the legs the slot moved {d[0]*1000:+.1f} / {d[1]*1000:+.1f} / '
              f'{d[2]*1000:+.1f} mm (x fwd, y left, z up) relative to the pelvis since it '
              f'was read (feet agree within {disagree*1000:.1f} mm).')
        log_event('follow_legs', moved_mm=[float(v)*1000 for v in d],
                  feet_disagree_mm=disagree*1000)
        try:
            with open(TAG_LOG, 'a') as f:
                f.write(json.dumps({'time': time.time(), 'where': 'follow_legs',
                                    'delta_mm': [float(v) * 1000 for v in d],
                                    'disagree_mm': disagree * 1000}) + '\n')
        except OSError:
            pass
        if disagree > FOLLOW_LEGS_AGREE_M:
            print('FOLLOW: the feet disagree (a step?); not followed.')
            return
        if math.hypot(d[0], d[1]) > FOLLOW_LEGS_MAX_M or abs(d[2]) > FOLLOW_LEGS_MAX_M:
            print('FOLLOW: too large to trust; not followed.')
            return
        t = place.target_wrist_xyz
        place.target_wrist_xyz = (t[0] + float(d[0]), t[1] + float(d[1]), t[2] + float(d[2]))
        self.last_release_target = place.target_wrist_xyz
        print('FOLLOW: lowering target moved with it.')

    def ready_held(self):
        """KARIS_READY_HELD_V1: a re-pick from the tray can push the tray. Holding the
        part: straight up, to READY_POSE (hand stays closed), and read the slots, the
        tray and the legs again there, with the arm out of the camera's view."""
        if self.carry is None or self.carry.status != 'lifted':
            raise RuntimeError('ready_held: nothing lifted is held.')
        self.check_arm_execution_allowed()
        wrist, quat = self.fresh_wrist()
        up, _ = self.plan_cartesian_to('ready_held/up', (wrist[0], wrist[1], max(wrist[2] + 0.06, 0.22)),
                                       quat, min_partial=0.03)
        if not self.execute_named_trajectory(up, 'ready_held/up'):
            raise RuntimeError('ready_held: the lift failed; hand stays closed.')
        states = self.load_srdf_states()
        target = states[(f'{self.arm}_arm', READY_POSE)]
        traj, _ = self.plan_joint_space_wrist_target(
            'ready_held/ready', None, None, joint_target={j: float(target[j]) for j in self.joints})
        # READY is low at the side: the joint path dips (172 mm on 2026-12-14). 15 cm
        # keeps the held part about 7 cm above the tray.
        self.check_transfer_height('ready_held/ready', traj, held_wrist_floor=0.15)
        if not self.execute_named_trajectory(traj, 'ready_held/ready'):
            raise RuntimeError('ready_held: the move to READY failed; hand stays closed.')
        settle = time.monotonic() + 1.0
        while time.monotonic() < settle:
            rclpy.spin_once(self.node, timeout_sec=0.05)
        print('READY HELD: at READY with the part; reading the tray again.')
        self.remember_slots()
        print('READY HELD COMPLETE.')
        return True

    def put_down(self):
        """KARIS_PUTDOWN_V1: the part sits wrong in the hand (the look says so): put it
        back where it was picked (released 15 mm above the grasp height), open the
        hand and go to READY, so the cycle can pick it again."""
        if self.carry is None or self.carry.status != 'lifted':
            raise RuntimeError('putdown: nothing lifted is held.')
        self.check_arm_execution_allowed()
        c = self.carry
        grasp = tuple(c.pickup_xyz[i] + c.wrist_to_object_offset[i] for i in range(3))
        quat = tuple(c.wrist_quaternion)
        # After adopt_held the 'pick place' is where the arm was (in the air): it
        # dropped the part from 20 cm on 2026-12-14. Only a real table grasp.
        if c.object_id == 'adopted_after_restart' or grasp[2] > PUTDOWN_MAX_GRASP_Z_M:
            raise RuntimeError('putdown: the pick place is not known (adopted part or a '
                               f'grasp {grasp[2]*1000:.0f} mm high); take the part by hand '
                               'and type release.')
        above = (grasp[0], grasp[1], grasp[2] + 0.10)
        low = (grasp[0], grasp[1], grasp[2] + PUTDOWN_ABOVE_GRASP_M)
        print(f'PUTDOWN: back to the pick place ({grasp[0]:+.3f}, {grasp[1]:+.3f}), '
              f'release {PUTDOWN_ABOVE_GRASP_M*1000:.0f} mm above the grasp height.')
        traj, _ = self.plan_joint_space_wrist_target('putdown/above', above, quat)
        self.check_transfer_height('putdown/above', traj)
        if not self.execute_named_trajectory(traj, 'putdown/above'):
            raise RuntimeError('putdown: transfer failed; hand stays closed. Inspect.')
        down, _ = self.plan_cartesian_to('putdown/lower', low, quat)
        if not self.execute_named_trajectory(down, 'putdown/lower'):
            raise RuntimeError('putdown: lowering failed; hand stays closed. Inspect.')
        if not self.run_named_step(f'{self.arm}_hand', 'hand_home'):
            raise RuntimeError('putdown: hand did not open; inspect.')
        self.carry = None
        self.placement = None
        print('PUTDOWN COMPLETE: part released at the pick place.')
        log_event('putdown', grasp_xyz=list(grasp))
        return self.retreat_and_ready()

    def load_slot_memory(self):
        """After a planner restart with a held part: the slots seen before the pick
        (the age limit still applies)."""
        try:
            with open(SLOT_MEMORY_FILE, 'rb') as f:
                self.slot_memory, self.slot_hole_memory, self.tray_memory = pickle.load(f)
        except (OSError, pickle.PickleError, ValueError) as exc:
            print(f'STEADY: no saved slot memory ({exc}).')
            return
        for hole_id, (xy, when) in self.slot_memory.items():
            print(f'STEADY: {hole_id} at ({xy[0]:+.4f}, {xy[1]:+.4f}) as seen '
                  f'{time.monotonic() - when:.0f} s ago (before the restart).')

    def check_pick_placeable(self, object_id):
        """Refuse a ratblock pick when no empty slot can be placed exactly with
        this arm (never hold a part that cannot be placed). MoveIt IK decides."""
        if not self.reach_active() or getattr(self, 'allow_unplaceable_pick', False):
            return
        holes = self.empty_ratblock_holes()
        if not holes:
            print('REACH: no empty ratblock slot detected; placement not checked.')
            return
        reasons = []
        for hole in holes:
            ref, tray_xy = self.place_reference(hole, hole.object_id)
            if ref is None:
                return  # no orientation to check against
            # The look turns the hand by the grip angle, so check that heading.
            ref += (INHAND_YAW_OFFSET_DEG - INHAND_TYPICAL_GRIP_DEG
                    - getattr(self, 'place_yaw_offset_deg', 0.0))
            hp = hole.pose.position
            wanted = karis_reach.place_headings(ref)
            print(f'REACH: checking {hole.object_id} (slot heading {ref:+.1f} deg) '
                  f'with MoveIt IK ...')
            for h in self.order_by_map((hp.x, hp.y), wanted):
                off = place_offset_xy(h)
                part = (hp.x + off[0], hp.y + off[1], hp.z + self.release_clearance)
                if self.reach_ik_ok(self.predicted_wrist(part, h), h,
                                    self.place_checkpoint_height):
                    print(f'REACH: {hole.object_id} can be placed exactly with the '
                          f'{self.arm} arm (hand heading {h:+.1f} deg).')
                    return
            reasons.append(self.reach_refusal(f'place in {hole.object_id}', part[:2],
                                              wanted, (ref, tray_xy)))
        raise RuntimeError('PICK REFUSED: the part could be picked but not placed '
                           'exactly.\n' + '\n'.join(reasons) +
                           '\n(--allow-unplaceable-pick overrides this check.)')

    def advise_reach(self):
        """Read-only: which arm can pick each ratblock and place it in each empty
        slot at the exact angle; tray moves when no arm can."""
        if not getattr(self, 'reach_maps', None):
            raise RuntimeError('No reach maps loaded.')
        msg = self.new_objects()
        parts = [o for o in msg.objects if self.is_ratblock(o)]
        holes = self.empty_ratblock_holes()
        print(f'ADVISE (cuRobo reach maps, exact angles, max place error '
              f'{self.place_max_yaw_error:.0f} deg; nothing moves):')
        for part in parts:
            rpy = object_rpy_deg(part)
            p = part.pose.position
            if rpy is None:
                print(f'  {part.object_id}: no orientation')
                continue
            for arm, reach in self.reach_maps.items():
                hit = karis_reach.best_exact(reach, p.x, p.y, karis_reach.grasp_headings(rpy[2]))
                print(f'  pick  {part.object_id:24s} {arm:5s}: '
                      + (f'OK hand {hit[0]:+.0f} deg' if hit else
                         f'NO (reachable headings {reach.headings(p.x, p.y)})'))
        for hole in holes:
            ref, tray_xy = self.place_reference(hole, hole.object_id)
            if ref is None:
                print(f'  {hole.object_id}: no slot orientation')
                continue
            off = place_offset_xy(ref)
            xy = (hole.pose.position.x + off[0], hole.pose.position.y + off[1])
            wanted = karis_reach.place_headings(ref)
            any_ok = False
            for arm, reach in self.reach_maps.items():
                hit = karis_reach.best_exact(reach, xy[0], xy[1], wanted, self.place_max_yaw_error)
                any_ok |= hit is not None
                print(f'  place {hole.object_id:24s} {arm:5s}: '
                      + (f'OK hand {hit[0]:+.0f} deg' if hit else
                         f'NO (needs {wanted[0]:+.0f}/{wanted[1]:+.0f}, reachable '
                         f'{reach.headings(*xy)})'))
            for arm, reach in self.reach_maps.items():
                moves = karis_reach.tray_moves(reach, xy, ref, tray_xy)
                if moves and not karis_reach.best_exact(reach, xy[0], xy[1], wanted,
                                                        self.place_max_yaw_error):
                    dx, dy, turn, _ = moves[0]
                    print(f'    tray move for the {arm} arm: '
                          + karis_reach.describe_move(dx, dy, turn))
            if not any_ok:
                print(f'  -> {hole.object_id}: NO arm can place it exactly where the tray is now.')

    def grasp_yaw_offset_deg(self, obj):
        """Return the pelvis-Z hand yaw (deg) used for the grasp, plus object RPY.

        Priority:
          1. --fixed-hand-yaw: always that value (object yaw ignored).
          2. --no-follow-object-yaw or no valid orientation: 0 deg.
          3. Otherwise the object yaw folded to its symmetry period and then
             CLAMPED to +/- --max-hand-yaw so the wrist stays in a comfortable
             range for the vertical lift.
        """
        rpy = object_rpy_deg(obj)
        if self.fixed_hand_yaw_deg is not None:
            return self.fixed_hand_yaw_deg, rpy
        if not self.follow_object_yaw or rpy is None:
            return 0.0, rpy
        if self.reach_active() and self.is_ratblock(obj):
            # KARIS_REACH_V1: grip exactly across the width (part yaw +/- 90),
            # choosing the side this arm can reach (cuRobo map). No clamp: a
            # clamped hand grips the part off-axis and it is placed crooked.
            p = obj.pose.position
            wanted = karis_reach.grasp_headings(rpy[2])
            for h in self.order_by_map((p.x, p.y), wanted):
                if self.reach_ik_ok(self.predicted_wrist((p.x, p.y, p.z), h), h,
                                    self.approach_checkpoint_height):
                    print(f'REACH: grip across the width, hand heading {h:+.1f} deg '
                          f'(part yaw {rpy[2]:+.1f}; options {wanted[0]:+.1f}/'
                          f'{wanted[1]:+.1f}; MoveIt IK ok incl. checkpoint).')
                    return h, rpy
            raise RuntimeError(self.reach_refusal('pick', (p.x, p.y), wanted))
        offset = fold_yaw_deg(rpy[2] - self.yaw_reference_deg, self.yaw_period_deg)
        limited = max(-self.max_hand_yaw_deg, min(self.max_hand_yaw_deg, offset))
        if abs(limited - offset) > 1e-6:
            print(f'Hand yaw limited: object wants {offset:+.1f} deg, using '
                  f'{limited:+.1f} deg (--max-hand-yaw {self.max_hand_yaw_deg:.0f}). '
                  f'Hand is {abs(offset - limited):.1f} deg off the object axis; '
                  'verify the grasp in RViz.')
        return limited, rpy

    def pick_yaw_correction(self, yaw_deg):
        """(dx, dy) in the hand frame: yaw-dependent correction of the PICK pose."""
        yaw = max(-PICK_YAW_CORRECTION_LIMIT_DEG,
                  min(PICK_YAW_CORRECTION_LIMIT_DEG, karis_reach.norm_deg(yaw_deg)))
        return -self.backoff_per_deg * yaw, self.side_offset_per_deg * yaw

    def wrist_offset_xy(self, backoff, yaw_deg, pick_correction=True):
        """Rotate the calibrated wrist offset about the object by total hand yaw.

        pick_correction=False gives the true grip (for placing): the correction
        only compensates where the pick lands, it does not move the part in the hand.
        """
        # Dynamic, yaw-dependent terms (zero unless --side-offset-per-deg /
        # --backoff-per-deg are set). yaw < 0 = hand rotated to the right.
        dx, dy = -backoff, self.side_offset
        if pick_correction:
            cx, cy = self.pick_yaw_correction(yaw_deg)
            dx, dy = dx + cx, dy + cy
        if not self.rotate_offset_with_yaw:
            return dx, dy
        angle = math.radians(yaw_deg)
        c, sn = math.cos(angle), math.sin(angle)
        return dx*c - dy*sn, dx*sn + dy*c

    def palm_axis_name(self):
        return '-Y' if self.arm == 'left' and self.left_palm_axis == 'minus-y' else '+Y'

    def ik_candidates(self):
        # Try the requested height/backoff first with arm-specific palm-down
        # orientation. Only if max_ik_trials > 1, relax backoff, height or yaw.
        backoffs = [self.wrist_backoff]
        for step in (0.02, -0.02, 0.04, -0.04, 0.06, -0.06, 0.08, -0.08,
                     0.10, -0.10, 0.12, -0.12):
            value = round(self.wrist_backoff + step, 4)
            if 0.05 <= value <= 0.25 and all(abs(value - v) > 0.005 for v in backoffs):
                backoffs.append(value)
        heights = [self.height]
        for delta in (0.03, -0.02, 0.06):
            value = round(self.height + delta, 4)
            if 0.05 <= value <= 0.40 and all(abs(value - v) > 0.005 for v in heights):
                heights.append(value)
        # First prioritize wrist location; then alternative heights; then yaw.
        ordered = []
        ordered.extend((b, self.height, 0) for b in backoffs)
        for yaw in (15, -15):
            ordered.extend((b, self.height, yaw) for b in backoffs[:6])
        for h in heights[1:]:
            ordered.extend((b, h, 0) for b in backoffs)
        for yaw in (15, -15, 30, -30):
            for h in heights:
                ordered.extend((b, h, yaw) for b in backoffs)
        for backoff, height, yaw in ordered[:self.max_ik_trials]:
            yield backoff, height, yaw

    def compute_ik(self, client, xyz, quat, measured):
        """Collision-checked IK with KARIS_IK_MARGIN_V1 seed search."""
        if IK_MARGIN_SEEDS <= 0:
            return self._compute_ik_once(client, xyz, quat, measured, self.ik_timeout)
        if getattr(self, 'ik_limits', None) is None:
            self.ik_limits = ik_margin.load_limits(arm_urdf_path(), self.joints)
        positions = dict(zip(measured.name, measured.position))
        current = {j: float(positions[j]) for j in self.joints}

        def solve(seed):
            state = JointState()
            state.header = measured.header
            state.name = list(measured.name)
            state.position = [float(seed.get(n, p)) for n, p in zip(measured.name, measured.position)]
            first = all(abs(seed[j] - current[j]) < 1e-12 for j in self.joints)
            timeout = self.ik_timeout if first else min(self.ik_timeout, 0.3)
            return self._compute_ik_once(client, xyz, quat, state, timeout)

        code, values, info = ik_margin.search(solve, current, self.ik_limits,
                                              extra_seeds=IK_MARGIN_SEEDS)
        if code == 1:
            flag = '' if info['ok'] else '  WARNING: below 0.05 rad from a joint limit'
            print(f'  IK margin: {info["margin_rad"]:.3f} rad ({info["tightest_joint"]}), '
                  f'travel {info["travel_rad"]:.2f} rad, {info["candidates"]} solution(s) from '
                  f'{info["seeds_tried"]} seed(s){flag}', flush=True)
        return code, values

    def _compute_ik_once(self, client, xyz, quat, measured, timeout):
        request = GetPositionIK.Request()
        ik = request.ik_request
        ik.group_name = f'{self.arm}_arm'
        ik.ik_link_name = f'{self.arm}_wrist_yaw_link'
        ik.robot_state.joint_state = measured
        ik.robot_state.is_diff = True
        ik.avoid_collisions = True
        ik.timeout = Duration(seconds=timeout).to_msg()
        ik.pose_stamped = PoseStamped()
        ik.pose_stamped.header.frame_id = 'pelvis'
        ik.pose_stamped.pose.position.x, ik.pose_stamped.pose.position.y, ik.pose_stamped.pose.position.z = xyz
        (ik.pose_stamped.pose.orientation.x, ik.pose_stamped.pose.orientation.y,
         ik.pose_stamped.pose.orientation.z, ik.pose_stamped.pose.orientation.w) = quat
        response = future_result(self.node, client.call_async(request),
                                 self.ik_timeout + 7.0, 'IK')
        code = int(response.error_code.val)
        if code != 1:
            return code, None
        values = dict(zip(response.solution.joint_state.name,
                          response.solution.joint_state.position))
        if any(name not in values or not math.isfinite(values[name]) for name in self.joints):
            raise RuntimeError('IK response missing valid arm joints')
        return code, values

    def choose_ik_for_live_target(self, xyz, measured, base_yaw=0.0):
        client = self.service(GetPositionIK, '/compute_ik')
        tried_codes = {}
        for attempt, (backoff, height, yaw) in enumerate(self.ik_candidates(), 1):
            total_yaw = base_yaw + yaw
            off_x, off_y = self.wrist_offset_xy(backoff, total_yaw)
            wrist_xyz = (xyz[0] + off_x, xyz[1] + off_y, xyz[2] + height)
            quat = self.wrist_orientation(total_yaw)
            print(f'  IK {attempt:02d}/{self.max_ik_trials}: wrist-backoff={backoff:.3f}m '
                  f'side-offset={self.side_offset:+.4f}m height={height:.3f}m '
                  f'yaw={total_yaw:+.1f}deg (object {base_yaw:+.1f} + search {yaw:+.0f}) '
                  f'offset=({off_x:+.3f},{off_y:+.3f})m ',
                  end='', flush=True)
            code, values = self.compute_ik(client, wrist_xyz, quat, measured)
            print(f'-> code={code}', flush=True)
            if code == 1:
                return values, wrist_xyz, backoff, height, total_yaw
            tried_codes[code] = tried_codes.get(code, 0) + 1
        raise RuntimeError(
            f'No collision-checked palm-down IK among {attempt} nearby poses; '
            f'MoveIt codes={tried_codes}. No plan/execution requested. '
            'The object may be unreachable or blocked in the current robot/scene pose.')

    def make_plan(self, obj_id):
        # A new requested plan invalidates the previous one, even on failure.
        self.plan = None
        obj, xyz = self.find_object(obj_id)
        print(f'\nObject {obj_id}: ({xyz[0]:+.4f}, {xyz[1]:+.4f}, {xyz[2]:+.4f}) pelvis')
        print('Finding a collision-checked wrist target automatically from LIVE object XYZ...')
        print(f'Preferred wrist offsets in pelvis: X={-self.wrist_backoff:+.3f}m, '
              f'Y={self.side_offset:+.4f}m, Z={self.height:+.3f}m.')
        print(f'Wrist nominal palm direction: {self.palm_axis_name()} points down; '
              'modest pelvis yaw may vary.')
        if self.arm == 'left' and not self.allow_left_execution:
            print('LEFT ARM PREVIEW-ONLY: execution explicitly disabled for this run.')
        print('WARNING: wrist-to-palm TCP is not calibrated. These are pre-grasp pose candidates.')

        measured = self.measured_state()
        # If the user moved the object during the IK search, update the target
        # and solve again once. We do not continuously command a moving robot.
        for refresh_index in range(2):
            object_yaw_offset, rpy = self.grasp_yaw_offset_deg(obj)
            if rpy is None:
                print('Object has no valid orientation; hand yaw = '
                      f'{object_yaw_offset:+.1f} deg.')
            else:
                print(f'Object RPY (pelvis): roll={rpy[0]:+.1f} pitch={rpy[1]:+.1f} '
                      f'yaw={rpy[2]:+.1f} deg')
            if refresh_index == 0:
                op, oq = obj.pose.position, obj.pose.orientation
                log_event('pick_target', object_id=obj.object_id,
                          xyz=[op.x, op.y, op.z], quat=[oq.x, oq.y, oq.z, oq.w],
                          rpy_deg=list(rpy) if rpy is not None else None,
                          confidence=float(getattr(obj, 'confidence', float('nan'))))
            if self.fixed_hand_yaw_deg is not None:
                print(f'Hand yaw FIXED at {self.fixed_hand_yaw_deg:+.1f} deg '
                      '(--fixed-hand-yaw); object yaw not used.')
            elif rpy is not None:
                if self.follow_object_yaw:
                    print(f'Following object yaw: folded to {self.yaw_period_deg:.0f}deg '
                          f'symmetry, limited to +/-{self.max_hand_yaw_deg:.0f}deg, '
                          f'hand yaw offset={object_yaw_offset:+.1f} deg')
                else:
                    print('Object yaw NOT used (--no-follow-object-yaw set).')
            joint_goal, approach, backoff, height, yaw = self.choose_ik_for_live_target(
                xyz, measured, object_yaw_offset)
            latest_obj, latest_xyz = self.find_object(obj_id)
            displacement = math.dist(latest_xyz, xyz)
            if displacement <= 0.02:
                break
            if refresh_index == 1:
                raise RuntimeError(f'Object moved {displacement*1000:.1f}mm during IK search again. '
                                   'Hold it stationary, then plan again. No execution requested.')
            print(f'Object moved {displacement*1000:.1f}mm during search; '
                  'automatically recalculating from newest observation...', flush=True)
            xyz = latest_xyz
            obj = latest_obj
            measured = self.measured_state()
        print(f'Selected wrist target: ({approach[0]:+.4f}, {approach[1]:+.4f}, '
              f'{approach[2]:+.4f}) pelvis')
        print(f'Selected wrist backoff={backoff:.3f}m, side-offset={self.side_offset:+.4f}m, '
              f'height={height:.3f}m, yaw={yaw:+.0f}deg')
        print('NOTE: If backoff/height/yaw differ from the preferred values, verify '
              'the actual hand is correctly over the object in RViz.')

        checkpoint_xyz = checkpoint_quat = descent_preview = None
        target_joint_goal = joint_goal
        if self.approach_checkpoint_height > 0.0:
            (checkpoint_xyz, checkpoint_quat, target_joint_goal,
             descent_preview) = self.plan_checkpoint(
                approach, self.wrist_orientation(yaw), joint_goal)

        action = ActionClient(self.node, MoveGroup, '/move_action')
        if not action.wait_for_server(timeout_sec=8.0):
            raise RuntimeError('MoveIt /move_action server unavailable')
        goal = MoveGroup.Goal()
        goal.request.group_name = f'{self.arm}_arm'
        goal.request.num_planning_attempts = 5
        goal.request.allowed_planning_time = 15.0
        goal.request.max_velocity_scaling_factor = self.velocity_scaling
        goal.request.max_acceleration_scaling_factor = self.acceleration_scaling
        goal.request.start_state.is_diff = True
        constraint = Constraints()
        constraint.name = f'karis_manual_{obj_id}'
        for joint in self.joints:
            part = JointConstraint()
            part.joint_name = joint
            part.position = float(target_joint_goal[joint])
            part.tolerance_above = GOAL_JOINT_TOLERANCE_RAD
            part.tolerance_below = GOAL_JOINT_TOLERANCE_RAD
            part.weight = 1.0
            constraint.joint_constraints.append(part)
        goal.request.goal_constraints = [constraint]
        goal.planning_options.plan_only = True
        goal.planning_options.replan = False
        goal.planning_options.look_around = False
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True
        print(f'Planning ONLY with MoveIt (velocity={self.velocity_scaling:.0%}, '
              f'acceleration={self.acceleration_scaling:.0%}) ...')
        handle = future_result(self.node, action.send_goal_async(goal), 10.0, 'MoveGroup goal')
        if not handle.accepted:
            raise RuntimeError('MoveIt planning request rejected')
        response = future_result(self.node, handle.get_result_async(), 45.0, 'MoveGroup result').result
        traj = response.planned_trajectory.joint_trajectory
        print(f'  MoveIt code={response.error_code.val} (1=SUCCESS); waypoints={len(traj.points)}')
        if traj.points:
            stamp = traj.points[-1].time_from_start
            planned_seconds = stamp.sec + stamp.nanosec * 1e-9
            print(f'  Planned trajectory duration: {planned_seconds:.2f}s '
                  '(controller may execute more slowly)')
        if int(response.error_code.val) != 1 or not traj.points:
            raise RuntimeError('MoveIt could not plan a valid trajectory; execution unavailable')
        if not all(name in traj.joint_names for name in self.joints):
            raise RuntimeError('Planned trajectory is missing arm joints')

        # Keep the two goal poses in memory while the operator reviews the plan.
        # No CSV/SVG writes occur during planning, re-planning, or discarding.
        wrist_quat = self.wrist_orientation(yaw)

        self.plan = StoredPlan(
            object_id=obj_id, xyz=xyz, approach_xyz=approach,
            made_at=time.monotonic(), trajectory=response.planned_trajectory,
            trajectory_start=response.trajectory_start, joint_names=tuple(traj.joint_names),
            chosen_backoff=backoff, chosen_height=height,
            chosen_side_offset=self.side_offset, chosen_yaw_deg=yaw,
            object_reference=obj, wrist_quaternion=wrist_quat,
            checkpoint_xyz=checkpoint_xyz, checkpoint_quat=checkpoint_quat,
            descent_trajectory=descent_preview)
        self.publish_plan()
        self.publish_markers()
        print(f'\nPLAN READY: {len(traj.points)} points; '+
              f'RViz: /display_planned_path (pre-grasp only).')
        if checkpoint_xyz is not None:
            print(f'CHECKPOINT: wrist first goes {self.approach_checkpoint_height*100:.0f} cm '
                  'ABOVE the grasp pose, then descends straight down onto it '
                  '(the descent is replanned from live joints and compared with the '
                  'RViz preview). Both stages are shown in RViz.')
        print(f'Inspect actual palm direction and clearances. '
              f'Plan expires after {self.max_plan_age:.0f}s.')
        print('If the object moves, the reviewed trajectory does NOT chase it. Replan for a new target.')
        print('Object, desired wrist, measured wrist and errors logged ONLY after successful execution.')
        print('REVIEW IN RViz: type execute to explicitly APPROVE physical movement (no second prompt), '
              'or discard to reject it. The chosen plan is never executed automatically.')

    def publish_markers(self):
        if self.plan is None:
            return
        for marker_id, xyz, diameter, rgb in (
            (0, self.plan.xyz, 0.035, (1.0, 0.35, 0.0)),
            (1, self.plan.approach_xyz, 0.045, (0.1, 0.95, 0.25)),
        ):
            m = Marker()
            m.header.frame_id = 'pelvis'
            m.ns = 'karis_object_review'
            m.id = marker_id
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose.position.x, m.pose.position.y, m.pose.position.z = xyz
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = diameter
            m.color.r, m.color.g, m.color.b = rgb
            m.color.a = 0.9
            self.marker_pub.publish(m)

        if self.plan.checkpoint_xyz is not None:
            m = Marker()
            m.header.frame_id = 'pelvis'
            m.ns = 'karis_object_review'
            m.id = 5
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            (m.pose.position.x, m.pose.position.y,
             m.pose.position.z) = self.plan.checkpoint_xyz
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = 0.040
            m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.75, 0.1, 0.9
            self.marker_pub.publish(m)

        # Remove V8's always-down GREEN marker if RViz remains open across upgrades.
        old_arrow = Marker()
        old_arrow.header.frame_id = 'pelvis'
        old_arrow.ns = 'karis_desired_wrist_axis'
        old_arrow.id = 2
        old_arrow.action = Marker.DELETE
        self.marker_pub.publish(old_arrow)

        # Visualize ACTUAL target axes (computed from goal quaternion), not
        # a hard-coded downward arrow. GREEN = wrist +Y; BLUE = nominal
        # hand-facing/palm normal, which may be wrist -Y for the left hand.
        from geometry_msgs.msg import Point
        wx, wy, wz = self.plan.approach_xyz
        qx, qy, qz, qw = self.plan.wrist_quaternion
        # R(q) @ [0, 1, 0] : desired +Y expressed in pelvis.
        plus_y = (2 * (qx*qy - qz*qw),
                  1 - 2 * (qx*qx + qz*qz),
                  2 * (qy*qz + qx*qw))
        down_sign = -1 if self.palm_axis_name() == '-Y' else 1
        for idx, direction, rgb, namespace in (
            (2, plus_y, (0.0, 1.0, 0.0), 'karis_desired_wrist_plus_y'),
            (3, tuple(down_sign*v for v in plus_y), (0.0, 0.6, 1.0),
             'karis_nominal_palm_direction'),
        ):
            m = Marker()
            m.header.frame_id = 'pelvis'
            m.ns = namespace
            m.id = idx
            m.type = Marker.ARROW
            m.action = Marker.ADD
            m.pose.orientation.w = 1.0
            m.points = [Point(x=wx, y=wy, z=wz),
                        Point(x=wx + direction[0] * 0.085,
                              y=wy + direction[1] * 0.085,
                              z=wz + direction[2] * 0.085)]
            m.scale.x, m.scale.y, m.scale.z = 0.008, 0.018, 0.022
            m.color.r, m.color.g, m.color.b = rgb
            m.color.a = 0.9
            self.marker_pub.publish(m)

    def publish_plan(self):
        if self.plan is None:
            return
        display = DisplayTrajectory()
        display.trajectory_start = self.plan.trajectory_start
        display.trajectory = [self.plan.trajectory]
        if self.plan.descent_trajectory is not None:
            display.trajectory.append(self.plan.descent_trajectory)
        # Keep publishing during discovery and RViz transport startup.
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            self.display_pub.publish(display)
            rclpy.spin_once(self.node, timeout_sec=0.2)

    def execution_setting(self):
        client = self.service(GetParameters, '/move_group/get_parameters')
        req = GetParameters.Request()
        req.names = ['allow_trajectory_execution']
        reply = future_result(self.node, client.call_async(req), 8.0, 'execution setting')
        if len(reply.values) != 1 or reply.values[0].type != 1:
            raise RuntimeError('Cannot verify /move_group allow_trajectory_execution Boolean')
        return bool(reply.values[0].bool_value)

    def valid_at_selected_waypoints(self):
        # Recheck the collision scene before execution. This checks the
        # represented geometry; unknown tables/objects cannot be validated.
        client = self.service(GetStateValidity, '/check_state_validity')
        jt = self.plan.trajectory.joint_trajectory
        n = len(jt.points)
        sample_ids = sorted({round(i * (n - 1) / min(n - 1, 19))
                             for i in range(min(n, 20))}) if n > 1 else [0]
        for i in sample_ids:
            req = GetStateValidity.Request()
            req.group_name = f'{self.arm}_arm'
            req.robot_state.is_diff = True
            js = req.robot_state.joint_state
            js.name = list(jt.joint_names)
            js.position = list(jt.points[i].positions)
            answer = future_result(self.node, client.call_async(req), 5.0,
                                   f'collision check waypoint {i}')
            if not answer.valid:
                hits = [f'{c.contact_body_1}/{c.contact_body_2}' for c in list(answer.contacts)[:3]]
                raise RuntimeError(f'Planning scene collision/invalid state at waypoint {i}: {hits}')
        print(f'Rechecked {len(sample_ids)} trajectory waypoints against current MoveIt scene.')

    def verify_execute(self):
        if self.plan is None:
            raise RuntimeError('No stored plan. First enter an object ID (or plan OBJECT_ID).')
        elapsed = time.monotonic() - self.plan.made_at
        if elapsed > self.max_plan_age:
            self.plan = None
            raise RuntimeError(f'Plan expired ({elapsed:.0f}s). Create a fresh plan.')
        if not self.execution_setting():
            raise RuntimeError('/move_group allow_trajectory_execution is FALSE. '
                               'Plan-only preview works, but physical execution is blocked.')

        obj, xyz = self.find_object(self.plan.object_id)
        moved = math.dist(xyz, self.plan.xyz)
        if moved > 0.02:
            self.plan = None
            raise RuntimeError(f'Object moved {moved*1000:.1f}mm (>20mm); plan discarded. Replan.')

        state = self.measured_state()
        measured = dict(zip(state.name, state.position))
        trajectory = self.plan.trajectory.joint_trajectory
        first = dict(zip(trajectory.joint_names, trajectory.points[0].positions))
        first_error = max(abs(measured[j] - first[j]) for j in self.joints)
        print(f'Start state max arm-joint mismatch: {first_error:.4f} rad')
        if first_error > self.max_start_error:
            self.plan = None
            raise RuntimeError('Robot moved since planning; discarded stale trajectory. Replan.')
        self.valid_at_selected_waypoints()
        if self.plan.descent_trajectory is not None:
            self.check_trajectory_waypoints(self.plan.descent_trajectory,
                                            label='approach/descent preview')
        if time.monotonic() - self.plan.made_at > self.max_plan_age:
            self.plan = None
            raise RuntimeError('Plan expired during revalidation. Replan.')

    def wrist_tf_latest(self):
        """Return latest measured robot-state-publisher TF pose, or None."""
        link=f'{self.arm}_wrist_yaw_link'
        if not self.tf_buffer.can_transform('pelvis',link,Time()):
            return None
        tf=self.tf_buffer.lookup_transform('pelvis',link,Time())
        s=tf.header.stamp
        if s.sec == 0 and s.nanosec == 0:
            return None
        now_ns=self.node.get_clock().now().nanoseconds
        stamp_ns=s.sec*1_000_000_000+s.nanosec
        age=(now_ns-stamp_ns)*1e-9
        if age > 0.65 or age < -0.30:
            return None
        t=tf.transform.translation
        q=tf.transform.rotation
        xyz=(t.x,t.y,t.z)
        quat=(q.x,q.y,q.z,q.w)
        if not all(math.isfinite(v) for v in (*xyz,*quat)):
            return None
        return xyz,quat,s,stamp_ns

    def check_measurement_available(self):
        """Fail closed before motor motion if no current wrist TF is visible."""
        deadline=time.monotonic()+3.0
        while time.monotonic()<deadline:
            rclpy.spin_once(self.node,timeout_sec=0.12)
            if self.wrist_tf_latest() is not None:
                return
        raise RuntimeError('Fresh wrist TF (pelvis -> wrist_yaw_link) unavailable. '
                           'Cannot promise an actual-pose accuracy log; execution not requested.')

    def measured_wrist_after_execution(self, finished_ros_ns):
        """Sample fresh post-execution TF poses, report median X/Y/Z and last quaternion."""
        samples=[]
        seen=set()
        deadline=time.monotonic()+5.0
        # Allow robot-state-publisher and controller feedback to settle.
        settled_at=time.monotonic()+0.35
        while time.monotonic()<deadline:
            rclpy.spin_once(self.node,timeout_sec=0.10)
            if time.monotonic()<settled_at:
                continue
            current=self.wrist_tf_latest()
            if current is None:
                continue
            xyz,quat,stamp,stamp_ns=current
            # Reject TF samples from before execution finished, even if
            # they are still discoverable in the TF cache.
            if stamp_ns < finished_ros_ns or stamp_ns in seen:
                continue
            seen.add(stamp_ns)
            samples.append((xyz,quat,stamp))
            if len(samples)>=7:
                break
        if len(samples)<4:
            raise RuntimeError('MoveIt execution succeeded, but fewer than 4 fresh '
                               'post-execution wrist TF samples arrived. Accuracy not logged.')
        xyz=tuple(median(s[0][idx] for s in samples) for idx in range(3))
        last_quat=samples[-1][1]
        stamp=samples[-1][2]
        return xyz,last_quat,stamp,len(samples)

    def execute(self, approval_command='execute'):
        if self.arm == 'left' and self.left_palm_axis == 'plus-y':
            print('LEFT ARM EXECUTION BLOCKED: plus-y is the legacy V8 orientation '
                  'associated with the observed upside-down left hand. '
                  'Use --left-palm-axis minus-y instead and review in RViz.')
            return False
        if self.arm == 'left' and not self.allow_left_execution:
            print('LEFT ARM EXECUTION BLOCKED: this run was started with '
                  '--no-allow-left-execution. Restart without that flag to enable execution.')
            return False
        self.verify_execute()
        if self.plan is None:
            return False
        obj_id = self.plan.object_id
        print(f'\nPHYSICAL MOVEMENT AUTHORIZED BY {approval_command}.')
        print('Operator must review the available RViz plan and clear the area '
              'BEFORE approving physical motion; VR/XR cannot own the arms simultaneously.')
        print(f'Wrist palm-facing direction: {self.palm_axis_name()} (model-based assumption).')
        print(f'Chosen wrist geometry: backoff={self.plan.chosen_backoff:.3f}m '
              f'side-offset={self.plan.chosen_side_offset:+.4f}m '
              f'height={self.plan.chosen_height:.3f}m '
              f'yaw={self.plan.chosen_yaw_deg:+.0f}deg (uncalibrated TCP).')
        print('This is the approach trajectory; the calling pick sequence '
              'performs the grasp/lift afterward.')
        # Typing 'execute' is the separate explicit human approval; do NOT
        # silently auto-run from object selection. Keep all live preflight checks.
        print(f'Executing approved plan for {obj_id} after final live-state checks...')
        # Recheck the start immediately before sending the goal.
        measured = self.measured_state(timeout=3.0)
        q = dict(zip(measured.name, measured.position))
        jt = self.plan.trajectory.joint_trajectory
        first = dict(zip(jt.joint_names, jt.points[0].positions))
        if max(abs(q[j] - first[j]) for j in self.joints) > self.max_start_error:
            self.plan = None
            raise RuntimeError('Arm moved since planning. Execution canceled.')
        if time.monotonic() - self.plan.made_at > self.max_plan_age:
            self.plan = None
            raise RuntimeError('Plan expired before execution. Execution canceled.')

        self.check_measurement_available()

        action = ActionClient(self.node, ExecuteTrajectory, '/execute_trajectory')
        if not action.wait_for_server(timeout_sec=8.0):
            raise RuntimeError('MoveIt /execute_trajectory action unavailable')
        goal = ExecuteTrajectory.Goal()
        # Exactly the same trajectory shown in RViz, NOT a replanned trajectory.
        executing_plan = self.plan
        goal.trajectory = self.rebase_arm_trajectory(executing_plan.trajectory, 'approach')
        if executing_plan.checkpoint_xyz is not None:
            # The descent is replanned from the live joints, so the checkpoint
            # needs no precise wrist correction (saves its settle/correct time).
            try:
                with open(LOOSE_GOAL_FLAG, 'w') as f:
                    f.write(str(time.time()))
                print('Checkpoint: loose goal check (no wrist correction there).')
            except OSError as exc:
                print(f'Checkpoint: loose-goal flag not written ({exc}).')
        else:
            # This approach ends at the grasp: keep the precise wrist feedback.
            self.set_loose_goal(executing_plan.trajectory, 'approach', strict=True)
        print('Sending reviewed trajectory to /execute_trajectory ...')
        execution_started_at = time.monotonic()
        handle = future_result(self.node, action.send_goal_async(goal), 10.0, 'execution goal')
        self.plan = None  # one-shot: prevent replaying the same motion
        if not handle.accepted:
            raise RuntimeError('MoveIt rejected execution goal')
        print('Execution accepted. Monitor the robot and be ready to use its physical stop.')
        try:
            wrapped = future_result(self.node, handle.get_result_async(), 180.0,
                                    'execution result')
        except KeyboardInterrupt:
            print('Requesting execution cancellation; use physical stop if needed.')
            future_result(self.node, handle.cancel_goal_async(), 5.0, 'cancel')
            raise
        elapsed = time.monotonic() - execution_started_at
        code = int(wrapped.result.error_code.val)
        action_status = int(wrapped.status)
        print(f'Execution finished: MoveIt error_code={code} '
              f'(1=SUCCESS); action_status={action_status} '
              f'(4=SUCCEEDED); elapsed={elapsed:.2f}s including action overhead')
        # A successful MoveIt action is NECESSARY but not sufficient to log
        # measured accuracy. We also require recent, post-completion wrist TF.
        if code != 1 or action_status != GoalStatus.STATUS_SUCCEEDED:
            print('No execution-accuracy data logged: MoveIt execution did not report SUCCESS.')
            return False
        if executing_plan.checkpoint_xyz is not None:
            try:
                self.descend_from_checkpoint(executing_plan)
            except RuntimeError as exc:
                if 'timeout' in str(exc):
                    raise  # unknown physical outcome: caller must not auto-retry
                print(f'APPROACH STOPPED after the checkpoint: {exc}. The arm is above '
                      'the object, the hand is open and nothing was grasped. '
                      'Re-plan (pick OBJECT_ID) to try again.')
                return False
        try:
            finished_ros_ns=self.node.get_clock().now().nanoseconds
            xyz,quat,stamp,n_samples=self.measured_wrist_after_execution(finished_ros_ns)
            csv_path,svg_path,row=append_execution_accuracy(
                self.goal_log,executing_plan,self.arm,xyz,quat,stamp)
        except (RuntimeError,OSError,ValueError,KeyError) as exc:
            print(f'WARNING: MoveIt execution succeeded, but final TF measurement/logging '
                  f'failed: {exc}. Do not replay motion just to repair the log.')
            return True  # Motion succeeded; do not retry solely because logging failed.
        print(f'\n=== EXECUTION ACCURACY (pelvis -> {self.arm}_wrist_yaw_link) ===')
        print(f'  KARIS object: {executing_plan.xyz}')
        print(f'  Desired wrist: {executing_plan.approach_xyz}')
        print(f'  Actual TF wrist (median of {n_samples} post-execution readings): '
              f'({xyz[0]:+.5f}, {xyz[1]:+.5f}, {xyz[2]:+.5f}) m')
        print(f"  Error actual-desired: X={float(row['error_x_mm']):+.2f} mm, "
              f"Y={float(row['error_y_mm']):+.2f} mm, "
              f"Z={float(row['error_z_mm']):+.2f} mm")
        print(f"  Total 3D error={row['error_3d_mm']} mm; "
              f"orientation={row['rotation_error_deg']} deg")
        print('  IMPORTANT: Wrist TF is computed from joint feedback + model, '
              'not independent physical tracking.')
        print(f'EXECUTION ACCURACY CSV: {csv_path}')
        log_event('pick_accuracy', object_xyz=list(executing_plan.xyz),
                  desired=list(executing_plan.approach_xyz),
                  desired_quat=list(executing_plan.wrist_quaternion),
                  actual=list(xyz), actual_quat=list(quat),
                  err_mm=[float(row['error_x_mm']), float(row['error_y_mm']),
                          float(row['error_z_mm'])],
                  err_3d_mm=float(row['error_3d_mm']),
                  rot_err_deg=float(row['rotation_error_deg']))
        print(f'EXECUTION ERROR BULLSEYE SVG: {svg_path}')
        html_path=Path(csv_path).with_name(Path(csv_path).stem+'_3d.html')
        if html_path.exists():
            print(f'INTERACTIVE 3D ERROR VIEW: {html_path}')
        print(f"  Within 5 mm 3D target: {'YES' if float(row['error_3d_mm']) <= 5.0 else 'NO'} "
              '(measurement after execution; NOT a motion abort criterion)')
        return True

    # ---- Two-stage manually selected pick and place ----

    def check_arm_execution_allowed(self):
        if self.arm == 'left' and (self.left_palm_axis == 'plus-y' or
                                   not self.allow_left_execution):
            raise RuntimeError('Left-arm physical execution is disabled by the '
                               'selected palm orientation / execution option.')
        if not self.execution_setting():
            raise RuntimeError('/move_group allow_trajectory_execution is FALSE.')

    def prepare_pick(self, object_id):
        """Preview a chosen live object; never pick another object while holding one."""
        if self.carry is not None:
            raise RuntimeError('An object may already be held. Finish or manually '
                               'recover the previous pick before choosing another.')
        self.pick_target = None
        self.placement = None
        self.load_srdf_states()
        self.service(GetCartesianPath, '/compute_cartesian_path', timeout=5.0)
        self.check_pick_placeable(object_id)
        self.remember_slots()
        self.make_plan(object_id)
        cls = self.normalized_class(self.plan.object_reference.class_name)
        if cls != 'ratblockchamfer':
            self.plan = None
            raise RuntimeError('This kitting grasp uses ratblock-specific SRDF hand '
                               'poses. Only ratblock_chamfer has been validated.')
        self.pick_target = object_id
        print(f'PICK READY for {object_id}. Review approach trajectory in RViz. '
              f'Type execute_pick to grasp and lift {self.lift_height*100:.0f} cm, '
              'execute_pp for the complete ratblock_chamfer cycle, or discard.')

    def execute_pick(self, auto_continue=False):
        """Complete the existing grip sequence; stop after the configured vertical lift."""
        if self.plan is None:
            raise RuntimeError('No selected object. Enter OBJECT_ID or pick OBJECT_ID first.')
        if self.carry is not None:
            raise RuntimeError('Cannot pick while an object may already be held.')
        # A bare OBJECT_ID retains the original plan-only preview behavior,
        # but its stored plan can also be explicitly approved by execute_pick.
        if self.pick_target is None:
            if self.normalized_class(self.plan.object_reference.class_name) != 'ratblockchamfer':
                raise RuntimeError('Only ratblock_chamfer has validated grip poses.')
            self.pick_target = self.plan.object_id
            self.load_srdf_states()
            self.service(GetCartesianPath, '/compute_cartesian_path', timeout=5.0)
        self.check_arm_execution_allowed()
        object_id = self.pick_target
        expected_class = self.normalized_class(self.plan.object_reference.class_name)
        self.pick_target = None  # The explicit approval is one-shot.
        self.load_srdf_states()
        picked_xyz = None
        lift_hint = None
        picked_obj_yaw = None
        picked_part_yaw_raw = None
        picked_part_quat = None
        for trial in range(1, self.max_step_attempts + 1):
            print(f'PICK: reviewed approach attempt {trial}/{self.max_step_attempts}')
            try:
                if trial > 1:
                    self.make_plan(object_id)
                if self.normalized_class(self.plan.object_reference.class_name) != expected_class:
                    raise RuntimeError('Object class changed since selected; stopping.')
                picked_xyz = self.plan.xyz
                lift_hint = self.plan.checkpoint_quat
                _rpy = object_rpy_deg(self.plan.object_reference)
                picked_obj_yaw = (None if _rpy is None else fold_yaw_deg(
                    _rpy[2] - self.yaw_reference_deg, self.yaw_period_deg))
                picked_part_yaw_raw = None if _rpy is None else _rpy[2]
                _o = self.plan.object_reference.pose.orientation
                picked_part_quat = (None if _rpy is None else
                                    (float(_o.x), float(_o.y), float(_o.z), float(_o.w)))
                if self.execute(approval_command=('execute_pp' if auto_continue else
                                                  'execute_pick')):
                    break
            except RuntimeError as exc:
                if ('execution result: timeout' in str(exc) or
                        'execution goal: timeout' in str(exc)):
                    raise RuntimeError('Approach outcome unknown; no automatic retry.') from exc
                print(f'PICK: approach failed: {exc}')
            if trial < self.max_step_attempts:
                print('PICK: replanning from live feedback before retry ...')
        else:
            print('PICK STOPPED before hand closure.')
            return False

        if not self.run_named_step(f'{self.arm}_hand', 'pre_grip_ratblock'):
            return False
        # Set the uncertain-carry state BEFORE sending a closing-hand command.
        # A hand controller may time out after physically closing the fingers.
        self.carry = CarriedObject(object_id, expected_class, picked_xyz,
                                   (0.0, 0.0, 0.0),
                                   self.wrist_orientation(0.0), 'grasp_unknown',
                                   pickup_object_yaw_deg=picked_obj_yaw,
                                   pickup_part_yaw_raw_deg=picked_part_yaw_raw,
                                   pickup_part_quat=picked_part_quat)
        if not self.run_named_step(f'{self.arm}_hand', 'grip_ratblock'):
            print('Grip outcome uncertain. Do not send another pick; inspect '
                  'the hand and recover the object manually.')
            return False
        self.carry.status = 'grasped'
        try:
            grasp_wrist, grasp_quat = self.fresh_wrist()
            self.carry.wrist_to_object_offset = tuple(
                grasp_wrist[i] - picked_xyz[i] for i in range(3))
            self.carry.wrist_quaternion = grasp_quat
            self.lift_with_fallbacks(grasp_wrist, grasp_quat,
                                     preferred_quat=lift_hint)
        except RuntimeError as exc:
            print(f'PICK STOPPED after grip: {exc}. Do not repeat pick or release '
                  'automatically; inspect the robot and object.')
            return False
        self.carry.status = 'lifted'
        if auto_continue:
            print(f'PICK COMPLETE: {object_id} lifted. Continuing to the '
                  'preselected matching ratblock_chamfer hole ...')
        else:
            print(f'PICK COMPLETE: {object_id} lifted. Now use list, then '
                  'place HOLE_ID and execute_place. Holding grip pose.')
        return True

    # ---- KARIS_INHAND_V1: measure where the part sits in the hand ------------
    def inhand_guess(self):
        """Part pose in the wrist frame as assumed today (grasp wrist minus the
        part pose seen before the pick, part yaw from the pick)."""
        rg = quat_to_matrix(self.carry.wrist_quaternion)
        p = mat_t_vec(rg, tuple(-v for v in self.carry.wrist_to_object_offset))
        part_q = getattr(self.carry, 'pickup_part_quat', None)
        if part_q is None:
            return p, None
        return p, karis_inhand.relative((0.0, 0.0, 0.0), self.carry.wrist_quaternion,
                                        (0.0, 0.0, 0.0), part_q)[1]

    def plan_show(self, roll_deg=None, part_xyz=None):
        """Plan only: lift the held part a little and turn the hand toward the
        camera. execute_show moves there, measures and comes back."""
        if self.carry is None or self.carry.status != 'lifted':
            raise RuntimeError('No completed lift. Pick a part first.')
        roll = SHOW_ROLL_DEG if roll_deg is None else float(roll_deg)
        if not math.isfinite(roll) or abs(roll) > 150.0:
            raise RuntimeError('show: roll must be within +/-150 deg')
        self.show_plan = None
        self.placement = None
        start_p, start_q = self.fresh_wrist()
        if roll_deg is None and part_xyz is None and self.arm in SHOW_JOINTS:
            # 2026-12-09: turning straight from the lift pose swept the hand into
            # the table -> go straight up first; the turn is planned from there.
            print('SHOW: the arm pose set in RViz (palm toward the head camera), '
                  f'after a straight raise of {SHOW_RAISE_M*100:.0f} cm.')
            if PICK_LIFT_INCLUDES_SHOW_RAISE:
                raise_p, raise_traj = start_p, None  # the pick lift went up already
            else:
                raise_p = (start_p[0], start_p[1], start_p[2] + SHOW_RAISE_M)
                raise_traj, _ = self.plan_cartesian_to('show/raise', raise_p, start_q,
                                                       min_partial=SHOW_RAISE_MIN_M)
            target = dict(SHOW_JOINTS[self.arm])
            msg = self.measured_state()
            now = dict(zip(msg.name, msg.position))
            travel = max(abs(target[j] - now[j]) for j in self.joints)
            self.show_plan = {'traj': raise_traj, 'made_at': time.monotonic(),
                              'roll': 'rviz', 'start_p': start_p, 'start_q': start_q,
                              'raise_p': raise_p, 'turn_joints': target, 'travel': travel}
            print(f'SHOW PLAN READY: raise {len(raise_traj.joint_trajectory.points) if raise_traj else 0} points '
                  f'straight up to z {raise_p[2]:+.3f}; then the turn (largest joint change '
                  f'about {travel:.2f} rad from here) is planned from the raised pose. '
                  'Type execute_show to raise, turn, measure and come back, or discard.')
            return
        target_q = karis_inhand.show_orientation(start_q, roll)
        guess_p, _ = self.inhand_guess()
        off = karis_inhand.rotate(target_q, guess_p)
        part = SHOW_PART_XYZ if part_xyz is None else tuple(float(v) for v in part_xyz)
        if not (0.25 <= part[0] <= 0.60 and -0.35 <= part[1] <= 0.10 and
                0.05 <= part[2] <= 0.30):
            raise RuntimeError('show: part position outside x 0.25..0.60, '
                               'y -0.35..0.10, z 0.05..0.30 m')
        target_p = tuple(part[i] - off[i] for i in range(3))
        print(f'SHOW: part shown at ({part[0]:+.3f}, {part[1]:+.3f}, '
              f'{part[2]:+.3f}), hand turned {roll:+.0f} deg about the forearm, '
              f'wrist at ({target_p[0]:+.3f}, {target_p[1]:+.3f}, {target_p[2]:+.3f}) pelvis.')
        traj, _ = self.plan_joint_space_wrist_target('show/turn', target_p, target_q)
        jt = traj.joint_trajectory
        first = dict(zip(jt.joint_names, jt.points[0].positions))
        last = dict(zip(jt.joint_names, jt.points[-1].positions))
        travel = max(abs(last[j] - first[j]) for j in self.joints)
        self.show_plan = {'traj': traj, 'made_at': time.monotonic(), 'roll': roll,
                          'start_p': start_p, 'start_q': start_q, 'travel': travel}
        print(f'SHOW PLAN READY: {len(jt.points)} points, largest joint change '
              f'{travel:.2f} rad. Type execute_show to turn, measure and turn back, '
              'or discard.')

    def collect_inhand(self, seconds):
        """In-hand samples: every fresh part pose near where the part should be,
        paired with the wrist pose at that moment."""
        guess_p, guess_q = self.inhand_guess()
        samples, seen = [], []
        last_msg = None
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.05)
            msg = self.object_msg
            if msg is None or msg is last_msg:
                continue
            last_msg = msg
            state = self.wrist_tf_latest()
            if state is None:
                continue
            wp, wq = state[0], state[1]
            expect, _ = karis_inhand.compose(wp, wq, guess_p, (0.0, 0.0, 0.0, 1.0))
            for obj in msg.objects:
                if not self.is_ratblock(obj) or not bool(getattr(obj, 'has_orientation', False)):
                    continue
                if float(getattr(obj, 'age_s', 0.0)) > 0.5:
                    continue
                pos = obj.pose.position
                p = (float(pos.x), float(pos.y), float(pos.z))
                dist = math.dist(p, expect)
                seen.append((obj.object_id, round(dist * 1000)))
                if dist > INHAND_GATE_M:
                    continue
                o = obj.pose.orientation
                q = (float(o.x), float(o.y), float(o.z), float(o.w))
                rel_p, rel_q = karis_inhand.relative(wp, wq, p, q)
                if guess_q is not None:
                    rel_q = karis_inhand.nearest_symmetric(rel_q, guess_q)
                samples.append((rel_p, rel_q, obj.object_id,
                                float(getattr(obj, 'confidence', float('nan')))))
        return samples, seen, guess_p, guess_q

    def execute_show(self, stay=False):
        plan = getattr(self, 'show_plan', None)
        if plan is None or self.carry is None or self.carry.status != 'lifted':
            raise RuntimeError('No show plan. Use show first.')
        self.show_plan = None  # one-shot
        self.check_arm_execution_allowed()
        if time.monotonic() - plan['made_at'] > self.max_plan_age:
            raise RuntimeError('Show plan expired. Run show again.')
        now_p, _ = self.fresh_wrist()
        if math.dist(now_p, plan['start_p']) > 0.02:
            raise RuntimeError('Wrist moved since the show plan; run show again.')
        traj = plan['traj']
        if traj is not None:
            self.validate_trajectory_start(traj, label='show/turn')
            self.check_trajectory_waypoints(traj, label='show/turn')
        self.check_measurement_available()
        raised_joints = None
        if 'raise_p' in plan:
            print('SHOW PHYSICAL MOVEMENT AUTHORIZED by execute_show: raise -> turn -> '
                  'measure -> turn back -> lower')
            if traj is not None and not self.execute_named_trajectory(traj, 'show/raise'):
                self.carry.status = 'show_unknown'
                print('SHOW STOPPED: the raise did not finish. Hand stays closed; '
                      'inspect the robot before any other motion.')
                return False
            msg = self.measured_state()
            raised_joints = {j: float(v) for j, v in zip(msg.name, msg.position)
                             if j in self.joints}
            try:
                with open(SHOW_RAISED_FILE, 'w') as f:
                    json.dump(raised_joints, f)
            except OSError as exc:
                print(f'SHOW: raised pose not saved ({exc}).')
            traj, _ = self.plan_joint_space_wrist_target(
                'show/turn', None, None, joint_target=dict(plan['turn_joints']))
            self.validate_trajectory_start(traj, label='show/turn')
            self.check_trajectory_waypoints(traj, label='show/turn')
        else:
            print('SHOW PHYSICAL MOVEMENT AUTHORIZED by execute_show: turn -> measure -> turn back')
        if not self.execute_named_trajectory(traj, 'show/turn'):
            self.carry.status = 'show_unknown'
            print('SHOW STOPPED: the turn did not finish. Hand stays closed; '
                  'inspect the robot before any other motion.')
            return False
        settle = time.monotonic() + SHOW_SETTLE_S
        while time.monotonic() < settle:
            rclpy.spin_once(self.node, timeout_sec=0.05)
        samples, seen, guess_p, guess_q = self.collect_inhand(SHOW_MEASURE_S)
        self.report_inhand(samples, seen, guess_p, guess_q, plan['roll'])
        if stay:
            print('SHOW COMPLETE: staying in the show pose (adjust it in RViz).')
            return True
        if not SHOW_RETURN and getattr(self.carry, 'inhand_p', None) is not None:
            # 2026-12-10: the place transfer starts from the raised pose (the
            # transfer straight from the show pose hit the table): back the way
            # the turn came, no lowering.
            if raised_joints is not None:
                wrist, quat = self.fresh_wrist()
                try:
                    up, _ = self.plan_cartesian_to(
                        'show/lift', (wrist[0], wrist[1], wrist[2] + SHOW_LIFT_M), quat,
                        min_partial=SHOW_LIFT_MIN_M)
                except RuntimeError as exc:
                    print(f'SHOW: cannot lift straight up ({exc}); back to the raised '
                          'pose instead.')
                    up, _ = self.plan_joint_space_wrist_target(
                        'show/up', None, None, joint_target=raised_joints)
                self.validate_trajectory_start(up, label='show/up')
                self.check_trajectory_waypoints(up, label='show/up')
                if not self.execute_named_trajectory(up, 'show/up'):
                    self.carry.status = 'show_unknown'
                    print('SHOW STOPPED on the way up. Hand stays closed; inspect the robot.')
                    return False
            print('SHOW COMPLETE: arm lifted; plan the place from here '
                  '(place HOLE_ID).')
            return True
        if not SHOW_RETURN:
            print('SHOW: no measurement, so going back to the lift pose as before.')
        if raised_joints is not None:
            back, _ =self.plan_joint_space_wrist_target('show/back', None, None,
                                                         joint_target=raised_joints)
        else:
            back, _ = self.plan_joint_space_wrist_target('show/back', plan['start_p'],
                                                         plan['start_q'])
        self.validate_trajectory_start(back, label='show/back')
        self.check_trajectory_waypoints(back, label='show/back')
        if not self.execute_named_trajectory(back, 'show/back'):
            self.carry.status = 'show_unknown'
            print('SHOW STOPPED on the way back. Hand stays closed; inspect the robot.')
            return False
        if raised_joints is not None:
            lower, _ = self.plan_cartesian_to('show/lower', plan['start_p'], plan['start_q'])
            self.validate_trajectory_start(lower, label='show/lower')
            if not self.execute_named_trajectory(lower, 'show/lower'):
                self.carry.status = 'show_unknown'
                print('SHOW STOPPED while lowering. Hand stays closed; inspect the robot.')
                return False
        back_p, _ = self.fresh_wrist()
        print(f'SHOW COMPLETE: back at the lift pose ({math.dist(back_p, plan["start_p"])*1000:.1f} mm '
              'away). The placement still uses the old grip offset.')
        return True

    def show_up(self):
        """From a 'stay' show pose back to the raised pose, the way the turn came."""
        self.check_arm_execution_allowed()
        with open(SHOW_RAISED_FILE) as f:
            target = {j: float(v) for j, v in json.load(f).items()}
        if set(target) != set(self.joints):
            raise RuntimeError('The saved raised pose does not match the arm joints.')
        up, _ = self.plan_joint_space_wrist_target('show/up', None, None, joint_target=target)
        self.validate_trajectory_start(up, label='show/up')
        self.check_trajectory_waypoints(up, label='show/up')
        ok = self.execute_named_trajectory(up, 'show/up')
        print('SHOW UP ' + ('COMPLETE.' if ok else 'STOPPED; inspect the robot.'))

    def report_inhand(self, samples, seen, guess_p, guess_q, roll):
        n_seen = len(seen)
        print(f'INHAND: {len(samples)} part poses near the hand '
              f'({n_seen} ratblock detections in {SHOW_MEASURE_S:.1f} s).')
        if not samples:
            near = sorted(seen, key=lambda s: s[1])[:3]
            print(f'INHAND: no usable measurement (closest detections, mm: {near}).')
            record = {'roll_deg': roll, 'samples': 0, 'closest_mm': near}
        else:
            s = karis_inhand.summarize([(x[0], x[1]) for x in samples])
            dp = [(s['p'][i] - guess_p[i]) * 1000 for i in range(3)]
            print(f'INHAND: part in the wrist frame x {s["p"][0]*1000:+.1f} y '
                  f'{s["p"][1]*1000:+.1f} z {s["p"][2]*1000:+.1f} mm '
                  f'(spread {s["spread_mm"]:.1f} mm, {s["spread_deg"]:.1f} deg, '
                  f'{s["n"]} samples, ids {sorted(set(x[2] for x in samples))}).')
            print(f'INHAND: vs the assumed grip: x {dp[0]:+.1f} y {dp[1]:+.1f} '
                  f'z {dp[2]:+.1f} mm' + (
                      f', turned {karis_inhand.angle_deg(s["q"], guess_q):.1f} deg'
                      if guess_q is not None else '') + '.')
            # Heading of the part's long axis with the hand palm-down at heading 0.
            palm = self.wrist_orientation(0.0)
            yaw, tilt = karis_inhand.x_axis_heading(karis_inhand.qmul(palm, s['q']))
            grip_err = ((yaw - 90.0) + 90.0) % 180.0 - 90.0
            print(f'INHAND: palm down, the part long axis is at {yaw:+.1f} deg '
                  f'(grip error {grip_err:+.1f} deg vs straight across), tilted '
                  f'{tilt:+.1f} deg.')
            record = {'roll_deg': roll, 'samples': s['n'], 'p_mm': [v*1000 for v in s['p']],
                      'q': s['q'], 'spread_mm': s['spread_mm'],
                      'spread_deg': s['spread_deg'], 'vs_guess_mm': dp,
                      'grip_error_deg': grip_err, 'tilt_deg': tilt,
                      'guess_mm': [v*1000 for v in guess_p]}
            self.carry_inhand = s
            self.carry.inhand_grip_err_deg = grip_err
            self.carry.inhand_p = tuple(s['p'])
        record.update({'time_utc': datetime.now(timezone.utc).isoformat(),
                       'object_id': self.carry.object_id,
                       'pickup_part_yaw_deg': self.carry.pickup_part_yaw_raw_deg})
        log_event('inhand', **record)
        try:
            with open(INHAND_LOG, 'a', encoding='utf-8') as f:
                f.write(json.dumps(record) + '\n')
        except OSError as exc:
            print(f'INHAND: log not written ({exc}).')

    def publish_placement_markers(self):
        if self.placement is None:
            return
        markers = [
            (30, self.placement.hole_xyz, 0.022, (0.1, 0.55, 1.0)),
            (31, self.placement.target_object_xyz, 0.018, (0.15, 0.95, 0.3)),
            (32, self.placement.target_wrist_xyz, 0.026, (1.0, 0.85, 0.15)),
        ]
        if self.placement.descent_trajectory is not None:
            markers.append((33, self.placement.travel_xyz, 0.030,
                            (1.0, 0.4, 0.2)))
        else:
            # Clear an above-hole marker if a previous staged preview left one.
            delete = Marker()
            delete.header.frame_id = 'pelvis'
            delete.ns = 'karis_kitting_manual_place'
            delete.id = 33
            delete.action = Marker.DELETE
            self.marker_pub.publish(delete)
        for mid, xyz, diameter, rgb in markers:
            mark = Marker()
            mark.header.frame_id = 'pelvis'
            mark.ns = 'karis_kitting_manual_place'
            mark.id = mid
            mark.type = Marker.SPHERE
            mark.action = Marker.ADD
            mark.pose.position.x, mark.pose.position.y, mark.pose.position.z = xyz
            mark.pose.orientation.w = 1.0
            mark.scale.x = mark.scale.y = mark.scale.z = diameter
            mark.color.r, mark.color.g, mark.color.b = rgb
            mark.color.a = 0.88
            self.marker_pub.publish(mark)

    def hole_matches_object_class(self, hole, object_class):
        """Match a centre-mode tray hole by class, or by its KARIS ID prefix.

        KARIS may use a generic class_name for holes but retain the specific
        type in object_id. This same rule supports both manual placement and
        preselection for the automatic ratblock_chamfer cycle.
        """
        if str(getattr(hole, 'mode', '')).lower() != 'empty':
            return False
        expected = self.normalized_class(object_class) + 'hole'
        return (self.normalized_class(hole.class_name) == expected or
                self.normalized_class(hole.object_id).startswith(expected))

    def hole_or_remembered(self, hole_id):
        """The live matching hole, or - when the arm hides it - the one seen
        before the pick (KARIS_STEADY_PLACE_V1 memory, at most
        STEADY_SLOT_MAX_AGE_S old). Returns (hole, xyz, remembered).
        After the in-hand look the hand covers the tray, so the remembered hole
        is used whenever there is one."""
        kept = getattr(self, 'slot_hole_memory', {}).get(hole_id)
        _, when = getattr(self, 'slot_memory', {}).get(hole_id, (None, 0.0))
        if (self.looked_at_part() and kept is not None
                and self.hole_matches_carried_object(kept)
                and time.monotonic() - when <= STEADY_SLOT_MAX_AGE_S):
            p = kept.pose.position
            print(f'STEADY: after the look, using {hole_id} as seen '
                  f'{time.monotonic() - when:.0f} s ago, before the pick.')
            return kept, (float(p.x), float(p.y), float(p.z)), True
        try:
            hole, xyz = self.find_object(hole_id)
            if self.hole_matches_carried_object(hole):
                return hole, xyz, False
            why = f'mode={hole.mode!r}'
        except RuntimeError as exc:
            hole, why = None, str(exc)
        kept = getattr(self, 'slot_hole_memory', {}).get(hole_id)
        _, when = getattr(self, 'slot_memory', {}).get(hole_id, (None, 0.0))
        if (kept is not None and self.hole_matches_carried_object(kept)
                and time.monotonic() - when <= STEADY_SLOT_MAX_AGE_S):
            p = kept.pose.position
            print(f'STEADY: {hole_id} is hidden now ({why}); using the one seen '
                  f'{time.monotonic() - when:.0f} s ago, before the pick.')
            return kept, (float(p.x), float(p.y), float(p.z)), True
        if hole is None:
            raise RuntimeError(why)
        raise RuntimeError(f'{hole_id}: detected class={hole.class_name!r} '
                           f'mode={hole.mode!r}, but the held part requires '
                           f'a matching {self.carry.class_name}_hole detection, and '
                           'none was remembered before the pick. Choose the matching '
                           'tray-hole ID from list.')

    def looked_at_part(self):
        return (self.carry is not None
                and getattr(self.carry, 'inhand_p', None) is not None)

    def hole_matches_carried_object(self, hole):
        return (self.carry is not None and
                self.hole_matches_object_class(hole, self.carry.class_name))

    def select_ratblock_chamfer_hole(self):
        """Choose exactly one fresh matching hole before any automatic motion."""
        msg = self.new_objects()
        if msg.header.frame_id != 'pelvis':
            raise RuntimeError('Cannot select automatic hole: KARIS frame is not pelvis.')
        matches = []
        for obj in msg.objects:
            if not self.hole_matches_object_class(obj, 'ratblock_chamfer'):
                continue
            age = float(getattr(obj, 'age_s', math.nan))
            if not math.isfinite(age) or not 0.0 <= age <= 2.0:
                continue
            p = obj.pose.position
            xyz = (float(p.x), float(p.y), float(p.z))
            if all(math.isfinite(v) for v in xyz):
                matches.append((obj.object_id, xyz))
        if not matches:
            raise RuntimeError('execute_pp: no fresh centre-mode '
                               'ratblock_chamfer_hole found. No movement requested. '
                               'Use list to inspect detections.')
        if len(matches) != 1:
            ids = ', '.join(x[0] for x in matches)
            raise RuntimeError(f'execute_pp: {len(matches)} matching holes ({ids}); '
                               'automatic selection is ambiguous. No movement requested. '
                               'Use separate pick/place commands instead.')
        return matches[0]

    def execute_pp(self):
        """One approval for ratblock_chamfer pick -> lift -> direct place -> release.

        The destination is identified BEFORE picking, but the transfer path
        cannot be planned until the actual lifted wrist/object offset is known.
        Therefore the transfer path has no separate operator preview/approval.
        Keep the workspace clear and physically supervise the entire cycle.
        """
        if self.carry is not None:
            raise RuntimeError('execute_pp cannot start: a part may already be held. '
                               'Recover/finish the existing cycle first.')
        if self.plan is None:
            raise RuntimeError('execute_pp needs a reviewed pickup plan. '
                               'First use pick OBJECT_ID.')
        if self.pick_target is not None and self.plan.object_id != self.pick_target:
            raise RuntimeError('Pickup selection changed; use pick OBJECT_ID again.')
        part_class = self.normalized_class(self.plan.object_reference.class_name)
        if part_class != 'ratblockchamfer':
            raise RuntimeError('execute_pp is currently limited to ratblock_chamfer.')
        # Do not start physical pickup if its matching destination is missing
        # or ambiguous. Pin the unique hole ID instead of selecting one later.
        hole_id, hole_xyz = self.select_ratblock_chamfer_hole()
        part_id = self.plan.object_id
        print(f'execute_pp: selected {part_id} -> {hole_id} '
              f'at hole center {hole_xyz} (pelvis).')
        print('execute_pp AUTHORISED: pick, grip, lift, auto-plan the placement '
              '(via its checkpoint above the hole) and release WITHOUT an '
              'additional prompt.')
        print('WARNING: placement is planned only after pickup, so its full '
              'joint-space path cannot be inspected before execute_pp. '
              'Operator must supervise and be ready to stop physical motion.')
        if not self.execute_pick(auto_continue=True):
            print('execute_pp STOPPED during pickup. No automatic place requested.')
            return False
        # Recheck the exact destination recorded before pickup; never silently
        # switch to a different hole if the tracker renumbers or moves it.
        try:
            hole, live_xyz = self.find_object(hole_id)
            if not self.hole_matches_carried_object(hole):
                raise RuntimeError('Selected hole is no longer the matching '
                                   'centre-mode ratblock_chamfer_hole.')
            moved = math.dist(live_xyz, hole_xyz)
            if moved > 0.020:
                raise RuntimeError(f'Selected hole shifted {moved*1000:.1f} mm '
                                   'since cycle approval (>20 mm).')
            self.plan_place(hole_id, auto_continue=True)
        except (RuntimeError, ValueError) as exc:
            print(f'execute_pp STOPPED after pickup: {exc} Hand remains closed; '
                  'the part may be held. Use list/place/execute_place to recover '
                  'under supervision, or recover manually.')
            return False
        success = self.execute_place(approval_command='execute_pp')
        if success:
            print(f'execute_pp COMPLETE: {part_id} -> {hole_id}; hand opened. '
                  'Physical seating is not independently confirmed.')
        else:
            print('execute_pp STOPPED during placement/release. Inspect robot '
                  'and object before further movement.')
        return success

    def resolve_place_alignment(self, hole, hole_id, align_id=None):
        """Pick the object whose yaw the release wrist yaw is aligned with.

        Order: explicit ID (command or --place-align-object) -> the single fresh
        detection with mode 'slots' (e.g. bricka_1) -> the hole's own orientation.
        Returns (label, yaw_deg or None, object_id or None).
        """
        align_id = align_id or self.place_align_object
        if align_id:
            obj, _ = self.find_object(align_id)
            rpy = object_rpy_deg(obj)
            if rpy is None:
                raise RuntimeError(f'{align_id}: no valid orientation to align the '
                                   'wrist with. Choose another object or use '
                                   '--no-align-place-yaw.')
            return align_id, rpy[2], align_id
        tray = getattr(self, 'tray_memory', None)
        if (self.looked_at_part() and tray is not None
                and time.monotonic() - tray[2] <= STEADY_SLOT_MAX_AGE_S):
            print(f'STEADY: after the look, using the tray angle seen before the pick '
                  f'({tray[0]} yaw {tray[1]:+.1f} deg).')
            # No live re-check of the tray angle at execute (it is covered).
            return f'{tray[0]} (remembered)', tray[1], None
        msg = self.new_objects()
        slots = []
        for o in msg.objects:
            if str(getattr(o, 'mode', '')).lower() != 'slots':
                continue
            age = float(getattr(o, 'age_s', math.nan))
            if math.isfinite(age) and 0.0 <= age <= 2.0 and object_rpy_deg(o) is not None:
                slots.append(o)
        if len(slots) == 1:
            return slots[0].object_id, object_rpy_deg(slots[0])[2], slots[0].object_id
        if len(slots) > 1:
            ids = ', '.join(o.object_id for o in slots)
            raise RuntimeError(f'{len(slots)} slot objects with orientation ({ids}); '
                               'choose one: place HOLE_ID align OBJECT_ID')
        rpy = object_rpy_deg(hole)
        if rpy is not None:
            return f'{hole_id} (hole orientation)', rpy[2], None
        return None, None, None

    def plan_place(self, hole_id, auto_continue=False, align_id=None):
        """Preview direct release-pose transfer (or optional staged mode); no motion.

        The release wrist yaw is aligned with the slot object's yaw (see
        resolve_place_alignment) so the held part is straight in the slot.
        """
        if self.carry is None or self.carry.status != 'lifted':
            raise RuntimeError('No completed lift. Run pick OBJECT_ID and '
                               'execute_pick successfully first.')
        self.placement = None
        hole, hole_xyz, _ = self.hole_or_remembered(hole_id)
        if PLACE_LEARN:
            place_learn_check_hole(hole_xyz)
        current_wrist, _ = self.fresh_wrist()
        object_target, _, _ = placement_waypoints(
            current_wrist, hole_xyz, self.carry.wrist_to_object_offset,
            self.release_clearance, self.lift_height)

        # KARIS_STEADY_PLACE_V1: the slot as seen before the pick (the raised arm
        # covers part of the tray). The moved-tray checks keep using the live one.
        xy, when = getattr(self, 'slot_memory', {}).get(hole_id, (None, 0.0))
        if xy is not None and time.monotonic() - when > STEADY_SLOT_MAX_AGE_S:
            xy = None
        # After the look the hand covers the tray: the remembered slot always wins.
        limit = math.inf if self.looked_at_part() else STEADY_SLOT_LIMIT_M
        steady_xy, used, dist = karis_reach.steady(xy, object_target, limit)
        object_target = (steady_xy[0], steady_xy[1], object_target[2])
        aimed_hole = (steady_xy[0], steady_xy[1], hole_xyz[2])
        if dist is not None:
            print(f'STEADY: slot is {dist*1000:.1f} mm from its position before the pick; '
                  f'using the {"remembered" if used else "LIVE"} one.')

        # The placement offset turns with the hand: added per heading below.
        slot_target = object_target

        pickup_yaw_deg = quat_to_rpy_deg(self.carry.wrist_quaternion)[2]

        # ---- release wrist yaw ------------------------------------------------
        align_label = align_obj_id = align_ref_yaw = None
        place_yaw = 0.0
        if self.align_place_yaw:
            align_label, align_ref_yaw, align_obj_id = self.resolve_place_alignment(
                hole, hole_id, align_id)
        if align_ref_yaw is not None:
            target_yaw = fold_yaw_deg(align_ref_yaw - self.yaw_reference_deg,
                                      self.yaw_period_deg)
            # How the hand was rotated relative to the part when it was grasped
            # (0 unless the pickup yaw was clamped); the same relative rotation
            # is kept so the PART ends up aligned with the slot.
            if self.carry.pickup_object_yaw_deg is None:
                rel = 0.5
            else:
                rel = fold_yaw_deg(pickup_yaw_deg - self.carry.pickup_object_yaw_deg, 360.0)
            wanted = target_yaw + rel
            place_yaw = max(-self.max_place_yaw_deg, min(self.max_place_yaw_deg, wanted))
            print(f'PLACE: aligning with {align_label}: object yaw {align_ref_yaw:+.1f} deg '
                  f'(folded {target_yaw:+.1f}), hand-vs-part offset from pickup {rel:+.1f} deg '
                  f'-> wrist yaw {wanted:+.1f} deg.')
            if abs(place_yaw - wanted) > 1e-6:
                print(f'PLACE: wrist yaw limited to {place_yaw:+.1f} deg '
                      f'(--max-place-yaw {self.max_place_yaw_deg:.0f}); the part will be '
                      f'{abs(wanted - place_yaw):.1f} deg off the slot axis.')
        elif self.align_place_yaw:
            print('PLACE: no object with a valid orientation to align with '
                  '(no slots object / hole orientation); using wrist yaw 0 deg. '
                  'Give one with: place HOLE_ID align OBJECT_ID')

        # KARIS_REACH_V1: exact slot angle from the reach map. The part is gripped
        # across its width (hand = part axis +/- 90), so it is aligned when the
        # hand heading is the slot reference (as the yaw above) minus the grip
        # error, or that + 180 (the part is 180-deg symmetric). Refuse instead of
        # placing crooked (2026-12-07: 10 deg off, part stuck 5 mm high).
        # KARIS_INHAND_V1: a grip angle measured in the show pose replaces the
        # estimate from before the pick AND the fixed yaw offset (that offset was
        # the average turn of the part in the fingers, which the measurement sees).
        inhand_err = getattr(self.carry, 'inhand_grip_err_deg', None)
        reach_place = (self.reach_active() and align_ref_yaw is not None
                       and (self.carry.pickup_part_yaw_raw_deg is not None
                            or inhand_err is not None))
        if reach_place:
            if inhand_err is not None:
                grip_err = inhand_err
                slot_heading = align_ref_yaw + INHAND_YAW_OFFSET_DEG
                print(f'INHAND: using the measured grip angle {grip_err:+.1f} deg '
                      f'(plus the {INHAND_YAW_OFFSET_DEG:+.1f} deg placement trim).')
            else:
                grip_err = ((self.carry.pickup_part_yaw_raw_deg - pickup_yaw_deg - 90.0)
                            + 90.0) % 180.0 - 90.0
                slot_heading = align_ref_yaw + self.place_yaw_offset_deg
            wanted_set = karis_reach.place_headings(slot_heading - grip_err)
            ordered = self.order_by_map(object_target[:2], wanted_set)
            place_yaw = ordered[0]
            print(f'REACH: slot needs hand heading {wanted_set[0]:+.1f} or '
                  f'{wanted_set[1]:+.1f} deg (grip error {grip_err:+.1f}, '
                  f'slot heading {slot_heading:+.1f}); trying '
                  f'{ordered[0]:+.1f} first, at most {self.place_max_yaw_error:.0f} deg off.')

        # Yaw candidates: the aligned yaw first, then small deviations, used only
        # if MoveIt finds no IK for the aligned pose. With the reach map only
        # deviations within --place-max-yaw-error are allowed.
        deltas = [0.0]
        if reach_place:
            small = [0.0]
            if self.place_max_yaw_error > 0.0:
                small += [self.place_max_yaw_error, -self.place_max_yaw_error]
            deltas = [karis_reach.norm_deg(h - place_yaw) + d for h in ordered for d in small]
        else:
            step = 5.0
            while self.place_yaw_search_deg >= step - 1e-9:
                deltas += [step, -step]
                step += 5.0
        # KARIS_PLACE_SYMMETRY_V1: the ratblock is a rectangular block, so it
        # sits the same in its slot only after a 180 deg turn (NOT 90: a 90 deg
        # turn would not fit; --yaw-period stays the pick-side setting). Turning
        # the hand 180 deg moves the wrist from BEHIND the slot to IN FRONT of
        # it, which keeps a close tray away from the chest. Tried only after the
        # normal candidates.
        if self.place_symmetry_search and not reach_place:
            base = list(deltas)
            deltas += [180.0 + d for d in base]
        chosen = None
        last_exc = None
        for delta in deltas:
            yaw_try = place_yaw + delta
            off = place_offset_xy(yaw_try)
            object_target = (slot_target[0] + off[0], slot_target[1] + off[1], slot_target[2])
            if delta == 0.0:
                lrn, lrn_n = place_learn_load() if PLACE_LEARN else ((0.0, 0.0), 0)
                print(f'PLACE: offset at hand heading {yaw_try:+.1f} deg: '
                      f'x {off[0]*1000:+.1f} mm, y {off[1]*1000:+.1f} mm (pelvis; learned '
                      f'{lrn[0]*1000:+.1f} / {lrn[1]*1000:+.1f} mm from {lrn_n}).')
                log_event('place_plan', hole_id=hole_id, hole_xyz=list(hole_xyz),
                          slot_target=list(slot_target), hand_heading_deg=yaw_try,
                          offset_mm=[off[0]*1000, off[1]*1000],
                          learned_mm=[lrn[0]*1000, lrn[1]*1000], learned_n=lrn_n,
                          learn_frozen=os.path.exists(PLACE_LEARN_FROZEN_FILE),
                          inhand_grip_err_deg=getattr(self.carry, 'inhand_grip_err_deg', None),
                          slot_yaw_deg=locals().get('align_ref_yaw'),
                          slot_heading_deg=locals().get('slot_heading'))
            rot = math.radians(yaw_try - pickup_yaw_deg)
            c, sn = math.cos(rot), math.sin(rot)
            dx, dy, dz = self.carry.wrist_to_object_offset
            rotated_offset = (c*dx - sn*dy, sn*dx + c*dy, dz)
            # Take the pick-only yaw correction back out of the measured grip.
            cx, cy = self.pick_yaw_correction(pickup_yaw_deg)
            if self.rotate_offset_with_yaw:
                a = math.radians(yaw_try)
                cx, cy = cx*math.cos(a) - cy*math.sin(a), cx*math.sin(a) + cy*math.cos(a)
            else:
                cx, cy = c*cx - sn*cy, sn*cx + c*cy
            rotated_offset = (rotated_offset[0] - cx, rotated_offset[1] - cy, dz)
            if getattr(self, 'steady_place', False) and self.carry.class_name == 'ratblockchamfer':
                # The calibrated grip, not the wrist measured after the fingers
                # closed (that varied 6 mm between equal grips on 2026-12-08).
                grip_xy, used, dist = karis_reach.steady(
                    self.wrist_offset_xy(self.wrist_backoff, yaw_try,
                                         pick_correction=False), rotated_offset,
                    STEADY_GRIP_LIMIT_M)
                rotated_offset = (grip_xy[0], grip_xy[1], dz)
                print(f'STEADY: calibrated grip is {dist*1000:.1f} mm from the measured one; '
                      f'using the {"calibrated" if used else "MEASURED"} one.')
            inhand_p = getattr(self.carry, 'inhand_p', None)
            if inhand_p is not None:
                # KARIS_INHAND_V1: part position measured in the show pose, in the
                # palm-down hand frame (heading 0), minus the camera bias there.
                h = karis_inhand.rotate(self.wrist_orientation(0.0), inhand_p)
                hx, hy = h[0] - INHAND_BIAS_XY[0], h[1] - INHAND_BIAS_XY[1]
                a = math.radians(yaw_try)
                gx = -(hx*math.cos(a) - hy*math.sin(a))
                gy = -(hx*math.sin(a) + hy*math.cos(a))
                calib = self.wrist_offset_xy(self.wrist_backoff, yaw_try, pick_correction=False)
                diff = math.dist((gx, gy), calib)
                if diff <= INHAND_MAX_SHIFT_M:
                    rotated_offset = (gx, gy, dz)
                    print(f'INHAND: using the measured grip, part at {hx*1000:+.1f} / '
                          f'{hy*1000:+.1f} mm from the wrist (along / sideways, bias removed); '
                          f'{diff*1000:.1f} mm from the calibrated grip.')
                else:
                    print(f'INHAND: measured grip is {diff*1000:.0f} mm from the calibrated '
                          f'one (> {INHAND_MAX_SHIFT_M*1000:.0f}); NOT used.')
            # Level the held part: roll about the hand's forward axis and pitch
            # about its left axis, pivoting on the part so that it stays put.
            a = math.radians(yaw_try)
            level_q = karis_inhand.qmul(
                karis_inhand.axis_angle((math.cos(a), math.sin(a), 0.0), PLACE_ROLL_DEG),
                karis_inhand.axis_angle((-math.sin(a), math.cos(a), 0.0), PLACE_PITCH_DEG))
            arm = (rotated_offset[0], rotated_offset[1], PLACE_PIVOT_UP_M)
            turned = karis_inhand.rotate(level_q, arm)
            rotated_offset = tuple(rotated_offset[i] + turned[i] - arm[i] for i in range(3))
            print(f'LEVEL: hand rolled {PLACE_ROLL_DEG:+.0f}, pitched {PLACE_PITCH_DEG:+.0f} deg; '
                  'wrist moved ' + ' '.join(f'{(turned[i]-arm[i])*1000:+.1f}' for i in range(3))
                  + ' mm.')
            target_wrist = tuple(object_target[i] + rotated_offset[i] for i in range(3))
            # Place checkpoint: directly above the release wrist pose.
            above = (target_wrist[0], target_wrist[1],
                     target_wrist[2] + self.place_checkpoint_height)
            place_quat = karis_inhand.qmul(level_q, self.wrist_orientation(yaw_try))
            if self.place_strategy == 'staged':
                print(f'PLACE: checkpoint {self.place_checkpoint_height*100:.0f} cm above the '
                      f'release pose at ({above[0]:+.4f}, {above[1]:+.4f}, {above[2]:+.4f}) pelvis')
            if delta == 0.0:
                print(f'PLACE: selected live hole {hole_id} at {hole_xyz} pelvis')
                print(f'PLACE: estimated OBJECT CENTER at {object_target} '
                      f'({self.release_clearance*1000:.0f} mm above hole center).')
            if abs(delta) > max(self.place_yaw_search_deg, 90.0):
                print(f'PLACE: symmetry candidate: hand rotated {delta:+.0f} deg '
                      '(rectangular part fits after 180 deg), wrist in front of the slot.')
            print(f'PLACE: trying wrist yaw {yaw_try:+.1f} deg '
                  f'(pickup yaw {pickup_yaw_deg:+.1f}, offset rotated by '
                  f'{yaw_try - pickup_yaw_deg:+.1f} deg) -> wrist target '
                  f'({target_wrist[0]:+.4f}, {target_wrist[1]:+.4f}, {target_wrist[2]:+.4f}) pelvis')
            try:
                if self.place_strategy == 'direct':
                    transfer, start_state = self.plan_joint_space_wrist_target(
                        'place/direct_to_hole', target_wrist, place_quat)
                    descent = None
                    travel_target = target_wrist
                else:
                    transfer, start_state = self.plan_joint_space_wrist_target(
                        'place/above_hole', above, place_quat)
                    self.check_transfer_height('place/above_hole', transfer)
                    predicted = dict(zip(transfer.joint_trajectory.joint_names,
                                         transfer.joint_trajectory.points[-1].positions))
                    descent, lower_mode = self.plan_place_lowering(
                        'place/lower', predicted, target_wrist, place_quat)
                    self.check_segment_continuity(transfer, descent)
                    travel_target = above
            except RuntimeError as exc:
                text = str(exc)
                if 'timeout' in text or 'rejected' in text:
                    raise
                last_exc = exc
                print(f'  -> {exc}')
                continue
            chosen = (yaw_try, transfer, start_state, descent, travel_target,
                      target_wrist, place_quat,
                      'cartesian' if descent is None else lower_mode)
            break
        if chosen is None and reach_place:
            tray_xy = (hole_xyz[0], hole_xyz[1])
            if align_obj_id is not None:
                try:
                    tray, _ = self.find_object(align_obj_id)
                    tray_xy = (tray.pose.position.x, tray.pose.position.y)
                except RuntimeError:
                    pass
            raise RuntimeError(f'{last_exc}\n' + self.reach_refusal(
                f'place in {hole_id}', object_target[:2], wanted_set,
                (slot_heading, tray_xy)))
        if chosen is None:
            raise RuntimeError(
                f'No reachable release pose for yaw {place_yaw:+.1f} deg '
                f'(searched +/-{self.place_yaw_search_deg:.0f} deg): {last_exc}. '
                'The slot may be out of reach for this arm/grasp, or blocked in the '
                'MoveIt scene. No motion requested. Try a different hole, move the '
                'tray closer, or --place-yaw-search 20.')
        (final_yaw, transfer, start_state, descent, travel_target,
         target_wrist, place_quat, lower_mode) = chosen
        if abs(final_yaw - place_yaw) > 1e-6:
            print(f'PLACE: aligned yaw {place_yaw:+.1f} deg was unreachable; using '
                  f'{final_yaw:+.1f} deg ({final_yaw - place_yaw:+.1f} deg off alignment).')
        print(f'PLACE: wrist yaw {final_yaw:+.1f} deg relative to pelvis; '
              f'corresponding wrist target {target_wrist} pelvis (held-object offset included).')
        print('WARNING: The held object and tray are NOT attached collision geometry. '
              'Verify the complete path and real clearance; a valid robot-arm '
              'plan can still collide with the carried object or tray.')

        self.placement = PlannedPlacement(
            hole_id, hole_xyz, object_target, target_wrist, travel_target,
            transfer, descent, time.monotonic(), current_wrist, place_quat,
            align_id=align_obj_id,
            align_yaw_deg=(None if align_ref_yaw is None else align_ref_yaw),
            lower_mode=lower_mode, aimed_hole_xyz=aimed_hole)
        self.publish_placement_markers()
        display = DisplayTrajectory()
        display.trajectory_start = start_state
        display.trajectory = [transfer] if descent is None else [transfer, descent]
        self.display_pub.publish(display)

        if descent is None:
            print('PLACE PLAN READY: one direct joint-space trajectory to the '
                  'release wrist target; no above-hole waypoint or separate '
                  'Cartesian lowering. Review the COMPLETE path in RViz for '
                  'tray, table and held-object clearance before execute_place.')
        else:
            print(f'PLACE PLAN READY (checkpoint {self.place_checkpoint_height*100:.0f} cm '
                  'above the release pose): joint-space transfer to the checkpoint '
                  '+ straight Cartesian lowering previewed in RViz. Review BOTH '
                  'trajectories. Lowering will be replanned from actual '
                  'post-transfer joint feedback and checked against the preview.')
        if auto_continue:
            print('execute_pp: placement planned; continuing automatically '
                  'without an additional authorization prompt.')
        else:
            print('Type execute_place to authorize placement, or discard to cancel.')

    def start_song(self):
        """Loop PLACE_SONG on the robot speaker (Unitree voice service over DDS)."""
        if not PLACE_SONG or getattr(self, 'song', None) is not None:
            return
        try:
            env = dict(os.environ)
            env.pop('CYCLONEDDS_URI', None)  # the SDK uses its own DDS setup
            log = open('/tmp/g1_place_song.log', 'w')
            self.song = subprocess.Popen(
                [SONG_PYTHON, '-u', str(SONG_DIR / 'robot_audio_loop.py'), SONG_IFACE,
                 str(SONG_DIR / 'sounds' / PLACE_SONG), str(SONG_VOLUME)],
                env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            print(f'SONG: {PLACE_SONG} started.')
        except OSError as exc:
            self.song = None
            print(f'SONG: could not start ({exc}).')

    def stop_song(self):
        timer = getattr(self, 'song_timer', None)
        if timer is not None:
            timer.cancel()
            self.song_timer = None
        song = getattr(self, 'song', None)
        if song is None:
            return
        self.song = None
        try:
            song.send_signal(signal.SIGINT)  # the player sends PlayStop itself
            song.wait(timeout=5.0)
        except (OSError, subprocess.TimeoutExpired):
            song.kill()
        print('SONG: stopped.')

    def execute_place(self, approval_command='execute_place'):
        try:
            return self._execute_place(approval_command)
        finally:
            self.stop_song()

    def _execute_place(self, approval_command='execute_place'):
        """Execute reviewed placement path and release only after verified arrival."""
        place = self.placement
        if place is None or self.carry is None or self.carry.status != 'lifted':
            raise RuntimeError('No approved place plan. Use list, place HOLE_ID first.')
        self.check_arm_execution_allowed()
        if time.monotonic() - place.made_at > self.max_plan_age:
            self.placement = None
            raise RuntimeError('Place preview expired. Re-run place HOLE_ID.')
        try:
            hole, latest_xyz, remembered = self.hole_or_remembered(place.hole_id)
        except RuntimeError:
            self.placement = None
            raise
        shift = 0.0 if remembered else math.dist(latest_xyz, place.hole_xyz)
        if shift > 0.02:
            self.placement = None
            raise RuntimeError(f'Hole moved {shift*1000:.1f} mm since review. '
                               'Re-run place HOLE_ID.')
        if place.align_id is not None:
            ref, _ = self.find_object(place.align_id)
            ref_rpy = object_rpy_deg(ref)
            if ref_rpy is None or abs(fold_yaw_deg(ref_rpy[2] - place.align_yaw_deg,
                                                   360.0)) > 5.0:
                self.placement = None
                raise RuntimeError(f'{place.align_id} rotated by more than 5 deg since '
                                   'the place preview; re-run place HOLE_ID.')
        current_wrist, _ = self.fresh_wrist()
        if math.dist(current_wrist, place.start_wrist_xyz) > 0.02:
            self.placement = None
            raise RuntimeError('Wrist moved since place preview; re-plan from live pose.')
        self.validate_trajectory_start(place.transfer_trajectory, label='place/transfer')
        self.check_trajectory_waypoints(place.transfer_trajectory, label='place/transfer')
        if place.descent_trajectory is not None:
            self.check_segment_continuity(place.transfer_trajectory,
                                          place.descent_trajectory)
            self.check_trajectory_waypoints(place.descent_trajectory,
                                            label='place/lower')
        self.check_measurement_available()
        self.last_release_target = place.target_wrist_xyz
        self.placement = None  # One-shot authorization; never replay unknowingly.
        print(f'PLACE PHYSICAL MOVEMENT AUTHORIZED by {approval_command}: '
              + ('direct joint-space transfer -> hand_home'
                 if place.descent_trajectory is None else
                 'joint-space transfer -> Cartesian lower -> hand_home'))
        try:
            # The song starts SONG_LEAD_S before the arm is above the hole.
            pts = place.transfer_trajectory.joint_trajectory.points
            dur = (pts[-1].time_from_start.sec + pts[-1].time_from_start.nanosec * 1e-9
                   if pts else 0.0)
            self.song_timer = threading.Timer(max(0.0, dur - SONG_LEAD_S), self.start_song)
            self.song_timer.daemon = True
            self.song_timer.start()
            # A transfer shorter than the lead waits, so the lead is really kept.
            wait_until = time.monotonic() + (max(0.0, SONG_LEAD_S - dur) if PLACE_SONG else 0.0)
            while time.monotonic() < wait_until:
                rclpy.spin_once(self.node, timeout_sec=0.05)
            # No wrist feedback above the hole; only if the lowering is refused from
            # there (a loose stop can tilt the hand a few degrees) is it corrected.
            if not self.execute_named_trajectory(
                    place.transfer_trajectory, 'place/joint_transfer'):
                raise RuntimeError('Joint-space transfer execution reported failure')
            self.start_song()  # no-op if the timer already started it
            # Only the explicitly selected 'staged' strategy lowers separately.
            if place.descent_trajectory is not None:
                transfer_wrist, _ = self.fresh_wrist()
                transfer_error = math.dist(transfer_wrist, place.travel_xyz)
                if transfer_error > 0.020:
                    raise RuntimeError('Joint-space transfer finished but wrist is '
                                       f'{transfer_error*1000:.1f} mm from above-hole '
                                       'target (limit 20 mm)')
                self.follow_legs(place)
                # The RViz descent preview was based on the predicted transfer end.
                # Replan from fresh actual joints to prevent stale start-state use.
                try:
                    fresh_descent = self.live_place_lowering(place)
                except RuntimeError as exc:
                    print(f'place/lower: refused from the loose stop ({exc}); '
                          'correcting the wrist above the hole first.')
                    jt = place.transfer_trajectory.joint_trajectory
                    end = dict(zip(jt.joint_names, jt.points[-1].positions))
                    fix, _ = self.plan_joint_space_wrist_target(
                        'place/correct_above', None, None,
                        joint_target={j: float(end[j]) for j in self.joints})
                    if not self.execute_named_trajectory(fix, 'place/correct_above',
                                                         strict=True):
                        raise RuntimeError('Correction above the hole failed')
                    fresh_descent = self.live_place_lowering(place)
                if not self.execute_named_trajectory(fresh_descent,
                                                     'place/cartesian_lower'):
                    raise RuntimeError('Cartesian lowering execution reported failure')
        except RuntimeError as exc:
            self.carry.status = 'place_unknown'
            print(f'PLACE STOPPED: {exc}. Hand stays closed; physical position '
                  'and grasp must be inspected before any recovery motion.')
            return False
        self.carry.status = 'placement_reached'
        try:
            reached_xyz, _ = self.fresh_wrist()
        except RuntimeError as exc:
            print(f'PLACE STOPPED before release: {exc}. Hand stays closed.')
            return False
        error = math.dist(reached_xyz, place.target_wrist_xyz)
        try:
            reached_q = self.fresh_wrist()[1]
            rot_err = orientation_error_deg(reached_q, place.wrist_quaternion)
        except RuntimeError:
            reached_q, rot_err = None, None
        log_event('place_accuracy', hole_id=place.hole_id, hole_xyz=list(place.hole_xyz),
                  aimed_hole_xyz=list(place.aimed_hole_xyz or place.hole_xyz),
                  desired=list(place.target_wrist_xyz),
                  desired_quat=list(place.wrist_quaternion),
                  actual=list(reached_xyz), actual_quat=reached_q,
                  err_mm=[(reached_xyz[i] - place.target_wrist_xyz[i]) * 1000 for i in range(3)],
                  err_3d_mm=error * 1000, rot_err_deg=rot_err,
                  within_tolerance=error <= self.release_tolerance)
        if error > self.release_tolerance:
            dv = [(reached_xyz[i] - place.target_wrist_xyz[i]) * 1000 for i in range(3)]
            print(f'PLACE STOPPED: wrist is {error*1000:.1f} mm from requested '
                  f'release pose (>{self.release_tolerance*1000:.0f} mm, '
                  f'--release-tolerance). Error actual-desired: X={dv[0]:+.1f} '
                  f'Y={dv[1]:+.1f} Z={dv[2]:+.1f} mm. Hand stays closed. Look at the '
                  'part: if it is correctly over the slot, type release to open the hand.')
            return False
        if not self.run_named_step(f'{self.arm}_hand', 'hand_home'):
            print('PLACE STOPPED: hand_home did not report success. '
                  'Confirm hand state physically before proceeding.')
            return False
        self.carry = None
        try:
            with open(LAST_PLACE_FILE, 'w') as f:
                json.dump({'hole_id': place.hole_id,
                           'hole': list(place.aimed_hole_xyz or place.hole_xyz),
                           'wrist': list(place.target_wrist_xyz),
                           'quat': list(place.wrist_quaternion), 'time': time.time(),
                           'learned': False}, f)
        except OSError as exc:
            print(f'NUDGE: last placement not saved ({exc}).')
        print('PLACE COMPLETE: hand_home executed. Physical object release and '
              'seating are not independently measured.')
        if AUTO_READY_AFTER_PLACE:
            self.retreat_and_ready()
        return True

    def nudge_error(self, hole_id, old_hole):
        """Averaged (dx, dy, dz) of the ratblock lying at the slot, minus the slot."""
        parts, holes = [], []
        for _ in range(6):
            msg = self.new_objects()
            for o in msg.objects:
                p = o.pose.position
                xyz = (p.x, p.y, p.z)
                if (o.object_id == hole_id
                        and str(getattr(o, 'mode', '')).lower() in ('empty', 'filled')):
                    holes.append(xyz)
                elif self.is_ratblock(o) and math.dist(xyz[:2], old_hole[:2]) <= 0.05:
                    parts.append(xyz)
        if len(parts) < 3:
            raise RuntimeError(f'NUDGE: part seen {len(parts)} of 6 times; not enough.')
        self.nudge_hole_seen = len(holes) >= 3
        if len(holes) < 3:
            print('NUDGE: slot hidden; using its position from the placement.')
            holes = [tuple(old_hole)]
        part = [sorted(v[i] for v in parts)[len(parts) // 2] for i in range(3)]
        hole = [sorted(v[i] for v in holes)[len(holes) // 2] for i in range(3)]
        if math.dist(hole[:2], old_hole[:2]) > 0.020:
            raise RuntimeError('NUDGE: the tray moved more than 2 cm since the placement.')
        self.nudge_tray_shift = tuple(hole[i] - old_hole[i] for i in range(3))
        return tuple(part[i] - hole[i] for i in range(3))

    def place_learn(self, dx, dy, dz):
        """KARIS_PLACE_LEARN_V1: move the next placements by -gain * (part - slot)."""
        if not PLACE_LEARN:
            return
        if os.path.exists(PLACE_LEARN_FROZEN_FILE):
            print(f'LEARN: frozen ({PLACE_LEARN_FROZEN_FILE}); measured {dx*1000:+.1f} / '
                  f'{dy*1000:+.1f} mm, correction unchanged.')
            return
        (lx, ly), n = place_learn_load()
        err = math.hypot(dx, dy)
        if err > PLACE_LEARN_USE_M or dz > PLACE_LEARN_USE_DZ_M:
            print(f'LEARN: part {err*1000:.0f} mm from the slot, {dz*1000:.0f} mm high; '
                  'not learned from (tipped or far off).')
            return
        sx, sy = -PLACE_LEARN_GAIN * dx, -PLACE_LEARN_GAIN * dy
        step = math.hypot(sx, sy)
        if step > PLACE_LEARN_STEP_M:
            sx, sy = sx * PLACE_LEARN_STEP_M / step, sy * PLACE_LEARN_STEP_M / step
        nx, ny = lx + sx, ly + sy
        tot = math.hypot(nx, ny)
        if tot > PLACE_LEARN_MAX_M:
            nx, ny = nx * PLACE_LEARN_MAX_M / tot, ny * PLACE_LEARN_MAX_M / tot
        place_learn_save((nx, ny), n + 1)
        print(f'LEARN: placement {dx*1000:+.1f} / {dy*1000:+.1f} mm off (x fwd, y left); '
              f'correction now {nx*1000:+.1f} / {ny*1000:+.1f} mm (after {n + 1}).')

    def use_tag_calib(self, C, Y, scale=1.0, Y_raw=None):
        self.tag_c, self.tag_y = karis_tag.np.asarray(C), karis_tag.np.asarray(Y)
        # Tag in the wrist fitted without a correction (raw camera), for the check.
        self.tag_y_raw = karis_tag.np.asarray(Y if Y_raw is None else Y_raw)
        self.tag_scale = float(scale)
        if TAG_APPLY:
            self.cam_corr = self.tag_c
            TAG_STATE['active'] = True

    def tag_camera(self):
        if self.tag_cam is None:
            self.tag_cam = karis_tag.TagCamera(self.node)
        return self.tag_cam

    def tag_frames(self):
        """(pelvis->optical nominal, pelvis->wrist FK), both 4x4, from live TF."""
        rclpy.spin_once(self.node, timeout_sec=0.05)
        Tpo = karis_tag.tf_matrix(self.tf_buffer, 'pelvis', 'd435_link') @ karis_tag.mount_matrix()
        Tpw = karis_tag.tf_matrix(self.tf_buffer, 'pelvis', f'{self.arm}_wrist_yaw_link')
        return Tpo, Tpw

    def tag_wrist_error(self, label):
        """Where the camera (corrected) sees the wrist minus where the arm says it
        is, in mm (pelvis x, y, z); None if the tag is not seen. Only a report."""
        if self.tag_y is None or self.arm != 'right':
            return None
        try:
            T_ot, n, margin = self.tag_camera().measure(frames=6, timeout=3.0)
            if T_ot is None:
                print(f'TAG {label}: tag not seen ({n} detections in '
                      f'{self.tag_camera().images_seen} images).')
                return None
            Tpo, Tpw = self.tag_frames()
            T_ot = T_ot.copy()
            T_ot[:3, 3] *= self.tag_scale
            # The raw camera (as the perception sees it), not the correction: this is
            # what the hole is measured with.
            cam = Tpo @ T_ot @ karis_tag.np.linalg.inv(self.tag_y_raw)
            err = [(cam[i, 3] - Tpw[i, 3]) * 1000.0 for i in range(3)]
            try:
                with open(TAG_LOG, 'a') as f:
                    f.write(json.dumps({'time': time.time(), 'where': label, 'err_mm': err,
                                        'wrist': [float(v) for v in Tpw[:3, 3]],
                                        'frames': n, 'margin': margin}) + '\n')
            except OSError:
                pass
            print(f'TAG {label}: the camera sees the wrist {err[0]:+.1f} / {err[1]:+.1f} / '
                  f'{err[2]:+.1f} mm from where the arm puts it (x fwd, y left, z up; '
                  f'{n} frames, margin {margin:.0f}).')
            return err
        except Exception as exc:  # a report only; never stop a placement for it
            print(f'TAG {label}: no measurement ({exc}).')
            return None

    def tag_calibrate(self):
        """KARIS_TAG_V1: show the wrist tag to the camera in TAG_CALIB_POSES, solve
        the camera correction and use it (and save it for the next planner start)."""
        if self.arm != 'right':
            raise RuntimeError('tagcalib: the tag is on the right wrist.')
        if self.carry is not None:
            raise RuntimeError('tagcalib needs an empty hand.')
        self.check_arm_execution_allowed()
        if not self.near_named_pose(f'{self.arm}_arm', READY_POSE):
            raise RuntimeError(f'tagcalib: the arm must be at {READY_POSE}.')
        cam = self.tag_camera()
        A, P, O = [], [], []
        here, here_q = self.fresh_wrist()
        lift, _ = self.plan_cartesian_to('tagcalib/raise', (here[0], here[1], here[2] + 0.08),
                                         here_q, min_partial=0.04)
        if not self.execute_named_trajectory(lift, 'tagcalib/raise'):
            raise RuntimeError('tagcalib: the raise failed; inspect the robot.')
        try:
            for i, (xyz, yaw, roll) in enumerate(TAG_CALIB_POSES):
                q = karis_inhand.qmul(karis_inhand.axis_angle((0.0, 0.0, 1.0), yaw),
                                      TAG_CALIB_QUAT)
                if roll:
                    q = karis_inhand.qmul(q, karis_inhand.axis_angle((1.0, 0.0, 0.0), roll))
                label = f'tagcalib/{i + 1}'
                try:
                    traj, _ = self.plan_joint_space_wrist_target(label, xyz, q)
                    self.check_transfer_height(label, traj, empty=True,
                                               wrist_floor=TAG_CALIB_WRIST_FLOOR_M)
                except RuntimeError as exc:  # nothing moved
                    print(f'TAG: pose {i + 1} skipped ({exc}).')
                    continue
                if not self.execute_named_trajectory(traj, label):
                    raise RuntimeError(f'{label} failed; type ready when clear.')
                settle = time.monotonic() + 0.8
                while time.monotonic() < settle:
                    rclpy.spin_once(self.node, timeout_sec=0.05)
                T_ot, n, margin = cam.measure(frames=8, timeout=4.0)
                if T_ot is None:
                    print(f'TAG: pose {i + 1}: tag not seen ({n} frames).')
                    continue
                Tpo, Tpw = self.tag_frames()
                A.append(Tpw)
                P.append(Tpo)
                O.append(T_ot)
                print(f'TAG: pose {i + 1}: seen in {n} frames (margin {margin:.0f}), '
                      f'{T_ot[2, 3]*100:.0f} cm from the camera.')
        finally:
            print('TAG: back to READY.')
            self.retreat_and_ready()
        if len(A) < TAG_CALIB_MIN_SAMPLES:
            karis_tag.save_samples(A, P, O)
            raise RuntimeError(f'tagcalib: tag seen in {len(A)} poses (need '
                               f'{TAG_CALIB_MIN_SAMPLES}); calibration not changed.')
        karis_tag.save_samples(A, P, O)
        return self.tag_solve(A, P, O)

    def tag_solve(self, A, P, O):
        C, Y, scale, before, after, Y_raw = karis_tag.solve(A, P, O)
        print(f'TAG CALIB: the tag is {scale * karis_tag.TAG_SIZE_M * 1000:.1f} mm '
              f'(config {karis_tag.TAG_SIZE_M * 1000:.1f} mm).')
        turn = math.degrees(math.acos(max(-1.0, min(1.0, (karis_tag.np.trace(C[:3, :3]) - 1) / 2))))
        rms_b = math.sqrt(sum(e * e for e in before) / len(before))
        rms_a = math.sqrt(sum(e * e for e in after) / len(after))
        # How much C moves a point at the tray (where it matters).
        tray = karis_tag.np.array([0.42, -0.11, -0.035, 1.0])
        moved = (C @ tray - tray)[:3] * 1000.0
        print(f'TAG CALIB: {len(A)} poses; error without correction rms {rms_b:.1f} mm, '
              f'with {rms_a:.1f} mm (max {max(after):.1f}).')
        print(f'TAG CALIB: correction turns {turn:.2f} deg; at the tray it moves objects '
              f'{moved[0]:+.1f} / {moved[1]:+.1f} / {moved[2]:+.1f} mm (x fwd, y left, z up).')
        if turn > TAG_CALIB_MAX_TURN_DEG or rms_a > TAG_CALIB_MAX_RMS_MM \
                or karis_tag.np.linalg.norm(moved) > TAG_CALIB_MAX_SHIFT_M * 1000.0:
            raise RuntimeError('TAG CALIB: implausible result; not used.')
        place_learn_save((0.0, 0.0), 0)
        print('LEARN: placement correction reset (new calibration).')
        karis_tag.save(C, Y, {'rms_before_mm': rms_b, 'rms_after_mm': rms_a, 'scale': scale,
                              'Y_raw': Y_raw,
                              'samples': len(A), 'tray_shift_mm': moved.tolist()})
        self.use_tag_calib(C, Y, scale, Y_raw)
        print('TAG CALIB COMPLETE: ' + ('the correction is in use (also after a planner '
              'restart).' if TAG_APPLY else 'saved; used for the tag check above the hole '
              '(KARIS_TAG_APPLY=1 also corrects the object poses).'))
        return True

    def nudge_above_joints(self, above, low, quat):
        """Joints for the pose above the push start, in the same arm family as
        the low start pose. IK for 'above' alone once chose a shoulder near its
        limit (roll -129 deg), from where the straight descent stopped at 40 %.
        Solve the low pose first, then 'above' seeded only from it. None = the
        normal IK."""
        try:
            measured = self.measured_state(timeout=3.0)
            client = self.service(GetPositionIK, '/compute_ik')
            code, low_j = self.compute_ik(client, low, quat, measured)
            if code != 1 or low_j is None:
                return None
            seed = JointState()
            seed.header = measured.header
            seed.name = list(measured.name)
            seed.position = [float(low_j.get(n, v)) for n, v in
                             zip(measured.name, measured.position)]
            code, up_j = self._compute_ik_once(client, above, quat, seed, self.ik_timeout)
            if code != 1 or up_j is None:
                return None
            return {j: float(up_j[j]) for j in self.joints}
        except Exception as exc:  # fall back to the normal IK
            print(f'NUDGE: seeded IK failed ({exc}); normal IK.')
            return None

    def nudge(self, which=''):
        """KARIS_NUDGE_V1: look at the placed part; if it is not down in the slot,
        push it there with the curled fingers, go back and look again. which: '' = one
        push, chosen by the camera; a direction; or 'all' = from all four sides."""
        if self.carry is not None:
            raise RuntimeError('nudge is only for an empty hand, after a placement.')
        self.check_arm_execution_allowed()
        with open(LAST_PLACE_FILE) as f:
            last = json.load(f)
        if time.time() - last['time'] > 900.0:
            raise RuntimeError('NUDGE: the last placement is over 15 min old.')
        group = f'{self.arm}_hand'
        if not self.near_named_pose(f'{self.arm}_arm', READY_POSE):
            raise RuntimeError(f'NUDGE: the arm must be at {READY_POSE} (free view).')
        dx, dy, dz = self.nudge_error(last['hole_id'], last['hole'])
        if which in ('', 'side') and not last.get('learned', True):
            # Learn where the part went relative to where it was AIMED (the slot as
            # remembered), not to the slot now: a tray pushed during a re-pick is not
            # an error of the placement.
            sh = self.nudge_tray_shift
            self.place_learn(dx + sh[0], dy + sh[1], dz)
            last['learned'] = True
            with open(LAST_PLACE_FILE, 'w') as f:
                json.dump(last, f)
        quat, goal = tuple(last['quat']), tuple(last['wrist'])
        # The pushes can drag the tray along a little.
        shift = self.nudge_tray_shift
        # Also in height: the robot's pelvis bobs up and down by up to 1 cm.
        goal = tuple(goal[i] + shift[i] for i in range(3))
        print(f'NUDGE: the tray moved {shift[0]*1000:+.1f} / {shift[1]*1000:+.1f} / '
              f'{shift[2]*1000:+.1f} mm '
              'since the placement; following it.')
        # The fingers point along the wrist's +X.
        fx, fy, _ = karis_inhand.rotate(quat, (1.0, 0.0, 0.0))
        n = math.hypot(fx, fy)
        fx, fy = fx / n, fy / n
        u, v = NUDGE_PART_MM[0] / 1000.0, NUDGE_PART_MM[1] / 1000.0
        centre = (goal[0] + u * fx - v * fy, goal[1] + u * fy + v * fx)
        turn = karis_inhand.axis_angle((0.0, 0.0, 1.0), NUDGE_TURN_DEG)
        quat = karis_inhand.qmul(turn, quat)
        fx, fy, _ = karis_inhand.rotate(turn, (fx, fy, 0.0))
        goal = (centre[0] - u * fx + v * fy, centre[1] - u * fy - v * fx, goal[2])
        along, side = dx * fx + dy * fy, -dx * fy + dy * fx
        print(f'NUDGE: the part lies {along*1000:+.1f} mm along the fingers (+ = away), '
              f'{side*1000:+.1f} mm sideways (+ = left), {dz*1000:+.1f} mm above the slot.')
        seated_cam = (dz < NUDGE_SEATED_Z_M or (math.hypot(dx, dy) < NUDGE_SEATED_XY_M
                      and dz < NUDGE_SEATED_XY_MAX_DZ_M and abs(side) < NUDGE_SIDE_MIN_M))
        log_event('place_check', mode=which, dx_mm=dx*1000, dy_mm=dy*1000, dz_mm=dz*1000,
                  along_mm=along*1000, side_mm=side*1000, seated=seated_cam,
                  tray_shift_mm=[v * 1000 for v in shift],
                  hole_seen=getattr(self, 'nudge_hole_seen', None))
        if which in ('', 'side') and (dz < NUDGE_SEATED_Z_M
                                       or (math.hypot(dx, dy) < NUDGE_SEATED_XY_M and dz < NUDGE_SEATED_XY_MAX_DZ_M
                         and abs(side) < NUDGE_SIDE_MIN_M)):
            print('NUDGE: the part is down in the slot; nothing to do.')
            return True
        far = math.hypot(dx, dy) > NUDGE_REPICK_XY_M or dz > NUDGE_REPICK_DZ_M
        if which == 'side':
            # The cycle only pushes sideways: pushes towards or away from the robot
            # tip the part over (2026-12-14). Far off -> pick it again; else leave it.
            if far:
                why = f'far from the slot ({math.hypot(dx, dy)*1000:.1f} mm, {dz*1000:+.1f} mm high)'
                print(f'NUDGE: REPICK ({why}); no push.')
                log_event('nudge_decision', decision='repick', reason=why)
                return True
            why = ''
            if abs(along) > NUDGE_SIDE_ALONG_MAX_M:
                why = f'{along*1000:+.1f} mm along the fingers'
            elif abs(side) < NUDGE_SIDE_MIN_M:
                why = 'not off sideways'
            if why:
                print(f'NUDGE: LEAVE IT (close to the slot, {why}); no push.')
                log_event('nudge_decision', decision='leave', reason=why)
                return True
        if math.hypot(dx, dy) > NUDGE_MAX_M or dz > 0.035:
            raise RuntimeError(f'NUDGE: too far off (> {NUDGE_MAX_M*1000:.0f} mm); put it '
                               'back by hand.')
        if which == 'all':
            strokes = list(NUDGE_STROKES)
        elif which == 'side':
            strokes = ['left' if side < 0 else 'right']
        elif which:
            strokes = [which]
        elif abs(side) > 0.008:
            strokes = ['left' if side < 0 else 'right']
        else:
            strokes = ['pull' if along >= -0.001 else 'forward']
        print(f'NUDGE: {", ".join(strokes)}.')

        def wrist_at(offset, up=0.0, stroke=''):
            u, v = offset[0] / 1000.0, offset[1] / 1000.0
            return (goal[0] + u * fx - v * fy, goal[1] + u * fy + v * fx,
                    goal[2] + NUDGE_Z_M + NUDGE_STROKE_DZ.get(stroke, 0.0) + up)

        def start_of(stroke):
            _, end, way = NUDGE_STROKES[stroke]
            # How far the part must move this way (camera), then the gap.
            need = max(0.0, -(along * way[0] + side * way[1])) * 1000.0
            back = NUDGE_STROKE_GAP_MM.get(stroke, NUDGE_GAP_MM) + min(need, 12.0)
            return (end[0] - way[0] * back, end[1] - way[1] * back)

        def straight(label, xyz):
            traj, _ = self.plan_cartesian_to(label, xyz, quat)
            if not self.execute_named_trajectory(traj, label):
                raise RuntimeError(f'{label} failed. Type ready when clear.')

        states = self.load_srdf_states()
        # Straight up first: from READY_POSE the joint path dips on the way.
        here, here_q = self.fresh_wrist()
        lift, _ = self.plan_cartesian_to('nudge/raise', (here[0], here[1], here[2] + 0.08),
                                         here_q, min_partial=0.04)
        if not self.execute_named_trajectory(lift, 'nudge/raise'):
            raise RuntimeError('NUDGE: the raise failed; inspect the robot.')
        done = 0
        for stroke in strokes:
            curl, end, _ = NUDGE_STROKES[stroke]
            start = start_of(stroke)
            print(f'NUDGE: push {stroke}.')
            try:
                if done:
                    straight('nudge/over', wrist_at(start, NUDGE_UP_M))
                else:
                    # KARIS_NUDGE_ABOVE_LOWER_V1: the pose above the push start can be out
                    # of reach at the checkpoint height (no IK, 2026-12-15); try lower.
                    transfer, last_exc = None, None
                    for h in (self.place_checkpoint_height, 0.06, 0.04):
                        above = wrist_at(start, h)
                        try:
                            transfer, _ = self.plan_joint_space_wrist_target(
                                'nudge/above', above, quat,
                                joint_target=self.nudge_above_joints(
                                    above, wrist_at(start, stroke=stroke), quat))
                            self.check_transfer_height('nudge/above', transfer, empty=True)
                            break
                        except PlanningFailed as exc:
                            # a plan refused by the height check must never be executed
                            transfer, last_exc = None, exc
                            print(f'NUDGE: no usable path above the start at {h*100:.0f} cm '
                                  f'({exc}); lower.')
                    label = 'nudge/above'
                    if transfer is None:
                        # KARIS_NUDGE_OVER_TRAY_V1: no joint move that stays high -> go
                        # straight across ABOVE the tray at the current (raised) height,
                        # then the descent below goes straight down (2026-12-15: a dipping
                        # joint move hit the tray).
                        # From high to lower: 31 cm (the raised hand) reached only 40 %
                        # of the way (2026-12-15), so also 10 and 6 cm above the start.
                        here_now, _ = self.fresh_wrist()
                        top = wrist_at(start)
                        for z in (max(here_now[2], top[2] + NUDGE_UP_M), top[2] + 0.10,
                                  top[2] + NUDGE_UP_M):
                            over = (top[0], top[1], z)
                            print(f'NUDGE: straight across above the tray to z {z*100:.0f} cm.')
                            try:
                                transfer, _ = self.plan_cartesian_to('nudge/over_tray', over, quat)
                                self.check_transfer_height('nudge/over_tray', transfer, empty=True)
                                label = 'nudge/over_tray'
                                break
                            except PlanningFailed as exc:
                                transfer = None
                                print(f'NUDGE: no straight path at that height ({exc}).')
                        if transfer is None:
                            raise last_exc
                    if not self.execute_named_trajectory(transfer, label):
                        raise RuntimeError('NUDGE: the transfer failed; inspect the robot.')
            except PlanningFailed as exc:  # nothing moved
                print(f'NUDGE: {stroke} skipped, out of reach ({exc}).')
                continue
            hand = dict(states[(group, 'hand_home')])
            for finger in ('little', 'ring', 'middle', 'index'):
                hand[f'{self.arm}_{finger}_1_joint'] = curl
            states[(group, 'nudge_' + stroke)] = hand
            if not (self.near_named_pose(group, 'nudge_' + stroke)
                    or self.run_named_step(group, 'nudge_' + stroke)):
                raise RuntimeError('NUDGE: the fingers did not curl; type ready when clear.')
            straight('nudge/descend', wrist_at(start, stroke=stroke))
            straight('nudge/push', wrist_at(end, stroke=stroke))
            straight('nudge/up', wrist_at(end, NUDGE_UP_M))
            done += 1
        if not done:
            # Nothing touched the part: back to READY; re-pick only when far off.
            print('NUDGE: no push was possible; back to READY.')
            if not self.retreat_and_ready():
                raise RuntimeError('NUDGE: no push was possible. Type ready.')
            if far:
                print('NUDGE: REPICK (no push possible, far from the slot).')
                log_event('nudge_decision', decision='repick', reason='no push possible')
            else:
                print('NUDGE: LEAVE IT (no push possible, close to the slot).')
                log_event('nudge_decision', decision='leave', reason='no push possible')
            return True
        print('NUDGE COMPLETE.')
        if not self.retreat_and_ready():
            return False
        try:
            dx, dy, dz = self.nudge_error(last['hole_id'], last['hole'])
            side = -dx * fy + dy * fx
            log_event('nudge_result', dx_mm=dx*1000, dy_mm=dy*1000, dz_mm=dz*1000,
                      side_mm=side*1000, strokes=done,
                      seated=bool(dz < NUDGE_SEATED_Z_M or (math.hypot(dx, dy) < NUDGE_SEATED_XY_M
                                  and dz < NUDGE_SEATED_XY_MAX_DZ_M
                                  and abs(side) < NUDGE_SIDE_MIN_M)))
            seated = (dz < NUDGE_SEATED_Z_M
                      or (math.hypot(dx, dy) < NUDGE_SEATED_XY_M and dz < NUDGE_SEATED_XY_MAX_DZ_M
                          and abs(side) < NUDGE_SIDE_MIN_M))
            far = math.hypot(dx, dy) > NUDGE_REPICK_XY_M or dz > NUDGE_REPICK_DZ_M
            print(f'NUDGE RESULT: {dx*1000:+.1f} / {dy*1000:+.1f} mm from the slot, '
                  f'{dz*1000:+.1f} mm above: '
                  + ('IN THE SLOT.' if seated else 'NOT in the slot.' if far
                     else 'close to the slot: LEAVE IT.'))
        except RuntimeError as exc:
            print(exc)
        return True

    def go_ready(self, via=False, both_arms=False):
        """Arm(s) to READY_POSE (SRDF), optionally through READY_VIA_POSE first.
        both_arms: the working arm first, then the other one."""
        if self.carry is not None:
            raise RuntimeError('An object may be held; ready is only for an empty hand.')
        self.check_arm_execution_allowed()
        other = 'left' if self.arm == 'right' else 'right'
        groups = [f'{self.arm}_arm'] + ([f'{other}_arm'] if both_arms else [])
        states = self.load_srdf_states()
        for group in groups:
            if (group, READY_POSE) not in states:
                print(f'READY STOPPED: {group}/{READY_POSE} is not in the SRDF.')
                return False
            if self.near_named_pose(group, READY_POSE):
                print(f'READY: {group} is already at {READY_POSE}.')
                continue
            if via:
                if (group, READY_VIA_POSE) in states:
                    if not self.run_named_step(group, READY_VIA_POSE):
                        print(f'READY STOPPED at {group}/{READY_VIA_POSE}.')
                        return False
                else:
                    print(f'READY: {group}/{READY_VIA_POSE} is not in the SRDF; going '
                          f'straight to {READY_POSE}.')
            if not self.run_named_step(group, READY_POSE):
                print(f'READY STOPPED: {group}/{READY_POSE}.')
                return False
        # A hand can still be closed after a restart or a stopped run.
        for group in groups:
            hand = group.replace('_arm', '_hand')
            working = group.startswith(self.arm)
            if (hand, 'hand_home') not in states or self.near_named_pose(hand, 'hand_home'):
                continue
            joints = list(states[(hand, 'hand_home')])
            if not working and self._fresh_joint_values(joints) is None:
                print(f'READY: no feedback from {hand}; not opened.')
                continue
            print(f'READY: opening {hand} (hand_home). Anything it holds drops.')
            if not self.run_named_step(hand, 'hand_home'):
                if working:
                    print(f'READY STOPPED: {hand} did not open.')
                    return False
                print(f'READY: {hand} did not open (not used, continuing).')
        print(f'READY COMPLETE: {", ".join(groups)} at {READY_POSE}.')
        return True

    def retreat_and_ready(self):
        """After the hand opened in the slot: straight up, then READY_POSE."""
        try:
            wrist, quat = self.fresh_wrist()
            up = (wrist[0], wrist[1], wrist[2] + READY_RETREAT_M)
            traj, _ = self.plan_cartesian_to('ready/retreat', up, quat, min_partial=0.03)
            if not self.execute_named_trajectory(traj, 'ready/retreat'):
                raise RuntimeError('retreat execution reported failure')
            return self.go_ready()
        except RuntimeError as exc:
            print(f'AUTO READY STOPPED: {exc}. Arm stays here; type ready when clear.')
            return False

    def fresh_wrist(self, timeout=3.0):
        """Read a recent model-based wrist pose, not an external object tracker."""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.1)
            state = self.wrist_tf_latest()
            if state is not None:
                return state[0], state[1]
        raise RuntimeError(f'Fresh {self.arm} wrist TF in pelvis unavailable; '
                           'stopping kitting while hand remains closed.')

    def plan_joint_space_wrist_target(self, label, target_xyz, locked_quat,
                                      joint_target=None):
        """Plan collision-aware joint-space travel to an IK-valid wrist pose
        (or straight to joint_target, a {joint: rad} dict, without IK).

        Plan-only: preserve the entire MoveGroup response for RViz and the
        trajectory itself for execute_place. Does not command the robot.
        """
        if joint_target is None:
            measured = self.measured_state(timeout=3.0)
            ik_client = self.service(GetPositionIK, '/compute_ik')
            code, joint_target = self.compute_ik(
                ik_client, target_xyz, locked_quat, measured)
            if code != 1 or joint_target is None:
                raise PlanningFailed(f'{label}: target wrist pose has no collision-'
                                   f'checked IK solution (code={code}); no motion requested.')
        elif set(joint_target) != set(self.joints):
            raise RuntimeError(f'{label}: joint target must give exactly {self.joints}')
        action = ActionClient(self.node, MoveGroup, '/move_action')
        if not action.wait_for_server(timeout_sec=8.0):
            raise RuntimeError('/move_action unavailable')
        goal = MoveGroup.Goal()
        goal.request.group_name = f'{self.arm}_arm'
        goal.request.num_planning_attempts = 5
        goal.request.allowed_planning_time = 15.0
        goal.request.max_velocity_scaling_factor = self.place_velocity_scaling
        goal.request.max_acceleration_scaling_factor = self.place_acceleration_scaling
        goal.request.start_state.is_diff = True
        constraints = Constraints()
        constraints.name = 'karis_place_wrist_target'
        for joint in self.joints:
            c = JointConstraint()
            c.joint_name = joint
            c.position = float(joint_target[joint])
            c.tolerance_above = GOAL_JOINT_TOLERANCE_RAD
            c.tolerance_below = GOAL_JOINT_TOLERANCE_RAD
            c.weight = 1.0
            constraints.joint_constraints.append(c)
        goal.request.goal_constraints = [constraints]
        goal.planning_options.plan_only = True
        goal.planning_options.replan = False
        goal.planning_options.look_around = False
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True
        print(f'{label}: collision-checked IK succeeded; planning joint-space '
              f'transfer to {tuple(round(v, 4) for v in target_xyz)} pelvis ...'
              if target_xyz is not None else
              f'{label}: planning joint-space transfer to a fixed joint target ...')
        handle = future_result(self.node, action.send_goal_async(goal),
                               10.0, f'{label}: plan goal')
        if not handle.accepted:
            raise RuntimeError(f'{label}: MoveIt rejected planning request')
        result = future_result(self.node, handle.get_result_async(),
                               45.0, f'{label}: plan result').result
        trajectory = result.planned_trajectory
        jt = trajectory.joint_trajectory
        if (int(result.error_code.val) != 1 or len(jt.points) < 2
                or not set(self.joints).issubset(set(jt.joint_names))):
            raise RuntimeError(f'{label}: joint-space transfer planning failed '
                               f'(code={result.error_code.val}, points={len(jt.points)}). '
                               'No motion requested.')
        end_state = dict(zip(jt.joint_names, jt.points[-1].positions))
        mismatch = max(abs(end_state[j] - joint_target[j]) for j in self.joints)
        if mismatch > 0.02:
            raise RuntimeError(f'{label}: planned end state diverges from IK target '
                               f'by {mismatch:.4f} rad; refusing preview.')
        print(f'{label}: joint-space transfer planned ({len(jt.points)} points).')
        return trajectory, result.trajectory_start

    def plan_cartesian_descent_from_transfer(self, label, transfer, target_xyz,
                                             locked_quat):
        """Preview a full descent FROM the transfer's *predicted* end joints.

        This is an RViz preview, not the trajectory executed after transfer.
        execute_place replans against a new measured arm state after arrival.
        """
        transfer_jt = transfer.joint_trajectory
        if not transfer_jt.points:
            raise RuntimeError(f'{label}: empty transfer plan')
        predicted = dict(zip(transfer_jt.joint_names,
                             transfer_jt.points[-1].positions))
        return self.plan_cartesian_descent_from_joint_positions(
            label, predicted, target_xyz, locked_quat)

    def plan_cartesian_descent_from_joint_positions(self, label, joints,
                                                     target_xyz, locked_quat):
        """Request complete, collision-checked descent from EXPLICIT joints.

        In preview mode 'joints' is the transfer endpoint; after physical
        transfer it comes from fresh /joint_states. No hidden current-state
        substitution and no execution of incomplete Cartesian results.
        """
        missing = set(self.joints) - set(joints)
        if missing:
            raise RuntimeError(f'{label}: no measured joints: {sorted(missing)}')
        if not all(math.isfinite(float(joints[j])) for j in self.joints):
            raise RuntimeError(f'{label}: invalid start joint feedback')
        client = self.service(GetCartesianPath, '/compute_cartesian_path', timeout=5.0)
        request = GetCartesianPath.Request()
        request.header.frame_id = 'pelvis'
        request.header.stamp = self.node.get_clock().now().to_msg()
        request.group_name = f'{self.arm}_arm'
        request.link_name = f'{self.arm}_wrist_yaw_link'
        request.start_state.is_diff = True
        request.start_state.joint_state.name = list(self.joints)
        request.start_state.joint_state.position = [float(joints[j]) for j in self.joints]
        request.max_step = 0.005  # 5-mm vertical interpolation.
        request.avoid_collisions = True
        request.max_velocity_scaling_factor = self.cartesian_velocity_scaling
        request.max_acceleration_scaling_factor = self.cartesian_acceleration_scaling
        if label.startswith('place/lower'):  # half speed into the slot
            request.max_velocity_scaling_factor *= 0.5
            request.max_acceleration_scaling_factor *= 0.25
        waypoint = Pose()
        waypoint.position.x, waypoint.position.y, waypoint.position.z = target_xyz
        (waypoint.orientation.x, waypoint.orientation.y,
         waypoint.orientation.z, waypoint.orientation.w) = locked_quat
        request.waypoints = [waypoint]
        # KARIS_DESCENT_JUMP_GUARD_V1: MoveIt's RELATIVE jump check (1.5 x mean
        # step) falsely cut straight descents/lifts after the first 5 mm step
        # (fraction 0.05-0.95) for poses that are fully solvable. Same pattern
        # as the post-grip lift: if it is incomplete, retry with the relative
        # check off and an ABSOLUTE per-step joint limit instead (0.20 rad per
        # 5 mm; normal steps are ~0.01-0.05 rad), which still rejects IK flips.
        for jump, guard in ((1.5, None), (0.0, 0.20)):
            request.jump_threshold = jump
            response = future_result(self.node, client.call_async(request), 35.0,
                                     f'{label}: vertical Cartesian plan')
            trajectory = response.solution
            jt = trajectory.joint_trajectory
            fraction = float(response.fraction)
            complete = (int(response.error_code.val) == 1 and math.isfinite(fraction)
                        and fraction >= 0.999 and len(jt.points) >= 2
                        and set(self.joints).issubset(set(jt.joint_names)))
            if complete and guard is not None:
                idx = [jt.joint_names.index(j) for j in self.joints]
                worst = max(abs(b.positions[i] - a.positions[i])
                            for a, b in zip(jt.points, jt.points[1:]) for i in idx)
                if worst > guard:
                    raise RuntimeError(f'{label}: joint jump {worst:.3f} rad between '
                                       f'waypoints (limit {guard:.2f}); likely IK branch '
                                       'flip. No physical lowering or hand release requested.')
                print(f'{label}: relative jump check cut the path; absolute check passed '
                      f'(largest joint step {worst:.3f} rad <= {guard:.2f}).')
            if complete:
                break
        if not complete:
            raise RuntimeError(f'{label}: incomplete/failed vertical descent '
                               f'(code={response.error_code.val}, '
                               f'fraction={fraction:.3f}, points={len(jt.points)}). '
                               'No physical lowering or hand release requested.')
        print(f'{label}: complete vertical Cartesian descent planned '
              f'({len(jt.points)} points; fraction={fraction:.3f}; '
              f'velocity<={request.max_velocity_scaling_factor:.0%}, '
              f'acceleration<={request.max_acceleration_scaling_factor:.0%}).')
        return trajectory

    # KARIS_PLACE_JOINT_LOWER_V1: with a close tray the wrist sits near a
    # configuration where wrist_roll and wrist_yaw cancel each other. A straight
    # Cartesian 5 cm lowering then spins them by ~1 rad in opposite directions,
    # and a 0.01 rad different start (wrist correction) gives an endpoint up to
    # 0.85 rad away, so the live re-plan never matched the reviewed preview
    # (2026-12-07: stopped 5 cm above the slot, endpoint 0.23 rad off). In that
    # case lower by joint interpolation to a collision-checked IK solution
    # seeded from the start joints, and accept it only if FK of the whole path
    # stays on the vertical line with the locked orientation.
    PLACE_CARTESIAN_SWING_RAD = 0.35   # above this, try joint lowering
    PLACE_JOINT_LOWER_MAX_TRAVEL = 0.80
    PLACE_JOINT_LOWER_LATERAL_M = 0.003
    PLACE_JOINT_LOWER_ROT_DEG = 2.0
    PLACE_JOINT_LOWER_PEAK_RAD_S = 0.15

    def plan_place_lowering(self, label, joints, target_xyz, locked_quat, mode=None,
                            reviewed=None):
        """Return (trajectory, mode). mode None = choose (preview); otherwise
        the reviewed method is used again (live) and never switched. For joint
        lowering the live plan goes to the REVIEWED end joints (IK from a
        slightly different seed lands elsewhere on the redundant arm)."""
        if mode == 'joint':
            goal = None
            if reviewed is not None:
                rjt = reviewed.joint_trajectory
                goal = dict(zip(rjt.joint_names, rjt.points[-1].positions))
            return self.plan_joint_lowering(label, joints, target_xyz, locked_quat,
                                            goal=goal), 'joint'
        cartesian = cart_exc = None
        try:
            cartesian = self.plan_cartesian_descent_from_joint_positions(
                label, joints, target_xyz, locked_quat)
        except RuntimeError as exc:
            cart_exc = exc
        if mode == 'cartesian':
            if cartesian is None:
                raise cart_exc
            cjt = cartesian.joint_trajectory
            self.require_joint_margin(label, dict(zip(cjt.joint_names,
                                                      cjt.points[-1].positions)))
            return cartesian, 'cartesian'
        swing = None
        cart_margin_ok = False
        if cartesian is not None:
            jt = cartesian.joint_trajectory
            idx = [list(jt.joint_names).index(j) for j in self.joints]
            swing = max(abs(jt.points[-1].positions[i] - jt.points[0].positions[i])
                        for i in idx)
            try:
                self.require_joint_margin(label, dict(zip(jt.joint_names,
                                                          jt.points[-1].positions)))
                cart_margin_ok = True
            except RuntimeError as exc:
                cart_exc = exc
                print(f'{label}: Cartesian lowering rejected ({exc}); trying joint-space '
                      'lowering.')
            if cart_margin_ok and swing <= self.PLACE_CARTESIAN_SWING_RAD:
                return cartesian, 'cartesian'
            if cart_margin_ok:
                print(f'{label}: straight Cartesian lowering swings a joint by {swing:.2f} '
                      f'rad (> {self.PLACE_CARTESIAN_SWING_RAD:.2f}; wrist near roll/yaw '
                      'alignment); trying joint-space lowering.')
        path_seeds = []
        if cartesian is not None:
            # The Cartesian end is a valid release solution; points part-way
            # towards it seed KDL inside the same family with less travel.
            end = dict(zip(jt.joint_names, jt.points[-1].positions))
            for t in (0.3, 0.5, 0.7):
                path_seeds.append({j: float(joints[j]) + t * (end[j] - float(joints[j]))
                                   for j in self.joints})
        try:
            return self.plan_joint_lowering(label, joints, target_xyz, locked_quat,
                                            extra_seeds=path_seeds), 'joint'
        except RuntimeError as exc:
            if cartesian is None or not cart_margin_ok:
                raise RuntimeError(f'{cart_exc}; joint-space lowering also failed: {exc}')
            print(f'{label}: joint-space lowering rejected ({exc}); keeping the '
                  'Cartesian lowering.')
            return cartesian, 'cartesian'

    def plan_joint_lowering(self, label, joints, target_xyz, locked_quat, goal=None,
                            extra_seeds=()):
        start = {j: float(joints[j]) for j in self.joints}
        if goal is not None:
            goals = [{j: float(goal[j]) for j in self.joints}]
        else:
            client = self.service(GetPositionIK, '/compute_ik', timeout=5.0)
            goals = []
            seeds = []
            for k in range(14):
                seed = dict(start)
                if k:
                    for n, j in enumerate(self.joints):
                        seed[j] += 0.04 * math.sin(1.7 * k + 2.3 * n)
                seeds.append(seed)
            seeds += [dict(x) for x in extra_seeds]
            for seed in seeds:
                state = JointState()
                state.name = list(self.joints)
                state.position = [seed[j] for j in self.joints]
                code, values = self._compute_ik_once(client, target_xyz, locked_quat, state,
                                                     min(self.ik_timeout, 0.5))
                if code == 1:
                    goals.append({j: float(values[j]) for j in self.joints})
            if not goals:
                raise RuntimeError(f'{label}: no collision-checked IK at the release pose')
            goals.sort(key=lambda g: max(abs(g[j] - start[j]) for j in self.joints))
        last_exc = None
        for goal_joints in goals[:5]:
            travel = max(abs(goal_joints[j] - start[j]) for j in self.joints)
            if travel > self.PLACE_JOINT_LOWER_MAX_TRAVEL:
                last_exc = RuntimeError(f'{label}: joint lowering needs {travel:.2f} rad '
                                        f'(limit {self.PLACE_JOINT_LOWER_MAX_TRAVEL:.2f})')
                break
            trajectory, duration = self._min_jerk_trajectory(start, goal_joints, travel)
            try:
                self.require_joint_margin(label, goal_joints)
                self.check_joint_lowering_path(label, trajectory, target_xyz, locked_quat)
            except RuntimeError as exc:
                last_exc = exc
                continue
            print(f'{label}: joint-space lowering planned '
                  f'({len(trajectory.joint_trajectory.points)} points, {duration:.1f} s, '
                  f'max joint change {travel:.2f} rad).')
            return trajectory
        raise last_exc

    def _min_jerk_trajectory(self, start, goal, travel):
        """Minimum-jerk joint interpolation; peak joint speed limited."""
        duration = max(4.0, 1.875 * travel / self.PLACE_JOINT_LOWER_PEAK_RAD_S)
        n = max(20, int(math.ceil(travel / 0.01)))
        trajectory = RobotTrajectory()
        jt = trajectory.joint_trajectory
        jt.joint_names = list(self.joints)
        for i in range(n + 1):
            tau = i / n
            s = 10*tau**3 - 15*tau**4 + 6*tau**5
            ds = (30*tau**2 - 60*tau**3 + 30*tau**4) / duration
            dds = (60*tau - 180*tau**2 + 120*tau**3) / duration**2
            pt = JointTrajectoryPoint()
            pt.positions = [start[j] + s * (goal[j] - start[j]) for j in self.joints]
            pt.velocities = [ds * (goal[j] - start[j]) for j in self.joints]
            pt.accelerations = [dds * (goal[j] - start[j]) for j in self.joints]
            t_ns = int(round(tau * duration * 1e9))
            pt.time_from_start.sec = t_ns // 1_000_000_000
            pt.time_from_start.nanosec = t_ns % 1_000_000_000
            jt.points.append(pt)
        return trajectory, duration

    def check_transfer_height(self, label, trajectory, empty=False, wrist_floor=0.18,
                              held_wrist_floor=None):
        """The table is not in the MoveIt scene: refuse a transfer that dips. The
        held part may not go lower than 4.5 cm above its release height, the
        wrist not lower than its ends (minus 2 cm), and the fingertips (0.20 m along
        wrist x) must stay above z = +2 cm; the table is at about -5.5 cm.
        empty: nothing held; wrist above 18 cm and fingertips above 10 cm."""
        part = getattr(self.carry, 'inhand_p', None) or (0.21, 0.06, 0.03)
        jt = trajectory.joint_trajectory
        client = self.service(GetPositionFK, '/compute_fk', timeout=5.0)
        n = len(jt.points)
        heights = []
        for i in sorted({round(k * (n - 1) / 24) for k in range(25)}):
            req = GetPositionFK.Request()
            req.header.frame_id = 'pelvis'
            req.fk_link_names = [f'{self.arm}_wrist_yaw_link']
            req.robot_state.is_diff = True
            req.robot_state.joint_state.name = list(jt.joint_names)
            req.robot_state.joint_state.position = list(jt.points[i].positions)
            ans = future_result(self.node, client.call_async(req), 5.0, f'{label}: FK {i}')
            if int(ans.error_code.val) != 1 or not ans.pose_stamped:
                raise RuntimeError(f'{label}: FK failed; cannot check the height')
            o = ans.pose_stamped[0].pose
            q = o.orientation
            tip = o.position.z + 0.20 * 2.0 * (q.x * q.z - q.y * q.w)
            held = (o.position.z + part[0] * 2.0 * (q.x * q.z - q.y * q.w)
                    + part[1] * 2.0 * (q.y * q.z + q.x * q.w)
                    + part[2] * (1.0 - 2.0 * (q.x * q.x + q.y * q.y)))
            heights.append((o.position.z, tip, held))
        for k, what in ((0, 'wrist'), (1, 'fingertips'), (2, 'held part centre')):
            lowest = min(h[k] for h in heights)
            # KARIS_NUDGE_HEIGHT_V1: an empty hand that ENDS low (the nudge start) may go
            # as low as its ends minus 2 cm; a 99 mm fingertip low point on the way to a
            # low push start was refused (2026-12-15). Never below z = +2 cm.
            limit = (max(0.02, min((wrist_floor, 0.10)[k],
                                   min(heights[0][k], heights[-1][k]) - 0.02))
                     if empty and k < 2 else -1.0 if empty else
                     held_wrist_floor if k == 0 and held_wrist_floor is not None
                     else min(heights[0][0], heights[-1][0]) - 0.02 if k == 0
                     else 0.02 if k == 1
                     else heights[-1][2] - self.place_checkpoint_height + 0.045)
            print(f'{label}: {what} lowest {lowest*1000:.0f} mm (start '
                  f'{heights[0][k]*1000:.0f}, end {heights[-1][k]*1000:.0f}).')
            if lowest < limit:
                raise PlanningFailed(f'{label}: {what} would dip to {lowest*1000:.0f} mm on the '
                                     'way (table risk); not used.')

    def check_joint_lowering_path(self, label, trajectory, target_xyz, locked_quat):
        """FK every waypoint: on the line from the start to the release pose
        (vertical up to the measured start offset), locked orientation, no rise."""
        jt = trajectory.joint_trajectory
        client = self.service(GetPositionFK, '/compute_fk', timeout=5.0)
        start = None
        worst_lat = worst_rot = 0.0
        last = None
        for i, pt in enumerate(jt.points):
            req = GetPositionFK.Request()
            req.header.frame_id = 'pelvis'
            req.fk_link_names = [f'{self.arm}_wrist_yaw_link']
            req.robot_state.is_diff = True
            req.robot_state.joint_state.name = list(jt.joint_names)
            req.robot_state.joint_state.position = list(pt.positions)
            ans = future_result(self.node, client.call_async(req), 5.0,
                                f'{label}: FK waypoint {i}')
            if int(ans.error_code.val) != 1 or not ans.pose_stamped:
                raise RuntimeError(f'{label}: FK failed; cannot verify joint lowering')
            pose = ans.pose_stamped[0].pose
            p = pose.position
            q = pose.orientation
            if start is None:
                start = (p.x, p.y, p.z)
                if math.hypot(p.x - target_xyz[0], p.y - target_xyz[1]) > 0.010:
                    raise RuntimeError(f'{label}: start is more than 10 mm sideways from '
                                       'the release pose')
                if p.z - target_xyz[2] < 0.01:
                    raise RuntimeError(f'{label}: start is not above the release pose')
            start_z = start[2]
            frac = min(1.0, max(0.0, (start_z - p.z) / (start_z - target_xyz[2])))
            ex = start[0] + frac * (target_xyz[0] - start[0])
            ey = start[1] + frac * (target_xyz[1] - start[1])
            worst_lat = max(worst_lat, math.hypot(p.x - ex, p.y - ey))
            dot = abs(q.x*locked_quat[0] + q.y*locked_quat[1]
                      + q.z*locked_quat[2] + q.w*locked_quat[3])
            worst_rot = max(worst_rot, math.degrees(2.0 * math.acos(min(1.0, dot))))
            if p.z > start_z + 0.002 or p.z < target_xyz[2] - 0.002:
                raise RuntimeError(f'{label}: joint lowering leaves the height range '
                                   f'at waypoint {i} (z={p.z:.4f})')
            last = (p.x, p.y, p.z)
        if worst_lat > self.PLACE_JOINT_LOWER_LATERAL_M:
            raise RuntimeError(f'{label}: joint lowering drifts {worst_lat*1000:.1f} mm '
                               f'sideways (limit {self.PLACE_JOINT_LOWER_LATERAL_M*1000:.0f} mm)')
        if worst_rot > self.PLACE_JOINT_LOWER_ROT_DEG:
            raise RuntimeError(f'{label}: joint lowering tilts the hand {worst_rot:.1f} deg '
                               f'(limit {self.PLACE_JOINT_LOWER_ROT_DEG:.0f} deg)')
        end_error = math.dist(last, target_xyz)
        if end_error > 0.0015:
            raise RuntimeError(f'{label}: joint lowering ends {end_error*1000:.1f} mm '
                               'from the release pose')
        print(f'{label}: joint lowering FK-checked at {len(jt.points)} waypoints: '
              f'sideways <= {worst_lat*1000:.1f} mm, hand tilt <= {worst_rot:.2f} deg.')

    def live_place_lowering(self, place):
        """Plan and check the lowering from the arm's measured joints."""
        measured = self.measured_state(timeout=3.0)
        arm = dict(zip(measured.name, measured.position))
        jt = place.descent_trajectory.joint_trajectory
        start = dict(zip(jt.joint_names, jt.points[0].positions))
        print('place/lower: fresh post-transfer arm state, preview start delta='
              f'{max(abs(arm[j] - start[j]) for j in self.joints):.4f} rad.')
        fresh, _ = self.plan_place_lowering(
            'place/lower/live', arm, place.target_wrist_xyz, place.wrist_quaternion,
            mode=place.lower_mode, reviewed=place.descent_trajectory)
        self.check_refreshed_descent_preview(place.descent_trajectory, fresh)
        self.validate_trajectory_start(fresh, label='place/lower/live')
        self.check_trajectory_waypoints(fresh, label='place/lower/live')
        return fresh

    def check_refreshed_descent_preview(self, reviewed, refreshed):
        """Refuse an unreviewed endpoint change in the live-replanned descent.

        A new start joint state may change the generated waypoint spacing. We
        compare final arm joints, not index-by-index waypoints. The request
        still constrains all intermediate wrist waypoints to a straight line
        and those joint states are checked in the current collision scene.
        """
        old = reviewed.joint_trajectory
        new = refreshed.joint_trajectory
        if not old.points or not new.points:
            raise RuntimeError('place/lower: empty preview or refreshed descent')
        before = dict(zip(old.joint_names, old.points[-1].positions))
        after = dict(zip(new.joint_names, new.points[-1].positions))
        deviation = max(abs(before[j] - after[j]) for j in self.joints)
        print(f'place/lower: refreshed endpoint differs from RViz preview '
              f'by max {deviation:.4f} rad across arm joints.')
        if deviation > 0.08:
            raise RuntimeError('place/lower: refreshed Cartesian result differs '
                               'materially from reviewed preview (>0.08 rad). '
                               'Stopping for operator review, hand stays closed.')

    def check_segment_continuity(self, transfer, descent):
        """Ensure the second trajectory really starts at transfer's endpoint."""
        transfer_jt = transfer.joint_trajectory
        descent_jt = descent.joint_trajectory
        if not transfer_jt.points or not descent_jt.points:
            raise RuntimeError('Place preview has an empty motion stage')
        transfer_end = dict(zip(transfer_jt.joint_names,
                                transfer_jt.points[-1].positions))
        descent_start = dict(zip(descent_jt.joint_names,
                                 descent_jt.points[0].positions))
        try:
            mismatch = max(abs(transfer_end[j] - descent_start[j])
                           for j in self.joints)
        except KeyError as exc:
            raise RuntimeError(f'Place motion missing arm joint {exc}') from exc
        if mismatch > min(self.max_start_error, 0.035):
            raise RuntimeError(f'Place stage boundary mismatch={mismatch:.4f} rad; '
                               'refusing to execute inconsistent plans.')

    def validate_trajectory_start(self, trajectory, label='motion'):
        state = self.measured_state(timeout=3.0)
        measured = dict(zip(state.name, state.position))
        joint_trajectory = trajectory.joint_trajectory
        first = dict(zip(joint_trajectory.joint_names,
                         joint_trajectory.points[0].positions))
        try:
            mismatch = max(abs(measured[j] - first[j]) for j in self.joints)
        except KeyError as exc:
            raise RuntimeError(f'{label}: missing required joint {exc}') from exc
        if mismatch > self.max_start_error:
            raise RuntimeError(f'{label}: start-state mismatch={mismatch:.4f} rad '
                               f'(limit {self.max_start_error:.4f}); replan.')

    def check_trajectory_waypoints(self, trajectory, label='motion'):
        """Sample planned arm states against the active MoveIt planning scene."""
        jt = trajectory.joint_trajectory
        n = len(jt.points)
        if not n:
            raise RuntimeError(f'{label}: empty trajectory')
        selected = sorted({round(i * (n - 1) / min(n - 1, 19))
                           for i in range(min(n, 20))}) if n > 1 else [0]
        client = self.service(GetStateValidity, '/check_state_validity')
        for index in selected:
            req = GetStateValidity.Request()
            req.group_name = f'{self.arm}_arm'
            req.robot_state.is_diff = True
            req.robot_state.joint_state.name = list(jt.joint_names)
            req.robot_state.joint_state.position = list(jt.points[index].positions)
            answer = future_result(self.node, client.call_async(req), 5.0,
                                   f'{label}: state validity {index}')
            if not answer.valid:
                raise RuntimeError(f'{label}: invalid/colliding planned joint state '
                                   f'at waypoint {index}; no motion requested.')
        print(f'{label}: verified {len(selected)} sampled states in MoveIt scene.')

    def plan_cartesian_to(self, label, target_xyz, locked_quat, min_partial=None,
                          jump_threshold=1.5, max_joint_step=None):
        """Plan a collision-checked Cartesian path; returns (trajectory, fraction).

        Raises PlanningFailed (nothing moved) when the path is incomplete.
        min_partial (m) optionally accepts a partial path of at least that
        length. jump_threshold=0 disables MoveIt's jump check; then
        max_joint_step (rad) is the replacement guard against IK branch flips.
        """
        client = self.service(GetCartesianPath, '/compute_cartesian_path', timeout=5.0)
        current_xyz, _ = self.fresh_wrist()
        request = GetCartesianPath.Request()
        request.header.frame_id = 'pelvis'
        request.header.stamp = self.node.get_clock().now().to_msg()
        request.start_state.is_diff = True
        request.group_name = f'{self.arm}_arm'
        request.link_name = f'{self.arm}_wrist_yaw_link'
        request.max_step = 0.01  # 10-mm Cartesian interpolator step.
        request.jump_threshold = float(jump_threshold)
        # 'unstick/': the hand touches the table, so the start state is in collision.
        request.avoid_collisions = not label.startswith('unstick/')
        request.max_velocity_scaling_factor = self.cartesian_velocity_scaling
        request.max_acceleration_scaling_factor = self.cartesian_acceleration_scaling
        if label.startswith('unstick/'):
            request.max_velocity_scaling_factor *= 0.3
        if label.startswith(('nudge/descend', 'nudge/push', 'nudge/up', 'nudge/over')):  # at the tray, hand around the part: slow
            request.max_velocity_scaling_factor *= 0.5
            request.max_acceleration_scaling_factor *= 0.5
        if label.startswith('nudge/push'):  # at 0.5 it knocked the part over
            request.max_velocity_scaling_factor *= 0.4
            request.max_acceleration_scaling_factor *= 0.4
        if label.startswith(('show/', 'ready/retreat', 'nudge/raise')):  # free space or empty hand: full speed
            request.max_velocity_scaling_factor = 1.0
            request.max_acceleration_scaling_factor = 1.0
        goal = Pose()
        goal.position.x, goal.position.y, goal.position.z = target_xyz
        (goal.orientation.x, goal.orientation.y, goal.orientation.z,
         goal.orientation.w) = locked_quat
        request.waypoints = [goal]
        print(f'KIT {label}: Cartesian {tuple(round(v, 4) for v in current_xyz)} -> '
              f'{tuple(round(v, 4) for v in target_xyz)} pelvis '
              f'(jump_threshold={jump_threshold})')
        response = future_result(self.node, client.call_async(request), 30.0,
                                 f'{label}: Cartesian path')
        trajectory = response.solution
        jt = trajectory.joint_trajectory
        fraction = float(response.fraction)
        structurally_ok = (int(response.error_code.val) == 1 and math.isfinite(fraction)
                           and len(jt.points) >= 2
                           and set(self.joints).issubset(jt.joint_names))
        if structurally_ok and fraction < 0.999:
            # Diagnostic: the joint values at the last solvable waypoint show
            # which joint is at its limit.
            last = dict(zip(jt.joint_names, jt.points[-1].positions))
            print(f'KIT {label}: straight path stopped at fraction={fraction:.3f}. '
                  'Arm joints (rad) at the last solvable waypoint:')
            for j in self.joints:
                print(f'    {j:34s} {last[j]:+.3f} rad ({math.degrees(last[j]):+7.1f} deg)')
        if structurally_ok and fraction >= 0.999:
            pass
        elif structurally_ok and min_partial is not None:
            total = math.dist(current_xyz, target_xyz)
            achieved = fraction * total
            if achieved < min_partial:
                raise PlanningFailed(f'{label}: only {achieved*100:.1f} cm of the straight '
                                     f'path is solvable (need >= {min_partial*100:.1f} cm).')
            print(f'KIT {label}: ACCEPTING PARTIAL path: {achieved*100:.1f} cm of '
                  f'{total*100:.1f} cm. Check tray/table clearance.')
        else:
            raise PlanningFailed(f'{label}: incomplete or failed Cartesian path '
                                 f'(code={response.error_code.val}, '
                                 f'fraction={fraction:.3f}, points={len(jt.points)}). '
                                 'Arm is not moved; hand stays closed.')
        if max_joint_step is not None:
            idx = [jt.joint_names.index(j) for j in self.joints]
            worst = max(abs(b.positions[i] - a.positions[i])
                        for a, b in zip(jt.points, jt.points[1:]) for i in idx)
            if worst > max_joint_step:
                raise PlanningFailed(f'{label}: joint jump {worst:.3f} rad between '
                                     f'waypoints (limit {max_joint_step:.2f}); '
                                     'likely IK branch flip. Rejected.')
        display = DisplayTrajectory()
        display.trajectory_start = response.start_state
        display.trajectory = [trajectory]
        self.display_pub.publish(display)
        return trajectory, min(1.0, fraction)

    def run_cartesian_step(self, name, target_xyz, locked_quat, min_partial=None,
                           jump_threshold=1.5, max_joint_step=None):
        """Execute exactly one freshly planned segment; never retry unknown motion."""
        actual_xyz, _ = self.fresh_wrist()
        if math.dist(actual_xyz, target_xyz) <= 0.005:
            print(f'KIT {name}: already within 5 mm of target; skipping.')
            return True
        trajectory, fraction = self.plan_cartesian_to(
            name, target_xyz, locked_quat, min_partial=min_partial,
            jump_threshold=jump_threshold, max_joint_step=max_joint_step)
        if fraction < 0.999:
            # Judge arrival against the point actually planned, not the full goal.
            target_xyz = tuple(actual_xyz[i] + fraction * (target_xyz[i] - actual_xyz[i])
                               for i in range(3))
        state = self.measured_state(timeout=3.0)
        measured = dict(zip(state.name, state.position))
        first = dict(zip(trajectory.joint_trajectory.joint_names,
                         trajectory.joint_trajectory.points[0].positions))
        if max(abs(measured[j] - first[j]) for j in self.joints) > self.max_start_error:
            raise RuntimeError(f'KIT {name}: arm joint state changed since Cartesian planning. '
                               'Stopping instead of executing stale trajectory.')
        if not self.execute_named_trajectory(trajectory, f'cartesian/{name}'):
            raise RuntimeError(f'KIT {name}: MoveIt execution did not report success. '
                               'Stopping; no automatic retry.')
        reached_xyz, _ = self.fresh_wrist()
        error = math.dist(reached_xyz, target_xyz)
        tolerance_m = 0.020 if name == 'lower_into_slot' else 0.035
        if error > tolerance_m:
            raise RuntimeError(f'KIT {name}: measured wrist TF is {error*1000:.1f} mm '
                               f'from target (>{tolerance_m*1000:.0f} mm). '
                               'Stopping before next step.')
        print(f'KIT {name}: completed, wrist position error={error*1000:.1f} mm.')
        return True

    # ---- Checkpoint above the grasp pose ----

    def require_joint_margin(self, label, joints):
        """KARIS_GOAL_MARGIN_V1: refuse a goal within MIN_MARGIN_RAD (0.05) of
        a URDF joint limit. The wrist correction aborts at 0.015 rad, so such a
        goal ends as CONTROL_FAILED (2026-12-07: lift-path checkpoint had
        right_wrist_pitch 0.010 rad from its limit; approach aborted twice)."""
        if getattr(self, 'ik_limits', None) is None:
            self.ik_limits = ik_margin.load_limits(arm_urdf_path(), self.joints)
        margin, joint = ik_margin.min_margin({j: float(joints[j]) for j in self.joints},
                                             self.ik_limits)
        if margin < ik_margin.MIN_MARGIN_RAD:
            raise RuntimeError(f'{label}: end joints only {margin:.3f} rad from the '
                               f'{joint} limit (need {ik_margin.MIN_MARGIN_RAD:.2f})')
        return margin

    def plan_checkpoint(self, grasp_xyz, grasp_quat, grasp_joints):
        """Choose a wrist checkpoint ABOVE the grasp pose and verify, at planning
        time, that the straight path checkpoint -> grasp (descent) AND grasp ->
        checkpoint (lift back) are both complete and collision-checked.

        The checkpoint orientation is the grasp orientation unless that makes
        the straight paths impossible; then the smallest orientation change
        (see --lift-max-tilt / --lift-max-yaw) that works is used. Cartesian
        descent interpolates the orientation, so the grasp itself is exact.
        Nothing moves here. Returns (xyz, quat, joint dict, descent trajectory).
        """
        ik_client = self.service(GetPositionIK, '/compute_ik')
        seed = JointState()
        seed.name = list(self.joints)
        seed.position = [float(grasp_joints[j]) for j in self.joints]
        height = self.approach_checkpoint_height
        # KARIS_CHECKPOINT_FROM_LIFT_V1: plan the straight lift from the chosen
        # grasp joints and use its end as the checkpoint. The descent is then
        # the same path back, in the same arm configuration. A separate IK for
        # the checkpoint can land in another elbow configuration, and the
        # descent then stopped 5-9 mm above the grasp (fraction 0.89-0.95).
        for h in (height, height * 0.8):
            if h < 0.05 and h != height:
                continue
            cp_xyz = (grasp_xyz[0], grasp_xyz[1], grasp_xyz[2] + h)
            try:
                lift = self.plan_cartesian_descent_from_joint_positions(
                    'grasp->checkpoint (lift path)', grasp_joints, cp_xyz, grasp_quat)
                end = lift.joint_trajectory
                cp_joints = dict(zip(end.joint_names, end.points[-1].positions))
                self.require_joint_margin('grasp->checkpoint (lift path)', cp_joints)
                descent = self.plan_cartesian_descent_from_joint_positions(
                    'checkpoint->grasp (descent)', cp_joints, grasp_xyz, grasp_quat)
            except RuntimeError as exc:
                print(f'CHECKPOINT {h*100:.0f} cm from lift path: {exc}')
                continue
            if h < height:
                print(f'NOTE: checkpoint lowered to {h*100:.0f} cm (the full '
                      f'{height*100:.0f} cm was not reachable).')
            print(f'CHECKPOINT chosen from the lift path: ({cp_xyz[0]:+.4f}, '
                  f'{cp_xyz[1]:+.4f}, {cp_xyz[2]:+.4f}) pelvis, same orientation as the '
                  'grasp. Straight descent and lift-back both verified.')
            return cp_xyz, grasp_quat, cp_joints, descent
        print('Checkpoint from the lift path not possible; trying separate checkpoint IK...')
        cands = self.lift_orientation_candidates()
        plans = [(height, cands[:self.lift_ik_trials])]
        if height * 0.8 >= 0.05:
            plans.append((height * 0.8, cands[:6]))
        for h, hcands in plans:
            cp_xyz = (grasp_xyz[0], grasp_xyz[1], grasp_xyz[2] + h)
            for n, (roll, pitch, yaw) in enumerate(hcands, 1):
                cp_quat = quat_mul(quat_from_rpy_deg(roll, pitch, yaw), grasp_quat)
                print(f'CHECKPOINT {h*100:.0f} cm above grasp, candidate {n}/{len(hcands)}: '
                      f'orientation change roll={roll:+.0f} pitch={pitch:+.0f} '
                      f'yaw={yaw:+.0f} deg ', end='', flush=True)
                code, cp_joints = self.compute_ik(ik_client, cp_xyz, cp_quat, seed)
                print(f'-> IK code={code}', flush=True)
                if code != 1 or cp_joints is None:
                    continue
                try:
                    self.require_joint_margin('checkpoint IK', cp_joints)
                    descent = self.plan_cartesian_descent_from_joint_positions(
                        'checkpoint->grasp (descent)', cp_joints, grasp_xyz, grasp_quat)
                    self.plan_cartesian_descent_from_joint_positions(
                        'grasp->checkpoint (lift-back check)', grasp_joints,
                        cp_xyz, cp_quat)
                except RuntimeError as exc:
                    print(f'  -> {exc}')
                    continue
                if h < height:
                    print(f'NOTE: checkpoint lowered to {h*100:.0f} cm (the full '
                          f'{height*100:.0f} cm was not reachable).')
                print(f'CHECKPOINT chosen: ({cp_xyz[0]:+.4f}, {cp_xyz[1]:+.4f}, '
                      f'{cp_xyz[2]:+.4f}) pelvis, orientation change '
                      f'roll={roll:+.0f} pitch={pitch:+.0f} yaw={yaw:+.0f} deg. '
                      'Straight descent and lift-back both verified.')
                return cp_xyz, cp_quat, cp_joints, descent
        raise RuntimeError(
            'No reachable checkpoint with a verified straight path to the grasp pose. '
            'No movement requested. Try a lower --approach-checkpoint-height, larger '
            '--lift-max-tilt/--lift-max-yaw, a lower --height, or '
            '--approach-checkpoint-height 0 to disable the checkpoint.')

    def descend_from_checkpoint(self, plan):
        """After reaching the checkpoint: replan the straight descent from LIVE
        joints, compare with the RViz preview, then execute it."""
        reached, _ = self.fresh_wrist()
        error = math.dist(reached, plan.checkpoint_xyz)
        if error > 0.020:
            raise RuntimeError(f'wrist is {error*1000:.1f} mm from the checkpoint '
                               '(limit 20 mm)')
        print(f'Checkpoint reached (error {error*1000:.1f} mm). Descending straight '
              'onto the grasp pose ...')
        measured = self.measured_state(timeout=3.0)
        arm = dict(zip(measured.name, measured.position))
        fresh = self.plan_cartesian_descent_from_joint_positions(
            'approach/descend/live', arm, plan.approach_xyz, plan.wrist_quaternion)
        if plan.descent_trajectory is not None:
            self.check_refreshed_descent_preview(plan.descent_trajectory, fresh)
        self.validate_trajectory_start(fresh, label='approach/descend')
        self.check_trajectory_waypoints(fresh, label='approach/descend')
        if not self.execute_named_trajectory(fresh, 'approach/descend'):
            raise RuntimeError('descent execution did not report success')
        reached, _ = self.fresh_wrist()
        error = math.dist(reached, plan.approach_xyz)
        if error > 0.020:
            raise RuntimeError(f'after the descent the wrist is {error*1000:.1f} mm '
                               'from the grasp pose (limit 20 mm)')
        print(f'Descent complete: wrist {error*1000:.1f} mm from the grasp pose.')

    # ---- Lift with fallbacks (always the FULL lift_height) ----

    def lift_orientation_candidates(self):
        """(roll, pitch, yaw) deg changes applied in pelvis frame, smallest first."""
        t, y = self.lift_max_tilt_deg, self.lift_max_yaw_deg
        tilts = sorted({0.0, t/2, -t/2, t, -t}) if t > 0 else [0.0]
        yaws = {0.0}
        for v in (10.0, 20.0, y):
            if 0 < v <= y:
                yaws.update((v, -v))
        cands = [(r, p, w) for r in tilts for p in tilts for w in sorted(yaws)]
        cands.sort(key=lambda c: (2*(abs(c[0]) + abs(c[1])) + abs(c[2]), c))
        return cands

    def check_lift_path_vertical(self, trajectory, start_xyz, target_xyz):
        """FK-check a joint-space lift: it must rise, not swing sideways."""
        jt = trajectory.joint_trajectory
        n = len(jt.points)
        ids = sorted({round(i * (n - 1) / min(n - 1, 14))
                      for i in range(min(n, 15))}) if n > 1 else [0]
        client = self.service(GetPositionFK, '/compute_fk', timeout=5.0)
        idx = [list(jt.joint_names).index(j) for j in self.joints]
        worst_lateral = 0.0
        last = None
        for i in ids:
            req = GetPositionFK.Request()
            req.header.frame_id = 'pelvis'
            req.fk_link_names = [f'{self.arm}_wrist_yaw_link']
            req.robot_state.is_diff = True
            req.robot_state.joint_state.name = list(self.joints)
            req.robot_state.joint_state.position = [
                float(jt.points[i].positions[k]) for k in idx]
            ans = future_result(self.node, client.call_async(req), 5.0,
                                f'lift FK waypoint {i}')
            if int(ans.error_code.val) != 1 or not ans.pose_stamped:
                raise RuntimeError('FK service failed; cannot verify the lift path')
            p = ans.pose_stamped[0].pose.position
            last = (p.x, p.y, p.z)
            worst_lateral = max(worst_lateral,
                                math.hypot(p.x - start_xyz[0], p.y - start_xyz[1]))
            if p.z < start_xyz[2] - 0.01:
                raise RuntimeError(f'path dips {1000*(start_xyz[2]-p.z):.0f} mm below '
                                   'the grasp height; rejected')
        if worst_lateral > self.lift_max_lateral:
            raise RuntimeError(f'path swings {worst_lateral*1000:.0f} mm sideways '
                               f'(limit {self.lift_max_lateral*1000:.0f} mm); rejected')
        end_error = math.dist(last, target_xyz)
        if end_error > 0.015:
            raise RuntimeError(f'path ends {end_error*1000:.0f} mm from the lift target')
        print(f'  lift path OK: max sideways deviation {worst_lateral*1000:.1f} mm.')

    def lift_joint_space_relaxed(self, grasp_wrist, target):
        """Stage 3: IK + joint-space lift allowing a small orientation change."""
        candidates = self.lift_orientation_candidates()[:self.lift_ik_trials]
        base_quat = self.lift_base_quat
        for n, (roll, pitch, yaw) in enumerate(candidates, 1):
            quat = quat_mul(quat_from_rpy_deg(roll, pitch, yaw), base_quat)
            print(f'PICK: lift stage 3 candidate {n}/{len(candidates)}: wrist '
                  f'orientation change roll={roll:+.0f} pitch={pitch:+.0f} '
                  f'yaw={yaw:+.0f} deg')
            for attempt in range(2):
                try:
                    traj, start_state = self.plan_joint_space_wrist_target(
                        'lift/joint_space', target, quat)
                except RuntimeError as exc:
                    print(f'  -> {exc}')
                    break  # no IK/plan for this orientation; try the next one
                try:
                    self.check_lift_path_vertical(traj, grasp_wrist, target)
                except RuntimeError as exc:
                    print(f'  -> {exc} (plan attempt {attempt+1}/2)')
                    continue
                self.validate_trajectory_start(traj, label='lift/joint_space')
                self.check_trajectory_waypoints(traj, label='lift/joint_space')
                self.check_measurement_available()
                display = DisplayTrajectory()
                display.trajectory_start = start_state
                display.trajectory = [traj]
                self.display_pub.publish(display)
                print('PICK: executing joint-space lift (vertical-checked).')
                if not self.execute_named_trajectory(traj, 'cartesian/lift_joint_space'):
                    raise RuntimeError('lift: joint-space execution did not report '
                                       'success. Stopping; no automatic retry.')
                reached, _ = self.fresh_wrist()
                error = math.dist(reached, target)
                if error > 0.020:
                    raise RuntimeError(f'lift: wrist is {error*1000:.1f} mm from the '
                                       'lift target after execution (>20 mm).')
                print(f'PICK: joint-space lift complete, error={error*1000:.1f} mm.')
                return True
        raise PlanningFailed('no orientation within the allowed tilt/yaw gave a '
                             'verified vertical joint-space lift')

    def update_carry_after_lift(self, grasp_quat):
        """If the lift changed the wrist orientation, rotate the stored
        wrist->object offset with it (the object is rigid in the hand)."""
        _, quat = self.fresh_wrist()
        change = orientation_error_deg(grasp_quat, quat)
        if change < 1.0:
            return
        rg, rl = quat_to_matrix(grasp_quat), quat_to_matrix(quat)
        in_hand = mat_t_vec(rg, self.carry.wrist_to_object_offset)
        self.carry.wrist_to_object_offset = mat_vec(rl, in_hand)
        self.carry.wrist_quaternion = quat
        print(f'PICK: lift changed wrist orientation by {change:.1f} deg; stored '
              'held-object offset rotated accordingly for placement.')

    def lift_with_fallbacks(self, grasp_wrist, grasp_quat, preferred_quat=None):
        """Lift the full lift_height. Only PLANNING failures fall through."""
        dz = self.lift_height + PICK_LIFT_EXTRA_M + (PICK_EXTRA_LIFT_M if PICK_LIFT_INCLUDES_SHOW_RAISE else 0.0)
        target = (grasp_wrist[0], grasp_wrist[1], grasp_wrist[2] + dz)
        self.lift_base_quat = grasp_quat
        print(f'PICK: lifting grasped wrist vertically +{dz:.3f} m')
        if (preferred_quat is not None and
                orientation_error_deg(preferred_quat, grasp_quat) > 0.5):
            # The checkpoint orientation was verified at planning time to give
            # a complete straight path between the grasp pose and the checkpoint.
            print('PICK: lift stage 0: straight lift back toward the verified checkpoint '
                  'orientation')
            try:
                self.run_cartesian_step('lift', target, preferred_quat)
                self.update_carry_after_lift(grasp_quat)
                return
            except PlanningFailed as exc:
                print(f'  -> {exc}')
        for stage, (jump, guard) in enumerate(((1.5, None), (0.0, 0.35)), 1):
            print(f'PICK: lift stage {stage}: straight Cartesian, orientation locked '
                  f'(jump_threshold={jump})')
            try:
                self.run_cartesian_step('lift', target, grasp_quat,
                                        jump_threshold=jump, max_joint_step=guard)
                self.update_carry_after_lift(grasp_quat)
                return
            except PlanningFailed as exc:
                print(f'  -> {exc}')
        try:
            if self.lift_joint_space_relaxed(grasp_wrist, target):
                self.update_carry_after_lift(grasp_quat)
                return
        except PlanningFailed as exc:
            print(f'  -> {exc}')
        if self.min_lift is not None:
            print(f'PICK: last resort: accepting a partial lift of >= '
                  f'{self.min_lift*100:.1f} cm (--min-lift).')
            try:
                self.run_cartesian_step('lift', target, grasp_quat,
                                        min_partial=self.min_lift)
                self.update_carry_after_lift(grasp_quat)
                return
            except PlanningFailed as exc:
                print(f'  -> {exc}')
        raise RuntimeError(f'No way found to lift the full {dz*100:.0f} cm; arm not '
                           'moved. Try a lower --height, a smaller --max-hand-yaw, or '
                           'larger --lift-max-tilt / --lift-max-yaw.')

    def recover_place(self):
        """After a stopped placement: allow a fresh 'place HOLE_ID' from the
        CURRENT arm pose. The operator must confirm the part is still held."""
        if self.carry is None or self.carry.status != 'place_unknown':
            raise RuntimeError('recover_place only applies after a placement that '
                               'stopped (carry status place_unknown).')
        self.fresh_wrist()  # fail if there is no live wrist TF
        self.placement = None
        self.carry.status = 'lifted'
        print('RECOVERED: carry state reset to "lifted". Verify physically that the part '
              'is STILL IN THE HAND and the arm is clear, then plan again with '
              'place HOLE_ID (planned from the current arm pose).')

    def adopt_held(self):
        """After RESTARTING the script while the hand still holds a ratblock_chamfer:
        rebuild the carry state from the current wrist pose so 'place HOLE_ID' works.

        Assumes the part was grasped with the calibrated wrist offsets given by
        --height / --wrist-backoff / --side-offset (start with the SAME values as at
        pickup) and that the hand yaw is unchanged since the grasp. The part
        position is estimated as wrist pose minus that offset. Supervise closely.
        """
        if self.carry is not None:
            raise RuntimeError('A carried-part state already exists '
                               f'(status={self.carry.status}); use recover_place if it '
                               'is place_unknown.')
        # The grip is fixed in the wrist frame: rebuild it as a palm-down grasp at
        # heading 0, so it is right whatever way the hand points now (show pose).
        wrist, _ = self.fresh_wrist()
        yaw = 0.0
        quat = self.wrist_orientation(yaw)
        off_x, off_y = self.wrist_offset_xy(self.wrist_backoff, yaw)
        offset = (off_x, off_y, self.height)
        part_xyz = tuple(wrist[i] - offset[i] for i in range(3))
        self.pick_target = None
        self.plan = None
        self.placement = None
        self.carry = CarriedObject('adopted_after_restart', 'ratblockchamfer', part_xyz,
                                   offset, quat, 'lifted')
        print('ADOPTED HELD PART (assumed ratblock_chamfer): wrist yaw '
              f'{yaw:+.1f} deg (reference), wrist-to-part offset ({off_x:+.3f}, {off_y:+.3f}, '
              f'{self.height:+.3f}) m, part centre estimated at ({part_xyz[0]:+.3f}, '
              f'{part_xyz[1]:+.3f}, {part_xyz[2]:+.3f}) pelvis.')
        print('VERIFY the part is really in the hand and was grasped with these offsets, '
              'then: list -> place HOLE_ID -> review in RViz -> execute_place.')

    def release_held(self, stay=False):
        """Open the hand (hand_home) at the CURRENT arm pose after a placement that
        reached, or stopped near, the release pose. Operator judgement required."""
        if self.carry is None or self.carry.status not in (
                'placement_reached', 'place_unknown', 'lifted'):
            raise RuntimeError('release only applies while a part is held after a lift or '
                               'a placement (carry status lifted / placement_reached / '
                               'place_unknown).')
        self.check_arm_execution_allowed()
        wrist, _ = self.fresh_wrist()
        if self.last_release_target is not None:
            d = [(wrist[i] - self.last_release_target[i]) * 1000 for i in range(3)]
            print(f'RELEASE: wrist is {math.dist(wrist, self.last_release_target)*1000:.1f} mm '
                  f'from the last release pose (X={d[0]:+.1f} Y={d[1]:+.1f} Z={d[2]:+.1f} mm).')
        else:
            print('RELEASE: no release pose is known in this session; the hand opens '
                  'wherever the arm is NOW.')
        print('RELEASE: opening the hand (hand_home) NOW. Confirm the part is over its '
              'slot and nothing is in the way.')
        if not self.run_named_step(f'{self.arm}_hand', 'hand_home'):
            raise RuntimeError('hand_home did not report success; confirm the hand state '
                               'physically before any further command.')
        self.carry = None
        self.placement = None
        print('RELEASE COMPLETE: hand_home executed. Physical release and seating are not '
              'independently measured.')
        if AUTO_READY_AFTER_PLACE and not stay:
            self.retreat_and_ready()

    def retry_lift(self):
        """Re-attempt the lift after a failed one while the part is still gripped."""
        if self.carry is None or self.carry.status != 'grasped':
            raise RuntimeError('retry_lift only applies right after a grip whose '
                               'lift failed (hand closed, part not yet lifted).')
        self.check_arm_execution_allowed()
        wrist, quat = self.fresh_wrist()
        self.lift_with_fallbacks(wrist, quat)
        self.carry.status = 'lifted'
        print('LIFT COMPLETE. Use list, then place HOLE_ID.')

    # ---- SRDF named-pose kitting sequence (independent right/left groups) ----

    def load_srdf_states(self):
        """Read the same named joint targets used by RViz from a local SRDF file."""
        if self.srdf_states is not None:
            return self.srdf_states
        if self.srdf_path:
            path = Path(self.srdf_path).expanduser()
        else:
            # Check next to the program first; --srdf can override the path.
            candidates = [Path(__file__).with_name('g1.srdf'),
                          Path(__file__).with_name('g1(2).srdf'),
                          Path.cwd() / 'g1.srdf', Path.cwd() / 'g1(2).srdf']
            path = next((p for p in candidates if p.is_file()), None)
        if path is None or not path.is_file():
            raise RuntimeError('SRDF not found: put g1.srdf next to this .py file '
                               'or provide --srdf /full/path/to/g1.srdf')
        try:
            root = ET.parse(path).getroot()
            found = {}
            for state in root.findall('group_state'):
                key = (state.get('group'), state.get('name'))
                found[key] = {j.attrib['name']: float(j.attrib['value'])
                              for j in state.findall('joint')}
        except (OSError, ET.ParseError, KeyError, ValueError) as exc:
            raise RuntimeError(f'Cannot read SRDF named states in {path}: {exc}') from exc
        needed = [(f'{self.arm}_hand', 'pre_grip_ratblock'),
                  (f'{self.arm}_hand', 'grip_ratblock'),
                  (f'{self.arm}_hand', 'hand_home')]
        for key in needed:
            if not found.get(key):
                raise RuntimeError(f'Missing named SRDF state: {key[0]} / {key[1]}')
        self.srdf_states = found
        print(f'Loaded named motion targets from SRDF: {path}')
        return found

    def plan_named_pose(self, group, pose_name):
        """Plan a joint-space motion to an SRDF group_state from current MoveIt state."""
        named = self.load_srdf_states().get((group, pose_name))
        if not named:
            raise RuntimeError(f'SRDF state {group}/{pose_name} not found')
        action = ActionClient(self.node, MoveGroup, '/move_action')
        if not action.wait_for_server(timeout_sec=8.0):
            raise RuntimeError('MoveIt /move_action server unavailable')
        goal = MoveGroup.Goal()
        goal.request.group_name = group
        goal.request.num_planning_attempts = 5
        goal.request.allowed_planning_time = 15.0
        goal.request.max_velocity_scaling_factor = getattr(self, 'named_velocity', 1.0)  # named poses: free space
        goal.request.max_acceleration_scaling_factor = 1.0
        goal.request.start_state.is_diff = True
        c = Constraints()
        c.name = f'karis_kit_{group}_{pose_name}'
        for joint_name, target in named.items():
            j = JointConstraint()
            j.joint_name = joint_name
            j.position = target
            j.tolerance_above = 0.01
            j.tolerance_below = 0.01
            j.weight = 1.0
            c.joint_constraints.append(j)
        goal.request.goal_constraints = [c]
        goal.planning_options.plan_only = True
        goal.planning_options.replan = False
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True
        handle = future_result(self.node, action.send_goal_async(goal), 10.0,
                               f'{group}/{pose_name}: plan goal')
        if not handle.accepted:
            raise RuntimeError(f'{group}/{pose_name}: MoveIt rejected plan')
        result = future_result(self.node, handle.get_result_async(), 45.0,
                               f'{group}/{pose_name}: plan result').result
        trajectory = result.planned_trajectory
        jt = trajectory.joint_trajectory
        if int(result.error_code.val) != 1 or not jt.points:
            raise RuntimeError(f'{group}/{pose_name}: MoveIt planning failed '
                               f'(code={result.error_code.val})')
        if not set(named).issubset(set(jt.joint_names)):
            raise RuntimeError(f'{group}/{pose_name}: planned trajectory missing joints')
        return trajectory

    def _fresh_joint_values(self, names, settle=0.4):
        """Latest joint values for `names` (merged across /joint_states messages),
        or None if any is missing/stale."""
        deadline = time.monotonic() + settle
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.05)
        now = time.monotonic()
        if any(n not in self.latest_joint_values or
               now - self.latest_joint_at.get(n, 0.0) > 1.0 for n in names):
            return None
        return [self.latest_joint_values[n] for n in names]

    def rebase_arm_trajectory(self, trajectory, label):
        """Prepend the MEASURED joint state as a new first waypoint (arm
        trajectories only) when the live arm has drifted a little from the
        planned start.

        MoveIt's move_group aborts a trajectory (reported as CONTROL_FAILED) if its
        first point is more than ~0.01 rad from the current robot state. A reviewed
        plan can sit for a while and an arm holding a part can settle, so the
        planned start no longer matches. The reviewed path itself is unchanged;
        only a short lead-in from the live state to its first point is added.
        """
        jt = trajectory.joint_trajectory
        names = list(jt.joint_names)
        if not jt.points or not names or not set(names).issubset(set(self.joints)):
            return trajectory
        measured = self._fresh_joint_values(names)
        if measured is None:
            print(f'{label}: no fresh joint feedback; trajectory start not re-based.')
            return trajectory
        first = list(jt.points[0].positions)
        diffs = [abs(m - f) for m, f in zip(measured, first)]
        worst = max(diffs)
        print(f'{label}: start mismatch max {worst:.4f} rad ({names[diffs.index(worst)]}).')
        if worst <= 0.003:
            return trajectory
        if worst > self.max_start_error:
            raise RuntimeError(f'{label}: start-state mismatch {worst:.4f} rad exceeds '
                               f'{self.max_start_error:.3f}; replan.')
        new = copy.deepcopy(trajectory)
        njt = new.joint_trajectory
        shift_s = max(0.25, worst / 0.5)  # lead-in: at most 0.5 rad/s
        shift_ns = int(shift_s * 1e9)
        for pt in njt.points:
            total = (pt.time_from_start.sec * 1_000_000_000
                     + pt.time_from_start.nanosec + shift_ns)
            pt.time_from_start.sec = total // 1_000_000_000
            pt.time_from_start.nanosec = total % 1_000_000_000
        p0 = JointTrajectoryPoint()
        p0.positions = [float(v) for v in measured]
        if len(jt.points[0].velocities) == len(names):
            p0.velocities = [0.0] * len(names)
        if len(jt.points[0].accelerations) == len(names):
            p0.accelerations = [0.0] * len(names)
        njt.points.insert(0, p0)
        print(f'{label}: trajectory start re-based onto the measured joints '
              f'(+{shift_s:.2f}s lead-in); the reviewed path is unchanged.')
        return new

    def report_motion_progress(self, label, trajectory):
        """After an abort: where is the arm relative to the trajectory's ends?"""
        jt = trajectory.joint_trajectory
        names = list(jt.joint_names)
        if not jt.points or not names or not set(names).issubset(set(self.joints)):
            return
        cur = self._fresh_joint_values(names)
        if cur is None:
            return
        first, last = jt.points[0].positions, jt.points[-1].positions
        d_start = [abs(c - f) for c, f in zip(cur, first)]
        d_end = [abs(c - l) for c, l in zip(cur, last)]
        worst_end = names[d_end.index(max(d_end))]
        print(f'{label}: after the abort the arm is {max(d_start):.3f} rad from the '
              f'trajectory START and {max(d_end):.3f} rad from its END '
              f'(furthest joint from the end: {worst_end}).')
        if max(d_start) < 0.01:
            print(f'{label}: the arm did NOT move -> rejected before motion. Most likely '
                  "move_group's start-state check (look for 'Invalid Trajectory: start "
                  "point deviates' in the move_group log) or a controller that refused "
                  'the goal immediately.')
        elif max(d_end) < 0.05:
            worst = sorted(zip(d_end, names), reverse=True)[:3]
            detail = ', '.join(f'{n} {e:.3f} rad' for e, n in worst)
            print(f'{label}: the arm got (almost) to the end -> the abort came at the '
                  f'END (controller goal tolerance / goal time, e.g. gravity sag under '
                  f'load). Largest end errors: {detail}.')
        else:
            print(f'{label}: the arm stopped MID-trajectory -> tracking error / path '
                  'tolerance, or a joint/velocity limit, in the controller.')

    def arrived_near_end(self, trajectory):
        """True if the live arm joints are within arrival_tolerance_rad of the
        planned end point of an ARM trajectory."""
        jt = trajectory.joint_trajectory
        names = list(jt.joint_names)
        if (self.arrival_tolerance_rad <= 0 or not jt.points or not names
                or not set(names).issubset(set(self.joints))):
            return False
        cur = self._fresh_joint_values(names)
        if cur is None:
            return False
        errors = [abs(c - l) for c, l in zip(cur, jt.points[-1].positions)]
        return max(errors) <= self.arrival_tolerance_rad

    def set_loose_goal(self, trajectory, label, strict=None):
        """2026-12-10: wrist feedback (precise settle + correction) only where it
        matters - the show pose, the grasp and the release. Other arm motions
        get the action server's one-shot loose goal flag."""
        names = list(trajectory.joint_trajectory.joint_names)
        if not names or not all(any(k in n for k in ('shoulder', 'elbow', 'wrist'))
                                for n in names):
            return  # not an arm goal (hands go elsewhere)
        if strict is None:
            strict = label.startswith(STRICT_GOAL_LABELS)
        try:
            if strict:
                if os.path.exists(LOOSE_GOAL_FLAG):
                    os.remove(LOOSE_GOAL_FLAG)  # our own stale one-shot flag
            else:
                with open(LOOSE_GOAL_FLAG, 'w') as f:
                    f.write(str(time.time()))
                print(f'{label}: loose goal (no wrist feedback).')
        except OSError as exc:
            print(f'{label}: loose-goal flag not changed ({exc}).')

    def execute_named_trajectory(self, trajectory, label, strict=None):
        """Execute only after MoveIt returned a complete plan; report action result."""
        action = ActionClient(self.node, ExecuteTrajectory, '/execute_trajectory')
        if not action.wait_for_server(timeout_sec=8.0):
            raise RuntimeError('/execute_trajectory unavailable')
        goal = ExecuteTrajectory.Goal()
        original_trajectory = trajectory
        goal.trajectory = self.rebase_arm_trajectory(trajectory, label)
        self.set_loose_goal(trajectory, label, strict)
        handle = future_result(self.node, action.send_goal_async(goal), 10.0,
                               f'{label}: execution goal')
        if not handle.accepted:
            raise RuntimeError(f'{label}: MoveIt rejected execution request')
        try:
            wrapped = future_result(self.node, handle.get_result_async(), 180.0,
                                    f'{label}: execution result')
        except KeyboardInterrupt:
            print('Cancel requested. Use the robot physical stop if necessary.')
            future_result(self.node, handle.cancel_goal_async(), 5.0, 'cancel')
            raise
        code = int(wrapped.result.error_code.val)
        status = int(wrapped.status)
        print(f'{label}: execution result code={code} '
              f'({MOVEIT_CODES.get(code, "?")}), action_status={status} '
              f'({ACTION_STATUS.get(status, "?")})')
        if code != 1:
            self.report_motion_progress(label, original_trajectory)
        if code == -4:
            print(f'{label}: the motion was ABORTED (MoveIt reports this as CONTROL_FAILED): '
                  'either move_group rejected it (start-state check) or the controller '
                  'aborted it (tracking/goal tolerance, joint or velocity limit). Check '
                  'BOTH the move_group and the controller terminal logs.')
        ok = code == 1 and status == GoalStatus.STATUS_SUCCEEDED
        if not ok and code == -4 and self.arrived_near_end(original_trajectory):
            print(f'{label}: the controller aborted, but every joint is within '
                  f'{self.arrival_tolerance_rad:.3f} rad of the planned end -> treating '
                  'the motion as ARRIVED. The following position checks still apply.')
            return True
        return ok

    def near_named_pose(self, group, pose_name, tolerance_rad=0.08):
        """Check fresh joint feedback before retrying a possibly completed motion."""
        named = self.load_srdf_states()[(group, pose_name)]
        deadline = time.monotonic() + 0.6
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.1)
            now = time.monotonic()
            if all(j in self.latest_joint_values
                   and now - self.latest_joint_at.get(j, 0.0) < 0.8
                   for j in named):
                return all(abs(self.latest_joint_values[j] - value) <= tolerance_rad
                           for j, value in named.items())
        return False

    def run_named_step(self, group, pose_name):
        """Retry this named motion only, replanning from the CURRENT joint state."""
        label = f'{group}/{pose_name}'
        for trial in range(1, self.max_step_attempts + 1):
            print(f'\nKIT: {label} (attempt {trial}/{self.max_step_attempts})')
            # A controller can report failure even after the motion reached goal.
            if trial > 1 and self.near_named_pose(group, pose_name):
                print(f'{label}: joint feedback already matches goal; no replay needed.')
                return True
            try:
                trajectory = self.plan_named_pose(group, pose_name)
                if self.execute_named_trajectory(trajectory, label):
                    print(f'KIT: {label} completed.')
                    return True
            except RuntimeError as exc:
                # An execution timeout has UNKNOWN physical outcome. Never
                # launch another trajectory while one may still be running.
                if ('execution result: timeout' in str(exc)
                        or 'execution goal: timeout' in str(exc)):
                    print(f'KIT: {label}: execution outcome unknown ({exc}). '
                          'No automatic retry while action may still be running.')
                    return False
                print(f'KIT: {label}: {exc}')
            if trial < self.max_step_attempts:
                print('Retrying this step with a freshly planned trajectory ...')
                # A hand feedback gap (>200 ms) aborts the step, and the hand bridge
                # keeps the old 2 s lease; an immediate retry is refused as well.
                if group.endswith('_hand'):
                    until = time.monotonic() + HAND_RETRY_WAIT_S
                    while time.monotonic() < until:
                        rclpy.spin_once(self.node, timeout_sec=0.1)
        # If the last execution reported failure, see whether it actually arrived.
        if self.near_named_pose(group, pose_name):
            print(f'{label}: final joint feedback matches requested named pose.')
            return True
        print(f'KIT STOPPED: {label} did not reach goal in '
              f'{self.max_step_attempts} attempts. Later dependent steps skipped.')
        return False

    def close(self):
        self.node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--arm', choices=('left', 'right'), default='right',
                        help='Select arm. Backoff is empirical; left minus-y / right plus-y palm direction.')
    parser.add_argument('--left-palm-axis', choices=('minus-y', 'plus-y'), default='minus-y',
                        help='Left nominal palm-facing wrist axis. Default minus-y (mirrored FTP); '
                             'plus-y restores the V8 orientation for PLAN-ONLY comparison.')
    parser.add_argument('--allow-left-execution', action=argparse.BooleanOptionalAction,
                        default=True,
                        help='Left-arm execution permitted by default after explicit execute; '
                             'use --no-allow-left-execution for preview-only testing.')
    parser.add_argument('--height', type=float, default=None,
                        help='Wrist pre-grasp Z height above detected object (m). '
                             'Defaults: right 0.100, left 0.085.')
    parser.add_argument('--wrist-backoff', type=float, default=None,
                        help='Wrist backoff behind object in pelvis X (m). '
                             'Defaults: right 0.230, left 0.233.')
    parser.add_argument('--side-offset', type=float, default=None,
                        help='Signed lateral wrist shift in pelvis Y (m): +Y left, -Y right; '
                             'defaults: right -0.032, left +0.0225. Fixed during IK search.')
    parser.add_argument('--max-ik-trials', type=int, default=1,
                        help='Maximum collision-checked IK attempts (1..60; default 1: exact calibrated target)')
    parser.add_argument('--ik-timeout', type=float, default=1.5,
                        help='Timeout per IK request in seconds (0.5..5.0; default 1.5)')
    parser.add_argument('--max-plan-age', type=float, default=90.0,
                        help='Maximum seconds between planning and execution')
    parser.add_argument('--max-start-error', type=float, default=0.06,
                        help='Maximum measured/planned starting joint mismatch (rad)')
    parser.add_argument('--velocity-scaling', type=float, default=0.80,
                        help='MoveIt planning velocity scaling (0 < value <= 1; default 1.00)')
    parser.add_argument('--acceleration-scaling', type=float, default=0.90,
                        help='MoveIt planning acceleration scaling (0 < value <= 1; default 1.00)')
    parser.add_argument('--cartesian-velocity-scaling', type=float, default=0.45,
                        help='Independent Cartesian lift/staged descent velocity scaling '
                             '(default 0.60, not clamped by --velocity-scaling)')
    parser.add_argument('--cartesian-acceleration-scaling', type=float, default=0.40,
                        help='Independent Cartesian lift/staged descent acceleration scaling '
                             '(default 0.56, not clamped by --acceleration-scaling)')
    parser.add_argument('--place-strategy', choices=('direct', 'staged'), default=None,
                        help='staged: transfer to a checkpoint above the release pose, then a '
                             'straight Cartesian descent (default when --place-checkpoint-height '
                             '> 0); direct: one joint-space motion to the release pose '
                             '(default when the checkpoint height is 0)')
    parser.add_argument('--place-velocity-scaling', type=float, default=1.00,
                        help='Velocity cap for the joint-space place/lift transfers (default 0.40, '
                             'also limited by --velocity-scaling). Lower it if the controller aborts.')
    parser.add_argument('--place-acceleration-scaling', type=float, default=1.00,
                        help='Acceleration cap for those transfers (default 0.25).')
    parser.add_argument('--side-offset-per-deg', type=float, default=None,
                        help='Extra sideways wrist shift per degree of hand yaw, along the object axis '
                             '(m/deg). Positive: the wrist moves further RIGHT when the hand yaws right '
                             'and further LEFT when it yaws left. e.g. 0.0005 = 0.5 mm/deg. Pick only. Default: PICK_SIDE_PER_DEG.')
    parser.add_argument('--backoff-per-deg', type=float, default=0.0,
                        help='Extra wrist backoff per degree of hand yaw (m/deg, signed). Default 0.')
    parser.add_argument('--arrival-tolerance', type=float, default=0.05,
                        help='If the controller ABORTS an arm trajectory but all joints are within '
                             'this many rad of the planned end, treat it as arrived (default 0.05; '
                             '0 = never). Position checks after each step still apply.')
    parser.add_argument('--release-tolerance', type=float, default=0.010,
                        help='Max wrist distance (m) from the release pose that still allows opening '
                             'the hand (default 0.010).')
    parser.add_argument('--place-checkpoint-height', type=float, default=0.20,
                        help='Place via a wrist checkpoint this many metres ABOVE the release '
                             'wrist pose (default 0.05). 0 = go directly to the release pose.')
    parser.add_argument('--srdf', default=None,
                        help='Path to g1.srdf containing arm/hand named poses for kit mode. '
                             'When omitted, search next to this script and in working directory.')
    parser.add_argument('--max-step-attempts', type=int, default=3,
                        help='Maximum replan attempts for approach and named hand poses (default 3); '
                             'Cartesian carry stages are never automatically retried.')
    parser.add_argument('--tray-config', default=None,
                        help='Deprecated and ignored: hole positions are read live from KARIS.')
    parser.add_argument('--lift-height', type=float, default=0.10,
                        help='Vertical Cartesian lift after grasp (m, default 0.10); also used as minimum travel clearance in staged placement.')
    # 2026-12-15: released a little high twice (user) -> 2 mm lower; then 2 mm more.
    # 2026-12-16: released too high three times in a row (user) -> -6 mm, limit -8 mm.
    parser.add_argument('--release-clearance', type=float, default=-0.005,
                        help='Estimated held-object CENTER height above hole center on release '
                             '(m, default 0.003; 0.01 released ~5 mm and 0.006 ~3 mm too high on '
                             '2026-12-10). '
                             'Not object-bottom clearance.')
    parser.add_argument('--follow-object-yaw', action=argparse.BooleanOptionalAction,
                        default=True,
                        help='Rotate the palm-down wrist about pelvis Z to match detected object yaw, '
                             'folded by --yaw-period and limited by --max-hand-yaw. ON by default.')
    parser.add_argument('--max-hand-yaw', type=float, default=20.0,
                        help='Largest hand yaw (degrees, +/-) allowed when following the object yaw. '
                             'Keeps the wrist in a comfortable range so the vertical lift after the '
                             'grip can finish. Default 20. Use 45 for the old (unlimited) behaviour '
                             'with a 90 deg period; 0 = never rotate the hand.')
    parser.add_argument('--fixed-hand-yaw', type=float, default=None,
                        help='Always use this hand yaw (degrees about pelvis Z) and ignore the '
                             'object yaw, e.g. --fixed-hand-yaw 0. Overrides --follow-object-yaw '
                             'and --max-hand-yaw.')
    parser.add_argument('--approach-checkpoint-height', type=float, default=0.10,
                        help='Approach via a wrist checkpoint this many metres ABOVE the grasp pose '
                             '(default 0.10), then descend straight onto the object. The straight '
                             'descent and the lift back are verified at planning time. 0 disables.')
    parser.add_argument('--align-place-yaw', action=argparse.BooleanOptionalAction,
                        default=True,
                        help='Align the release wrist yaw with the slot object (default ON): '
                             '--place-align-object, else the single fresh mode=slots object '
                             '(e.g. bricka_1), else the hole orientation, else 0 deg.')
    parser.add_argument('--place-align-object', default=None,
                        help='KARIS object ID to align the release yaw with, e.g. bricka_1.')
    parser.add_argument('--max-place-yaw', type=float, default=30.0,
                        help='Largest release wrist yaw (deg, +/-) about pelvis Z (default 30).')
    parser.add_argument('--place-yaw-search', type=float, default=10.0,
                        help='If the aligned release pose has no IK, also try yaw deviations up to '
                             'this many degrees in 5 deg steps (default 10; 0 = exact only).')
    parser.add_argument('--reach-check', action=argparse.BooleanOptionalAction, default=True,
                        help='KARIS_REACH_V1: use the cuRobo reach maps (karis_reach_maps/) to '
                             'grip the ratblock exactly across its width, place it at the exact '
                             'slot angle, refuse a pick that cannot be placed, and suggest the '
                             'other arm or a tray move (default on).')
    parser.add_argument('--place-offset-x', type=float, default=PLACE_OFFSET_XY[0],
                        help='Placement correction, forward + (m, within +/-0.03); turns with the hand.')
    parser.add_argument('--place-offset-y', type=float, default=PLACE_OFFSET_XY[1],
                        help='Placement correction, left + (m, within +/-0.03); turns with the hand.')
    parser.add_argument('--steady-place', action=argparse.BooleanOptionalAction, default=True,
                        help='Place with the slot position read before the pick and the '
                             'calibrated grip offset (default on).')
    parser.add_argument('--place-yaw-offset', type=float, default=None,
                        help='Extra hand turn when placing a ratblock (deg, counter-clockwise '
                             'from above +, within +/-20; default right 10, left 0).')
    parser.add_argument('--place-max-yaw-error', type=float, default=3.0,
                        help='Largest slot-angle error (deg) a ratblock placement may have when '
                             'the reach check is on (default 3; the chamfer did not take 10).')
    parser.add_argument('--allow-unplaceable-pick', action='store_true',
                        help='Pick a ratblock even if no empty slot can be placed exactly.')
    parser.add_argument('--place-symmetry-search', action=argparse.BooleanOptionalAction,
                        default=True,
                        help='If no release pose is reachable, also try the hand turned 180 deg '
                             '(the rectangular part looks the same in its slot): the wrist then '
                             'comes from the far side of the slot, so a close tray stays reachable '
                             '(default on; --no-place-symmetry-search = original).')
    parser.add_argument('--min-lift', type=float, default=None,
                        help='LAST RESORT only: if the full lift is impossible by every '
                             'method, accept a partial lift of at least this many metres. '
                             'Default: off (the full --lift-height is required).')
    parser.add_argument('--lift-max-tilt', type=float, default=8.0,
                        help='Lift stage 3: largest wrist roll/pitch change (deg) allowed '
                             'to make the full lift reachable (default 8; 0 = none).')
    parser.add_argument('--lift-max-yaw', type=float, default=25.0,
                        help='Lift stage 3: largest wrist yaw change (deg) allowed (default 25).')
    parser.add_argument('--lift-ik-trials', type=int, default=24,
                        help='Lift stage 3: max orientation candidates tried (default 24).')
    parser.add_argument('--lift-max-lateral', type=float, default=0.02,
                        help='Lift stage 3: max sideways wrist drift (m) during the lift (default 0.02).')
    parser.add_argument('--rotate-offset-with-yaw', action=argparse.BooleanOptionalAction,
                        default=True,
                        help='Rotate wrist backoff/side offset around the object with hand yaw. ON by default.')
    parser.add_argument('--yaw-period', type=float, default=90.0,
                        help='Object yaw symmetry in degrees (90 square, 180 rectangular, 360 asymmetric).')
    parser.add_argument('--yaw-reference', type=float, default=0.0,
                        help='Object yaw (degrees) at which calibrated offsets were measured.')
    parser.add_argument('--accuracy-log', '--goal-log', dest='goal_log',
                        default=None,
                        help='Optional CSV path override. Default is '
                             '/workspace/karis_goal_logs/<arm>_execution_accuracy.csv; '
                             'one row per successful measured execution with bullseye SVG and 3D HTML')
    args = parser.parse_args()
    for value in (args.place_offset_x, args.place_offset_y):
        if not (math.isfinite(value) and abs(value) <= 0.03):
            parser.error('--place-offset-x/-y must be within +/-0.03 m')
    set_place_offset(args.place_offset_x, args.place_offset_y)
    print(f'PLACE OFFSET: x {args.place_offset_x * 1000:+.0f} mm (forward), '
          f'y {args.place_offset_y * 1000:+.0f} mm (left).')
    if args.side_offset_per_deg is None:
        args.side_offset_per_deg = PICK_SIDE_PER_DEG[args.arm]
    if args.place_yaw_offset is None:
        args.place_yaw_offset = PLACE_YAW_OFFSET_DEG[args.arm]
    if not (math.isfinite(args.place_yaw_offset) and abs(args.place_yaw_offset) <= 20.0):
        parser.error('--place-yaw-offset must be within +/-20 degrees')
    print(f'PLACE YAW OFFSET: {args.place_yaw_offset:+.1f} deg (counter-clockwise +).')
    if not math.isfinite(args.place_max_yaw_error) or not 0.0 <= args.place_max_yaw_error <= 10.0:
        parser.error('--place-max-yaw-error must be in [0,10] degrees')
    # Read each default from the selected arm, while allowing independent CLI
    # overrides for X, Y, Z. Never silently replace operator offsets during IK
    # search unless --max-ik-trials is explicitly raised above 1.
    defaults = DEFAULT_PICK_OFFSETS_M[args.arm]
    if args.wrist_backoff is None:
        args.wrist_backoff = defaults['wrist_backoff']
    if args.height is None:
        args.height = defaults['height']
    if args.side_offset is None:
        args.side_offset = defaults['side_offset']
    if args.goal_log is None:
        args.goal_log = f'/workspace/karis_goal_logs/{args.arm}_execution_accuracy.csv'
    if not math.isfinite(args.wrist_backoff) or not 0.05 <= args.wrist_backoff <= 0.25:
        parser.error('--wrist-backoff must be in [0.05,0.25] m')
    if not math.isfinite(args.height) or not 0.05 <= args.height <= 0.40:
        parser.error('--height must be in [0.05,0.40] m')
    if not math.isfinite(args.side_offset) or not -0.25 <= args.side_offset <= 0.25:
        parser.error('--side-offset must be in [-0.25,+0.25] m')
    if not 1 <= args.max_ik_trials <= 60:
        parser.error('--max-ik-trials must be between 1 and 60')
    if not math.isfinite(args.ik_timeout) or not 0.5 <= args.ik_timeout <= 5.0:
        parser.error('--ik-timeout must be in [0.5,5.0] seconds')
    if not math.isfinite(args.max_plan_age) or not 10 <= args.max_plan_age <= 300:
        parser.error('--max-plan-age must be in [10,300] seconds')
    if not math.isfinite(args.max_start_error) or not 0.01 <= args.max_start_error <= 0.08:
        parser.error('--max-start-error must be in [0.01,0.08] rad')
    if not 1 <= args.max_step_attempts <= 10:
        parser.error('--max-step-attempts must be between 1 and 10')
    if not math.isfinite(args.lift_height) or not 0.05 <= args.lift_height <= 0.40:
        parser.error('--lift-height must be in [0.05,0.40] metres')
    if not math.isfinite(args.release_clearance) or not -0.008 <= args.release_clearance <= 0.15:
        parser.error('--release-clearance must be in [-0.008,0.15] metres')
    if not math.isfinite(args.yaw_period) or not 10.0 <= args.yaw_period <= 360.0:
        parser.error('--yaw-period must be in [10,360] degrees')
    if not math.isfinite(args.yaw_reference):
        parser.error('--yaw-reference must be finite')
    if not math.isfinite(args.approach_checkpoint_height) or not 0.0 <= args.approach_checkpoint_height <= 0.30:
        parser.error('--approach-checkpoint-height must be in [0,0.30] metres (0 disables)')
    if not math.isfinite(args.place_checkpoint_height) or not 0.0 <= args.place_checkpoint_height <= 0.30:
        parser.error('--place-checkpoint-height must be in [0,0.30] metres (0 disables)')
    if not 0.0 < args.place_velocity_scaling <= 1.0 or not 0.0 < args.place_acceleration_scaling <= 1.0:
        parser.error('--place-velocity-scaling/--place-acceleration-scaling must be in (0,1]')
    if abs(args.side_offset_per_deg) > 0.003 or abs(args.backoff_per_deg) > 0.003:
        parser.error('--side-offset-per-deg/--backoff-per-deg must be within +/-0.003 m/deg')
    if not 0.0 <= args.arrival_tolerance <= 0.15:
        parser.error('--arrival-tolerance must be in [0,0.15] rad')
    if not 0.002 <= args.release_tolerance <= 0.03:
        parser.error('--release-tolerance must be in [0.002,0.03] metres')
    if args.place_strategy is None:
        args.place_strategy = 'staged' if args.place_checkpoint_height > 0.0 else 'direct'
    if args.place_strategy == 'staged' and args.place_checkpoint_height <= 0.0:
        parser.error('--place-strategy staged needs --place-checkpoint-height > 0')
    if not math.isfinite(args.max_place_yaw) or not 0.0 <= args.max_place_yaw <= 90.0:
        parser.error('--max-place-yaw must be in [0,90] degrees')
    if not math.isfinite(args.place_yaw_search) or not 0.0 <= args.place_yaw_search <= 45.0:
        parser.error('--place-yaw-search must be in [0,45] degrees')
    if args.min_lift is not None and (not math.isfinite(args.min_lift) or
                                      not 0.0 < args.min_lift <= args.lift_height):
        parser.error('--min-lift must be in (0, --lift-height] metres')
    if not 0.0 <= args.lift_max_tilt <= 20.0:
        parser.error('--lift-max-tilt must be in [0,20] degrees')
    if not 0.0 <= args.lift_max_yaw <= 45.0:
        parser.error('--lift-max-yaw must be in [0,45] degrees')
    if not 1 <= args.lift_ik_trials <= 125:
        parser.error('--lift-ik-trials must be between 1 and 125')
    if not 0.005 <= args.lift_max_lateral <= 0.05:
        parser.error('--lift-max-lateral must be in [0.005,0.05] m')
    if not math.isfinite(args.max_hand_yaw) or not 0.0 <= args.max_hand_yaw <= 180.0:
        parser.error('--max-hand-yaw must be in [0,180] degrees')
    if args.fixed_hand_yaw is not None and (
            not math.isfinite(args.fixed_hand_yaw) or abs(args.fixed_hand_yaw) > 180.0):
        parser.error('--fixed-hand-yaw must be finite and within [-180,180] degrees')
    if not math.isfinite(args.velocity_scaling) or not 0.0 < args.velocity_scaling <= 1.0:
        parser.error('--velocity-scaling must be in (0,1]')
    if not math.isfinite(args.acceleration_scaling) or not 0.0 < args.acceleration_scaling <= 1.0:
        parser.error('--acceleration-scaling must be in (0,1]')
    if not math.isfinite(args.cartesian_velocity_scaling) or not 0.0 < args.cartesian_velocity_scaling <= 1.0:
        parser.error('--cartesian-velocity-scaling must be in (0,1]')
    if not math.isfinite(args.cartesian_acceleration_scaling) or not 0.0 < args.cartesian_acceleration_scaling <= 1.0:
        parser.error('--cartesian-acceleration-scaling must be in (0,1]')

    print(f'KARIS configuration: arm={args.arm}, wrist palm axis='
          f"{'-Y' if args.arm == 'left' and args.left_palm_axis == 'minus-y' else '+Y'}",
          f'velocity={args.velocity_scaling:.0%}, acceleration={args.acceleration_scaling:.0%}',
          f'cartesian_velocity={args.cartesian_velocity_scaling:.0%}, '
          f'cartesian_acceleration={args.cartesian_acceleration_scaling:.0%}',
          f'place_strategy={args.place_strategy}')
    print(f'Preferred wrist offset from object in pelvis: '
          f'X={-args.wrist_backoff:+.3f}m, Y={args.side_offset:+.4f}m, '
          f'Z={args.height:+.3f}m')
    print(f'IK attempts: {args.max_ik_trials} (1 = one exact calibrated wrist pose)')
    if args.side_offset_per_deg or args.backoff_per_deg:
        print(f'Yaw-dependent pick offset: side {args.side_offset_per_deg*1000:+.2f} mm/deg, '
              f'backoff {args.backoff_per_deg*1000:+.2f} mm/deg (hand yaw < 0 = rotated right)')
    if args.fixed_hand_yaw is not None:
        print(f'Hand yaw: FIXED at {args.fixed_hand_yaw:+.1f}deg (object yaw ignored)')
    elif args.follow_object_yaw:
        print(f'Object yaw following: ON (period={args.yaw_period:.0f}deg, '
              f'reference={args.yaw_reference:+.1f}deg, '
              f'hand yaw limited to +/-{args.max_hand_yaw:.0f}deg)')
    else:
        print('Object yaw following: OFF (fixed hand yaw)')
    print('Offset rotation with yaw: ' +
          ('ON (hand swings around object)' if args.rotate_offset_with_yaw
           else 'OFF (offsets fixed in pelvis)'))
    print('Place: ' + (f'via a checkpoint {args.place_checkpoint_height*100:.0f} cm above the '
                       'release pose, then straight descent'
                       if args.place_strategy == 'staged' else 'direct joint-space move'))
    if args.align_place_yaw:
        print('Place yaw: aligned with '
              + (args.place_align_object or 'the slot object (mode=slots) / hole orientation')
              + f', limited to +/-{args.max_place_yaw:.0f}deg')
    else:
        print('Place yaw: fixed 0 deg (--no-align-place-yaw)')
    print(f'Execution accuracy log: {args.goal_log}')
    print('Physical execution requires explicit execute, execute_pick, execute_place, or execute_pp approval.')

    client = None
    try:
        client = ObjectPlanner(args.arm, args.height, args.wrist_backoff,
                               args.side_offset, args.max_plan_age, args.max_start_error,
                               args.velocity_scaling, args.acceleration_scaling,
                               args.max_ik_trials, args.ik_timeout, args.goal_log,
                               args.left_palm_axis, args.allow_left_execution,
                               args.srdf, args.max_step_attempts,
                               args.tray_config, args.lift_height, args.release_clearance,
                               args.cartesian_velocity_scaling,
                               args.cartesian_acceleration_scaling,
                               args.place_strategy,
                               args.follow_object_yaw, args.yaw_period, args.yaw_reference,
                               args.rotate_offset_with_yaw,
                               args.max_hand_yaw, args.fixed_hand_yaw,
                               args.min_lift, args.lift_max_tilt, args.lift_max_yaw,
                               args.lift_ik_trials, args.lift_max_lateral,
                               args.approach_checkpoint_height,
                               args.align_place_yaw, args.max_place_yaw,
                               args.place_align_object, args.place_yaw_search,
                               args.place_symmetry_search,
                               args.place_checkpoint_height,
                               args.place_velocity_scaling, args.place_acceleration_scaling,
                               args.arrival_tolerance, args.release_tolerance,
                               args.side_offset_per_deg, args.backoff_per_deg)
        client.reach_check = bool(args.reach_check)
        client.place_max_yaw_error = float(args.place_max_yaw_error)
        client.place_yaw_offset_deg = float(args.place_yaw_offset)
        client.steady_place = bool(args.steady_place)
        client.allow_unplaceable_pick = bool(args.allow_unplaceable_pick)
        client.reach_maps = {}
        if client.reach_check:
            client.load_reach_maps()
        print('\nKARIS → MoveIt interactive REVIEW & EXECUTE')
        print('Commands: list | pick OBJECT_ID | execute_pp | execute_pick | retry_lift | '
              'recover_place | adopt_held | release | '
              'place HOLE_ID | execute_place | OBJECT_ID | plan OBJECT_ID | '
              'plan-class CLASS_NAME | execute | discard | advise | quit')
        print('Automatic ratblock_chamfer: pick OBJECT_ID -> review pickup -> '
              'execute_pp (automatically match unique hole, pick, lift, place, release)')
        print('Manual kitting: OBJECT_ID (or pick OBJECT_ID) -> review -> execute_pick -> '
              'list -> place HOLE_ID -> review -> execute_place')
        print('After lift, enter HOLE_ID directly (or place HOLE_ID) to preview placement.')
        print('Bare OBJECT_ID plus execute still performs approach only.')
        last_cmd, t_cmd = None, 0.0
        while True:
            if last_cmd:
                print(f'TIME {last_cmd}: {time.monotonic() - t_cmd:.1f} s')
                log_event('cmd', cmd=last_cmd, dt_s=time.monotonic() - t_cmd)
            try:
                command = input('\nkaris> ').strip()
                last_cmd, t_cmd = command, time.monotonic()
            except EOFError:
                print('Exiting without executing.')
                break
            if not command:
                continue
            if command in ('quit', 'exit', 'q'):
                if client.carry is not None:
                    print('WARNING: hand may still be holding an object '
                          f'(status={client.carry.status}). Exiting loses the '
                          'software carry state; supervise the robot and '
                          'resolve the object/hand state before restarting.')
                break
            try:
                if command in ('list', 'ls'):
                    client.list_objects()
                elif command == 'atready':  # fast check for the cycle scripts
                    rclpy.spin_once(client.node, timeout_sec=0.1)
                    ok = client.near_named_pose(f'{client.arm}_arm', READY_POSE,
                                                tolerance_rad=0.05)
                    print('ATREADY ' + ('OK' if ok else 'NO'))
                elif command == 'advise':
                    client.advise_reach()
                elif command.startswith('pick '):
                    name = command[len('pick '):].strip()
                    if name:
                        client.prepare_pick(name)
                    else:
                        print('Usage: pick OBJECT_ID')
                elif command == 'execute_pick':
                    client.execute_pick()
                elif command == 'execute_pp':
                    client.execute_pp()
                elif command == 'retry_lift':
                    client.retry_lift()
                elif command == 'recover_place':
                    client.recover_place()
                elif command == 'adopt_held':
                    client.adopt_held()
                    client.load_slot_memory()
                elif command == 'ready_held':
                    client.ready_held()
                elif command == 'putdown':
                    client.put_down()
                elif command == 'release':
                    client.release_held()
                elif command == 'release stay':  # open the hand, arm stays put
                    client.release_held(stay=True)
                elif command == 'retreat':  # empty hand: straight up 8 cm, then READY
                    client.retreat_and_ready()
                elif command == 'unstick':  # hand on the table: 6 cm straight up, slow, no collision check
                    try:
                        wrist, quat = client.fresh_wrist()
                        traj, _ = client.plan_cartesian_to(
                            'unstick/up', (wrist[0], wrist[1], wrist[2] + 0.06), quat,
                            min_partial=0.02)
                        print('UNSTICK ' + ('COMPLETE' if client.execute_named_trajectory(
                            traj, 'unstick/up') else 'FAILED') + '; type ready slow next.')
                    except RuntimeError as exc:
                        print(f'UNSTICK FAILED: {exc}')
                elif command.startswith('place '):
                    tokens = command[len('place '):].split()
                    if len(tokens) == 1:
                        client.plan_place(tokens[0])
                    elif len(tokens) == 3 and tokens[1] == 'align':
                        client.plan_place(tokens[0], align_id=tokens[2])
                    else:
                        print('Usage: place HOLE_ID [align OBJECT_ID]')
                elif command == 'execute_place':
                    client.execute_place()
                elif command == 'show' or command.startswith('show '):
                    args_ = [float(v) for v in command[4:].split()]
                    if len(args_) not in (0, 1, 4):
                        raise RuntimeError('Usage: show [ROLL_DEG [X Y Z]]')
                    client.plan_show(args_[0] if args_ else None,
                                     args_[1:] if len(args_) == 4 else None)
                elif command == 'execute_show':
                    client.execute_show()
                elif command == 'nudge' or command.startswith('nudge '):
                    which = command[len('nudge'):].strip()
                    if which not in ('', 'all', 'side', *NUDGE_STROKES):
                        raise RuntimeError('nudge [all | side | ' + ' | '.join(NUDGE_STROKES) + ']')
                    client.nudge(which)
                elif command == 'tagcalib':
                    client.tag_calibrate()
                elif command == 'tagsolve':  # re-solve the saved samples, no motion
                    with open(karis_tag.SAMPLES_FILE) as f:
                        d = json.load(f)
                    client.tag_solve(*[[karis_tag.np.array(m) for m in d[k]]
                                       for k in ('A', 'P', 'O')])
                elif command == 'learnreset':
                    place_learn_save((0.0, 0.0), 0)
                    print('LEARN: placement correction reset.')
                elif command == 'tagcheck':
                    client.tag_wrist_error('check')
                elif command == 'tagoff':
                    client.cam_corr = None
                    TAG_STATE['active'] = False
                    print('TAG: correction off until the next tagcalib or restart.')
                elif command == 'show_up':
                    client.show_up()
                elif command == 'execute_show stay':
                    client.execute_show(stay=True)
                elif command == 'arm_clear':  # both arms beside the body, before a pipeline stop
                    if client.carry is not None:
                        raise RuntimeError('An object may be held.')
                    client.check_arm_execution_allowed()
                    for group in ('right_arm', 'left_arm'):
                        if not client.run_named_step(group, READY_VIA_POSE):
                            break
                    else:
                        print('ARM CLEAR COMPLETE.')
                elif command == 'ready':
                    client.go_ready(via=True, both_arms=True)
                elif command == 'ready slow':  # 30 % speed, e.g. after a collision
                    client.named_velocity = 0.3
                    try:
                        client.go_ready(via=True, both_arms=True)
                    finally:
                        client.named_velocity = 1.0
                elif command.startswith('kit '):
                    print('The old one-command full kit sequence is disabled. '
                          'Use pick OBJECT_ID, execute_pick, place HOLE_ID, execute_place.')
                elif command.startswith('plan-class '):
                    if client.carry is not None:
                        raise RuntimeError('Arm may be holding an object. '
                                           'Plain pre-grasp planning is unavailable.')
                    client.pick_target = None
                    client.plan_by_class(command[len('plan-class '):].strip())
                elif command.startswith('plan '):
                    if client.carry is not None:
                        raise RuntimeError('Arm may be holding an object. '
                                           'Plain pre-grasp planning is unavailable.')
                    client.pick_target = None
                    name = command[5:].strip()
                    if name:
                        client.make_plan(name)
                    else:
                        print('Usage: plan OBJECT_ID')
                elif command == 'execute':
                    if client.pick_target is not None:
                        raise RuntimeError('A PICK has been selected. Use execute_pick '
                                           '(not execute), or discard.')
                    if client.carry is not None:
                        raise RuntimeError('An object may be held. Use place HOLE_ID, '
                                           'then execute_place.')
                    client.execute()
                elif command == 'discard':
                    client.pick_target = None
                    client.placement = None
                    client.plan = None
                    client.show_plan = None
                    print('Stored pick/place plan discarded. No movement requested. '
                          'An already held object remains held.')
                elif command == 'help':
                    print('Automatic ratblock_chamfer: list -> pick OBJECT_ID -> '
                          'execute_pp (one approval for the whole cycle)')
                    print('Manual kit: list -> OBJECT_ID -> execute_pick -> '
                          'list -> place HOLE_ID -> execute_place')
                    print('After a pick: show [ROLL_DEG [X Y Z]] -> execute_show (turn the hand to '
                          'the camera, measure the part in the hand, turn back)')
                    print('Other: OBJECT_ID / plan OBJECT_ID -> execute (approach only); '
                          'discard; quit')
                    print(f'ready: both arms to {READY_VIA_POSE} (if defined) then '
                          f'{READY_POSE}; the working arm goes there by itself after a '
                          'placement/release')
                else:
                    if client.carry is not None:
                        if client.carry.status == 'lifted':
                            # After pickup, entering HOLE_ID alone selects place.
                            client.plan_place(command)
                        else:
                            raise RuntimeError('A held-object motion is incomplete or '
                                               'uncertain; do not issue a new command.')
                    else:
                        client.pick_target = None
                        client.make_plan(command)
            except (RuntimeError, ValueError) as exc:
                print(f'ERROR: {exc}', file=sys.stderr)
        return 0
    except (RuntimeError, ValueError) as exc:
        print(f'ERROR: {exc}', file=sys.stderr)
        return 2
    finally:
        if client is not None:
            client.close()
        elif rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
