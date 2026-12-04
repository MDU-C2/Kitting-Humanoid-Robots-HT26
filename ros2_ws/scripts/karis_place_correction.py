#!/usr/bin/env python3
"""G1_PRECISE_PLACE_V1: in-hand object check and placement correction.

Pure functions, no ROS. A pose is ``(xyz, quat)`` with quat = (x, y, z, w),
all in the same robot base frame (pelvis), as published on
/karis/object_poses_base.

Flow
1. Before the hand covers the slot, store the slot pose seen by the camera.
2. At grasp, store the wrist pose (FK) and the last object pose seen before
   the fingers hide it: ``hand_object_transform(wrist, object)``.
3. Move to an inspection pose where the camera sees the object in the hand
   (e.g. ~10 cm above and ~15 cm beside the slot). FoundationPose gives new
   ids, and other copies of the same part lie on the table, so pick the
   detection that matches the prediction: ``select_held_object(...)``.
   If none or two match, do not place.
4. ``placement_correction(object_now, slot, wrist_now)`` gives the wrist goal
   that puts the object on the slot.
5. After moving, look again; repeat while the correction is above tolerance.

Camera pose error (bent head): object and slot are seen by the same camera,
but the error only cancels if the hand is inspected in about the same
orientation as it places. With the palm turned up to the camera (~160 deg
from palm-down placing) a 1 deg head error gives ~13 mm at the slot, more
than no correction (~8 mm). So for a palm-up inspection, refresh the camera
pose first: show the AprilTag on the back of the hand, then
``camera_pose_from_tag(wrist, wrist_to_tag, tag_in_camera)`` and convert the
camera detections with ``to_base``. wrist_to_tag must be calibrated once
(the tag is rigid on the hand). The head must not move between the tag
view, the slot view and the inspection.
"""
import math

import karis_motion_stages as stages

IDENTITY_Q = (0.0, 0.0, 0.0, 1.0)


def _pose(p):
    xyz, quat = p
    xyz = tuple(float(v) for v in xyz)
    if len(xyz) != 3 or not all(math.isfinite(v) for v in xyz):
        raise ValueError(f'Invalid position {xyz}')
    return xyz, tuple(stages.quat_normalize(quat))


def compose(a, b):
    """Pose b (expressed in frame a) composed onto pose a."""
    a, b = _pose(a), _pose(b)
    return stages.compose(a[0], a[1], b[0], b[1])


def relative(a, b):
    """Pose b expressed in frame a."""
    a, b = _pose(a), _pose(b)
    return stages.relative(a[0], a[1], b[0], b[1])


def inverse(a):
    a = _pose(a)
    return stages.matrix_pose(stages.mat_inv(stages.pose_matrix(a[0], a[1])))


def distance(a, b):
    """(translation m, rotation deg) between two poses."""
    a, b = _pose(a), _pose(b)
    return math.dist(a[0], b[0]), stages.rotation_error_deg(a[1], b[1])


def average_poses(poses):
    """Mean of several detections of the same object (small spread assumed)."""
    poses = [_pose(p) for p in poses]
    if not poses:
        raise ValueError('No poses to average')
    xyz = tuple(sum(p[0][i] for p in poses) / len(poses) for i in range(3))
    ref = poses[0][1]
    acc = [0.0, 0.0, 0.0, 0.0]
    for _, q in poses:
        sign = 1.0 if sum(a * b for a, b in zip(q, ref)) >= 0.0 else -1.0
        acc = [s + sign * v for s, v in zip(acc, q)]
    return xyz, tuple(stages.quat_normalize(acc))


def camera_pose_from_tag(wrist_now, wrist_to_tag, tag_in_camera):
    """Camera pose in the base frame right now: X = A * Y * B^-1.

    wrist_now: wrist FK (A), wrist_to_tag: calibrated tag pose in the wrist
    frame (Y), tag_in_camera: AprilTag detection (B), all at the same time
    with the arm standing still."""
    return compose(compose(wrist_now, wrist_to_tag), inverse(tag_in_camera))


def to_base(camera_pose, pose_in_camera):
    """A camera-frame detection expressed in the base frame."""
    return compose(camera_pose, pose_in_camera)


def hand_object_transform(wrist_at_grasp, object_at_grasp):
    """Object pose in the wrist frame, from the last view before grasping."""
    return relative(wrist_at_grasp, object_at_grasp)


def predict_held_object(wrist_now, hand_object):
    """Where the held object should be now, if it did not move in the hand."""
    return compose(wrist_now, hand_object)


def _symmetric_variants(pose, symmetries):
    """The detection itself plus each symmetry rotation (object frame)."""
    xyz, quat = _pose(pose)
    variants = [(xyz, quat)]
    for sym in symmetries or ():
        variants.append(compose((xyz, quat), ((0.0, 0.0, 0.0), sym)))
    return variants


def select_held_object(detections, predicted, max_pos_m=0.03, max_rot_deg=30.0,
                       symmetries=(), ambiguity_margin_m=0.01):
    """Pick the detection that is the object in the hand.

    detections: iterable of dicts with 'xyz', 'quat' and any other keys
        (e.g. 'id', 'label'); pass only detections of the grasped part type.
    predicted: pose from predict_held_object().
    symmetries: quats of the part's symmetry rotations in its own frame, e.g.
        a 180 deg turn about z for a part that looks the same flipped. The
        variant closest to the prediction is returned, so the symmetry is
        resolved by the grasp, not by FoundationPose.

    Returns (detection, pose, reason). detection is None when no candidate is
    inside both limits, or when a second candidate is within
    ambiguity_margin_m of the best: then the caller must not place.
    """
    predicted = _pose(predicted)
    candidates = []
    for det in detections:
        best = None
        for variant in _symmetric_variants((det['xyz'], det['quat']), symmetries):
            pos, rot = distance(predicted, variant)
            if best is None or rot < best[1]:
                best = (pos, rot, variant)
        candidates.append((best[0], best[1], det, best[2]))
    candidates.sort(key=lambda c: c[0])
    inside = [c for c in candidates if c[0] <= max_pos_m and c[1] <= max_rot_deg]
    if not inside:
        if not candidates:
            return None, None, 'no detection of this part'
        pos, rot = candidates[0][0], candidates[0][1]
        return None, None, (f'nearest detection {pos * 1000:.0f} mm / {rot:.0f} deg from the '
                            f'prediction (limits {max_pos_m * 1000:.0f} mm / {max_rot_deg:.0f} deg)')
    if len(inside) > 1 and inside[1][0] - inside[0][0] < ambiguity_margin_m:
        return None, None, (f'ambiguous: two detections {inside[0][0] * 1000:.0f} and '
                            f'{inside[1][0] * 1000:.0f} mm from the prediction')
    pos, rot, det, pose = inside[0]
    return det, pose, f'held object {pos * 1000:.1f} mm / {rot:.1f} deg from the prediction'


def placement_correction(object_now, slot, wrist_now, place_offset=None,
                         approach_m=0.0, max_move_m=0.35, max_turn_deg=180.0):
    """Wrist goal that moves the held object onto the slot.

    object_now: held object pose (from select_held_object), slot: stored slot
    pose, wrist_now: wrist FK at the moment of the image. place_offset: where
    the object should sit in the slot frame (default: on the slot origin).
    approach_m lifts the returned goal straight up (+z of the base frame) for
    a pre-place pose; the final descent uses approach_m=0.

    The hand-object transform is taken from the current image, so a part that
    slipped or sits rotated in the hand is placed correctly.
    Returns dict with 'wrist_goal', 'move_m', 'turn_deg'.
    Raises ValueError if the move is larger than the limits (wrong detection
    or stale slot pose: do not execute). The turn limit defaults to off,
    because a palm-up inspection must turn ~180 deg back to place.
    """
    desired = slot if place_offset is None else compose(slot, place_offset)
    hand_object = relative(wrist_now, object_now)
    goal_xyz, goal_q = compose(desired, inverse(hand_object))
    goal = ((goal_xyz[0], goal_xyz[1], goal_xyz[2] + float(approach_m)), goal_q)
    move, turn = distance(wrist_now, goal)
    if move > max_move_m or turn > max_turn_deg:
        raise ValueError(f'Placement correction too large: {move * 1000:.0f} mm / {turn:.0f} deg '
                         f'(limits {max_move_m * 1000:.0f} mm / {max_turn_deg:.0f} deg)')
    return {'wrist_goal': goal, 'move_m': move, 'turn_deg': turn}


def placement_error(object_now, slot, place_offset=None):
    """(translation mm, rotation deg) of the held object from its slot pose;
    use it to decide whether another look-and-correct pass is needed."""
    desired = slot if place_offset is None else compose(slot, place_offset)
    move, turn = distance(desired, object_now)
    return move * 1000.0, turn
