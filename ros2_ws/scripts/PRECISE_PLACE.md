# G1 precise placing

Branch `feature/g1-precise-place`. It takes the two improvements measured on
`feature/g1-motion-error-iteration` and makes them the default, then adds
the building blocks for placing a grasped part precisely in its kitting slot.

## Measured improvement (right arm, joint encoders + URDF FK)

| Round | Change | Wrist final error, mean | Rotation | p95 |
|---|---|---|---|---|
| r0 | original settings | 6.01 mm | 2.09° | 11.4 mm |
| r1 | joint goal tolerance 0.01 → 0.001 rad | 5.01 mm | 1.73° | 9.7 mm |
| r3 | + closed-loop wrist correction, 2 mm / 1° band, hold target | 2.86 mm | 0.84° | 9.1 mm |

In r3, goals where the correction finished ended at 1.13 mm (max 1.72 mm).
The rest aborted safely: at the workspace edge ("too close to a URDF joint
bound") or on the speed watchdog (they succeeded on rerun). The numbers are
encoders + URDF; bending, backlash and hand mounting are not visible.

## What is now the default

| Setting | Where | Value |
|---|---|---|
| Joint goal tolerance for object and place goals | `Karis_pickplace_wrist.py` (`KARIS_GOAL_JOINT_TOLERANCE`), `karis_object_review_execute.py` (`--goal-joint-tolerance`) | 0.001 rad (named kit poses keep 0.01) |
| Wrist success band | `run_g1_precise.sh` | 2 mm / 1° |
| Wrist correction | `run_g1_precise.sh` | `execute`, asks for `G1_WRIST_CORRECTION_SUPERVISED` at start |
| Hold after success | `run_g1_precise.sh` | `target` |
| MoveIt goal margin | `run_g1_precise.sh` | 30 s (correction runs inside the action) |
| Correction joint cost | `run_g1_precise.sh` (`G1_CORRECTION_JOINT_COST`) | `shoulder_pitch=4,shoulder_roll=2`: correction prefers elbow and wrist over the gravity-loaded shoulder (empty = original) |
| Correction anti-windup | `run_g1_precise.sh` (`G1_CORRECTION_LEAD_LIMIT`) | 0.012 rad: a joint that has not followed the correction may be commanded at most 12 mrad ahead of where it actually moved (0 = original) |
| IK choice | `karis_object_review_execute.py` (`--ik-margin-seeds`), `Karis_pickplace_wrist.py` (`KARIS_IK_MARGIN_SEEDS`) | if the IK solution is <0.10 rad from a joint limit, 12 extra seeds; keep one with ≥0.05 rad (0 = original) |
| Correction speed watchdog | `run_g1_precise.sh` (`G1_CORRECTION_SPEED_FILTER=1`) | abort at 0.12 rad/s for 3 samples in a row (~60 ms) or at once above 0.30 rad/s, instead of on one sample |
| Correction speed catch-up | `run_g1_precise.sh` (`G1_CORRECTION_SPEED_CATCHUP=1`, needs the filter) | a joint above 0.12 rad/s is tolerated for up to 10 samples (~200 ms) while it moves towards its command and lags it by ≤0.04 rad; away from / past the command, larger lag, >0.30 rad/s when not catching up or >0.45 rad/s when catching up still abort (0 = filter only) |
| Correction fallback band | `run_g1_precise.sh` (`G1_CORRECTION_FALLBACK_POS_TOL_M=0.005`, `..._ROT_TOL_DEG=2.0`) | if correction runs out of passes/time or stops improving before 2 mm / 1°, the goal still succeeds when the held wrist is within the original 5 mm / 2° band and calm (`WRIST_CORRECTION_PARTIAL`); safety stops still abort (0 = off) |
| Marc network and Inspire hand settings | `run_g1_precise.sh` | the tested command from `startG1_KARIS_planner.md` |

Any value can still be overridden by putting it in front of the command.

Why the speed filter: in test p2 (2026-12-04) `right_center` aborted in both
runs that day (and in r3). `right_wrist_roll_joint` stays ~0.020 rad from its
target: kp 40 x 0.02 rad = 0.8 Nm does not overcome static friction, and the
correction measured that the joint followed only 36 % of the command. When it
finally releases (stick-slip), one encoder sample exceeds 0.12 rad/s while the
joint moves only a few mrad, and the single-sample watchdog aborted. The 0.15
rad tracking watchdogs and the watchdogs of ordinary trajectory execution are
unchanged. `G1_CORRECTION_SPEED_FILTER=0` restores the original behaviour.
Tolerated spikes are logged as `WRIST_CORRECTION_SPEED_SPIKE` in `action.log`.

Why the IK margin: `right_far` and `right_outer` aborted every time with
"Correction too close to a URDF joint bound". KDL returned the first solution
from the current state, and it put `right_wrist_roll_joint` 0.000-0.007 rad
from its limit while every other joint had >0.65 rad. The arm has 7 joints,
so the same wrist pose can be reached with another elbow swivel. Correction
may move a joint 0.035 rad and keeps 0.015 rad from a bound, hence the 0.05
rad minimum. Every seed is still collision-checked by MoveIt. The planner
prints `IK margin: ... rad (joint), travel ..., N solution(s) from M seed(s)`.

Why the joint cost: after the speed filter and IK margin, the remaining
aborts were the shoulder pitch slipping (0.12-0.16 rad/s for >60 ms) during
correction. In every logged goal the shoulder pitch had sagged 10-24 mrad
under gravity, so the correction mostly commanded that joint, which also
responds worst (~36 % of the command). The solver now minimises
`sum(cost * dq^2)`. Simulated on the 12 logged p3/p4 goals with the measured
response: shoulder pitch command -35 % (25.8 -> 16.9 mrad), converged 10 -> 11
of 12. Higher costs (8/3) were worse (7/12): other joints then hit the 0.035
rad offset cap. Step cap, offset cap and joint bounds are unchanged.

Why the anti-windup: after the joint cost, p5 (2026-12-04) reached 12/14
goals (mean 1.43 mm); both aborts were `right_rotated`, where the wrist roll
stuck while the correction kept adding to its command (pass 1: -4.5 mrad
commanded, 0.02 moved; pass 2: -8 commanded, -2.8 moved). With ~15 mrad of
backlog the joint broke free at 0.17 rad/s for >60 ms and the speed watchdog
aborted. Now each joint's lead (command change minus measured change since
correction started) is limited to 6 mrad; when a joint is at its limit it is
frozen and the other joints take over the rest of the error. Simulated with
static friction on the logged goals: no limit 1/12 converged (11 slips),
6 mrad 12/12 with the largest jump 6 mrad, 5 and 4 mrad stalled (3/12, 4/12).
Without friction 6 mrad changes nothing (12/12). Logged in the banner as
`lead_limit`.

Why the speed catch-up: p6 (2026-12-07) reached 13/14 goals, wrist mean
1.34 mm (p5 1.43). The one abort, `right_rotated`, was not wind-up: the wrist
roll already lagged its goal by 24 mrad when the trajectory ended (friction),
and the first 6 mrad correction step released it. It then closed that gap at
0.17-0.21 rad/s for 3 samples and the speed filter aborted. That motion is
bounded by a gap that already exists, so it is now tolerated while every fast
joint moves towards its command, still lags it (>1 mrad) and the lag is
≤0.04 rad, for at most 10 samples in a row. Moving away from or past the
command, a larger lag, more than 10 samples or one sample >0.30 rad/s abort
as before; the 0.15 rad tracking watchdogs are unchanged. Tolerated samples
are logged as `WRIST_CORRECTION_SPEED_SPIKE ... catching up lag=...`.

Why 12 mrad and not 6 (p7, 2026-12-07): with catch-up on, p7 had no speed
aborts but 11/14 goals; the 3 aborts hit the 5-pass limit. In p6 and p7 the
stuck joints ended almost every slow goal at exactly 5.8-6.0 mrad lead with
~0 encoder motion: the limit held them just below breakaway, and the wrist
joints alone cannot remove a position error (right_far: 6.6 -> 6.4 mm in 5
passes). In p5 (no limit) stuck joints released at 4-12 mrad (wrist) and
8-20 mrad (shoulder); 20 of 23 releases were at <=12.5 mrad, jumping 2-15
mrad. Trajectory lag (<=~25 mrad) + 12 mrad lead stays within the 0.04 rad
catch-up window, so such a release is tolerated and anything larger still
aborts. The 6 mrad simulation result above assumed breakaway at 2-6 mrad,
which the robot logs show is too low.

Why 0.45 rad/s while catching up (p8, 2026-12-07): with the 12 mrad lead
limit p8 reached 13/14, no goal needed more than 4 passes (no 5-pass aborts)
and corrected goals averaged 1.15 mm. The one abort was a wrist roll
releasing at 0.324 rad/s towards its command, just over the 0.30 hard limit
(earlier maximum 0.291). A catching-up joint may now reach 0.45 rad/s; the
motion is still bounded by its lag (<=0.04 rad, ~0.1 s). Not catching up,
0.30 rad/s remains the hard limit.

## Start

Marc host, once after boot: `bash ros2_ws/scripts/marc_g1_network_routes.sh`.
To keep Marc from suspending during a run, keep a separate window with
`sudo systemd-inhibit --what=sleep:idle --why="G1 run" sleep infinity`.

Docker:
```bash
bash /workspace/scripts/run_g1_precise.sh
```
It asks for `G1_WRIST_CORRECTION_SUPERVISED`, then `run_g1.sh` asks for
`G1_REGULAR_MODE_SUPERVISED` as before. The banner must show
`G1 precise profile: band=0.002 m / 1.0 deg; correction=execute; hold=target; moveit_margin=30 s`.

## Placing: `karis_place_correction.py`

Pure functions without ROS, tested in `tests/test_precise_place.py`. All
poses are `(xyz, quat)` in the base frame (pelvis).

1. **Store the slot** pose before the hand covers it.
2. **At grasp**, store the wrist FK and the last object pose seen before the
   fingers hide it: `hand_object_transform(wrist, object)`.
3. **Inspection pose** (~10 cm above, ~15 cm beside the slot, palm to the
   camera). FoundationPose gives the part a new id, and other copies lie on
   the table. `select_held_object(detections, predict_held_object(wrist_now,
   hand_object))` picks the detection closest to the prediction (≤30 mm,
   ≤30°). Symmetric parts: pass their symmetry rotations, and the prediction
   decides the flip. **If no detection or two detections match, do not place.**
4. `placement_correction(object_now, slot, wrist_now)` gives the wrist goal
   for the held part. The hand-object offset comes from the current image,
   so a part that slipped or sits rotated is still placed correctly.
   `approach_m` gives the pre-place pose straight above it.
5. Move, look again, repeat while `placement_error(...)` is above tolerance.

### Camera pose error (bent head)

The head can bend without showing in the joint data. The tests show:

| Inspection | 1° head error → error at the slot |
|---|---|
| no correction (camera pose used directly) | ~8 mm |
| hand in the same orientation as when placing | ~2 mm (the error cancels) |
| palm turned up to the camera (~160°) | ~13 mm (the error does **not** cancel) |
| palm up, camera pose refreshed from the AprilTag | ~0 (limited by tag and FK accuracy) |

So with a palm-up inspection, first show the AprilTag on the back of the
hand: `camera_pose_from_tag(wrist, wrist_to_tag, tag_in_camera)`, then
convert the camera detections with `to_base(camera, detection)`. This needs
`wrist_to_tag` calibrated once (the tag is rigid on the hand), and the head
must not move between the tag view, the slot view and the inspection.

Open points (perception side): `wrist_to_tag` calibration, AprilTag `size` =
edge of the inner 5×5 white square (≈ 0.0235 m for a 42.3 mm 41h12 tag),
FoundationPose accuracy on a part partly hidden by the fingers.

## Kitting planner (`test4.py`, started by `karis_object_planner_launch.sh`)

First full kitting test with the precise pipeline (2026-12-07):
- The approach to the checkpoint above the part ended 8.2 mm off; correction
  reached 3.2 mm in 5 passes, the goal aborted and the pick stopped (and the
  part was no longer detected under the hand). Hence the fallback band above.
- The straight checkpoint->grasp descent failed at fraction 0.05-0.95 for
  reachable parts. Not collisions (the planning scene is empty) and not joint
  limits: MoveIt's RELATIVE jump check (1.5 x mean step) cut the path after
  the first step. The descent now retries with that check off and an
  ABSOLUTE limit of 0.20 rad per 5 mm step (observed 0.02 rad), the same
  pattern as the existing post-grip lift.
- The checkpoint is the end of the straight lift from the grasp joints, so
  the descent returns along the same path; the grasp IK uses the joint-margin
  seed search (`KARIS_IK_MARGIN_SEEDS`).
- MoveIt has no table in its scene: the joint-space move to the checkpoint is
  not checked against the table. Start from `3_arm_ready` (hand up, to the
  side); an approach from a low pose hit the table once.
