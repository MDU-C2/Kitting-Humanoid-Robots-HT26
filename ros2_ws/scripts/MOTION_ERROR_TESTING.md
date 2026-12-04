# G1 wrist motion-error iteration

Goal: reduce the difference between the desired wrist/palm pose and where the
arm actually ends up, one change per round, measured on the same fixed targets.

On `feature/g1-motion-error-iteration` every change is behind a flag or
environment variable that defaults to the old behaviour. On
`feature/g1-precise-place` the planner default is `--goal-joint-tolerance
0.001` (r1) and `run_g1_precise.sh` starts the r3 settings; see
`PRECISE_PLACE.md`. To repeat r0 there, pass `--goal-joint-tolerance 0.01`
and start the pipeline with `run_g1.sh`.

## Why the error exists (starting hypotheses)

| Source | Where | Expected effect |
|---|---|---|
| MoveIt joint goal tolerance ±0.01 rad around the IK solution | `karis_object_review_execute.py` | ~2.7 mm mean, ~6.7 mm max wrist error from planning alone (offline FK) |
| Success declared inside 5 mm / 2°, then XR holds the **measured** joints | `ros2_headless_moveit_action.py` | residual error is frozen; the P-term becomes zero, so only gravity feed-forward holds the arm and the arm can sag further |
| kp 80 (shoulder/elbow), kp 40 (wrist), no integral term | XR motor control | gravity-model error becomes a steady, pose-dependent offset |
| Wrist correction only in `preview` | action server | never closes the remaining error |

Historical logs (`karis_goal_logs/*_execution_accuracy.csv`): right arm 421 runs,
mean 3D 4.1 mm, mean X/Y/Z −1.5/−0.9/−1.0 mm, scatter (sd) 2.2/2.7/2.3 mm.
Left arm 27 runs, mean 7.0 mm. Those logs compared actual against the IK target,
so planning and execution error were mixed. This setup separates them.

## What is logged

Every executed goal writes one row per **stage × link** to
`/workspace/karis_goal_logs/stage_errors.csv`, always compared with the
**desired** pose:

| Stage | Joint values from | Shows |
|---|---|---|
| `ik` | IK solution | sanity check (≈0, or equal to the bias compensation) |
| `planned` | last point of the MoveIt plan | planning error (joint goal tolerance) |
| `track_end` | measured when the trajectory stream ends | tracking lag |
| `settled` | measured when the action server declares success (or at the end of the 2 s window) | steady offset from gains and gravity |
| `corrected` | measured after wrist correction (only when it runs) | what correction achieves |
| `final` | measured by the planner 0.35 s after the result | the end result, including drift after HOLD |

Links: `<arm>_wrist_yaw_link` (the planned link) and `<arm>_palm_force_sensor`
(the hand). Each row also has the 7 joint values, each joint's offset from
the IK solution (mrad), the action-server outcome, max tracking error, settle
time and all active flags (`flags_json`).

`track_end`, `settled` and `corrected` come from the action server's
`G1_STAGE_LOG` (`/workspace/karis_goal_logs/action_stages.jsonl`, one JSON line
per goal, written in `finally`, never raises). Failed and aborted moves are
logged too.

**Caveat:** every number is joint encoders + URDF. Link bending, backlash,
encoder offsets and hand-mounting errors are invisible. An external
measurement (e.g. an AprilTag on the hand seen by the head camera) should
become an extra stage once available.

## Files

| File | Role |
|---|---|
| `scripts/karis_motion_benchmark.py` | fixed-target benchmark: home → IK → plan → RViz → typed `execute` |
| `scripts/karis_benchmark_targets.json` | 7 right + 5 left pelvis-frame wrist targets taken from past successful executions; `left_center_mirrored` has **never** been executed |
| `scripts/karis_motion_stages.py` | pose maths, `/compute_fk`, `StageRecorder` |
| `scripts/karis_error_report.py` | per-stage stats, error added per step, per-joint offsets, per-target error, round comparison, suggested `--bias-comp-mm` (stdlib only) |
| `scripts/karis_object_review_execute.py` | new flags `--goal-joint-tolerance`, `--bias-comp-mm`, `--stage-log`, `--action-stage-log`, `--run-label`; logs stages after every execution |
| `src/g1_xr_bridge/g1_stage_log.py` | action-server JSONL writer |
| `src/g1_xr_bridge/ros2_headless_moveit_action.py` | `G1_STAGE_LOG_V1`, `G1_SUCCESS_HOLD_MODE=measured|target` |
| `src/g1_xr_bridge/xr_headless_moveit.py` | accepts a retained HOLD when `G1_SUCCESS_HOLD_MODE=target` (0.05 rad / 0.003 rad limits unchanged) |
| `scripts/run_g1.sh` | exports and validates `G1_SUCCESS_HOLD_MODE`, `G1_STAGE_LOG` |
| `tests/test_motion_error_iteration.py` | 18 offline tests, including `execute()` against stubbed ROS and a fake XR |

`karis_object_review_execute.py` imports `karis_motion_stages.py`, and the
benchmark imports both. **Always copy them together** (e.g. to `/tmp`).

Note: `karis_object_planner_launch.sh` runs `/workspace/scripts/test4.py`
first if it exists (the pick/place planner). That planner is **not**
instrumented, so KARIS object runs through the launcher do not write stage
rows yet; the benchmark does not depend on it.

## Before the first round

1. Restart the pipeline so the action server and XR load the new code.
   Docker terminal 1, the tested project command (see `startG1_KARIS_planner.md`):
   ```bash
   cd /workspace
   env -u CYCLONEDDS_URI -u G1_ROS_EXTRA_INTERFACES \
   G1_INTERFACE=enx50a03000b0dc G1_ROBOT_IP=192.168.123.161 \
   G1_ROS_WIFI_INTERFACE=wlp0s20f3 G1_ROS_PEERS=192.168.123.184 ROS_DOMAIN_ID=0 \
   G1_GRAVITY_MODEL=inspire_ftp G1_GOAL_CHECK_MODE=wrist \
   G1_WRIST_POS_TOL_M=0.015 G1_WRIST_ROT_TOL_DEG=3.0 G1_WRIST_CORRECTION_MODE=preview \
   G1_INSPIRE_FTP_ENABLE=1 G1_INSPIRE_FTP_MOTION=1 \
   G1_INSPIRE_FTP_OPERATOR_ACK=G1_INSPIRE_FTP_SUPERVISED \
   G1_INSPIRE_FTP_MOVEIT_TRAJECTORY=1 \
   G1_INSPIRE_FTP_TRAJECTORY_OPERATOR_ACK=G1_INSPIRE_FTP_TRAJECTORY_SUPERVISED \
   bash /workspace/scripts/run_g1.sh
   ```
   The banner must show
   `G1 motion-error: success_hold=measured; correction=preview; stage_log=...`.
   The tested success band is **15 mm / 3°**, not the 5 mm / 2° code
   default. For later rounds, put the extra variables (e.g.
   `G1_SUCCESS_HOLD_MODE=target`) in front of the same command.
2. Docker terminal 2: run the benchmark through `karis_benchmark_launch.sh`.
   Like the KARIS launcher, it copies the DDS settings of the running
   `move_group`; a plain `python3` call cannot see `/joint_states`.
3. Each target costs about two approvals (home + target). 7 targets × 2
   repeats ≈ 28 typed `execute`. Use `--only right_center,right_far` or
   `--repeats 1` for a short first try.
4. Repeat rounds on already-executed targets can add `--auto-execute`. A
   plan then moves after a 3 s delay without typing, but only if it is a
   direct joint path: no joint leaves its start/goal range by more than
   0.10 rad, no joint travels more than 3.0 rad, and the plan lasts at most
   15 s. Any other plan prints why and asks as usual. The run asks once for
   `auto` to confirm someone is at the robot with the physical stop.
   Ctrl-C stops the benchmark (not a moving arm).

## Rounds (one change each, same targets)

Docker terminal. Use 3 repeats if time allows: with ~2 mm scatter, 14 samples
cannot reliably resolve changes below ~1.5 mm.

**r0_baseline: defaults**
```bash
bash /workspace/scripts/karis_benchmark_launch.sh --arm right --run-label r0_baseline --repeats 2 \n  --goal-joint-tolerance 0.01
```

**r1_tol001: tighter planning tolerance**
```bash
bash /workspace/scripts/karis_benchmark_launch.sh --arm right --run-label r1_tol001 --repeats 2 \
  --goal-joint-tolerance 0.001
```

**r2_holdtarget: keep commanding the target after success** (restart pipeline)
```bash
G1_SUCCESS_HOLD_MODE=target bash /workspace/scripts/run_g1.sh
bash /workspace/scripts/karis_benchmark_launch.sh --arm right --run-label r2_holdtarget --repeats 2 \
  --goal-joint-tolerance 0.001
```

**r3_correct2mm: closed-loop wrist correction, tighter band** (restart pipeline)
```bash
G1_GOAL_CHECK_MODE=wrist G1_WRIST_CORRECTION_MODE=execute \
G1_WRIST_CORRECTION_OPERATOR_ACK=G1_WRIST_CORRECTION_SUPERVISED \
G1_WRIST_POS_TOL_M=0.002 G1_WRIST_ROT_TOL_DEG=1.0 G1_SUCCESS_HOLD_MODE=target \
G1_MOVEIT_GOAL_MARGIN_S=30 bash /workspace/scripts/run_g1.sh
bash /workspace/scripts/karis_benchmark_launch.sh --arm right --run-label r3_correct2mm --repeats 2 \
  --goal-joint-tolerance 0.001
```
Note: with a 2 mm band the success check itself becomes stricter, so goals
that previously succeeded inside 5 mm now enter correction (or abort if it
stalls). Watch the outcome counts in the report.
Correction runs inside the action after the trajectory (also for home
moves), so MoveIt needs `G1_MOVEIT_GOAL_MARGIN_S=30`; with the default 3 s
it cancels with TIMED_OUT (-6) during the second or third pass. Setting the
parameter at runtime does not help: MoveIt reads it only at startup. Targets
at the edge of the workspace (e.g. `right_far`) can abort with "Correction
too close to a URDF joint bound"; that is the safety limit working.

**r4_bias: constant offset, only if a significant bias remains**
```bash
bash /workspace/scripts/karis_benchmark_launch.sh --arm right --run-label r4_bias --repeats 2 \
  --goal-joint-tolerance 0.001 --bias-comp-mm <value from the report>
```
The gravity error depends on the pose, so a single offset can only remove
the average part. It goes last for that reason.

Repeat the chosen configuration for the left arm (`--arm left`).

## After each round

```bash
python3 /workspace/scripts/karis_error_report.py /workspace/karis_goal_logs/stage_errors.csv
python3 /workspace/scripts/karis_error_report.py /workspace/karis_goal_logs/stage_errors.csv \
  --arm right --link wrist --labels r0_baseline,r1_tol001
```

Send back `stage_errors.csv`, `action_stages.jsonl`, the report output and
anything you saw on the robot. The next change is chosen from the step that
adds the most error and from which joints carry the offset.

## Safety (unchanged)

* Every physical motion (home and target) needs a typed `execute` after RViz review.
* All planner checks still run: plan age, start-state match, waypoint collision recheck, `allow_trajectory_execution`.
* `G1_SUCCESS_HOLD_MODE=target` uses the same retained-HOLD path as wrist correction; XR refuses it if the target is >0.05 rad from measured or jumps >0.003 rad, and the action server then falls back to the original measured HOLD.
* Correction still requires `G1_WRIST_CORRECTION_OPERATOR_ACK`.
* Nothing here is an emergency stop. Keep the physical stop ready.

## Offline tests

```bash
cd /workspace/tests   # or ros2_ws/tests
for f in test_*.py; do python3 -m unittest "${f%.py}"; done
```
