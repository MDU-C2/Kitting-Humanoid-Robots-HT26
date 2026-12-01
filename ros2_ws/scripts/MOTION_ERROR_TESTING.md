# G1 wrist motion-error test rounds

Goal: reduce the error between the **desired** wrist/palm pose and where the arm
actually ends up, one change at a time, with numbers for each stage.

All errors are computed from joint encoders + the URDF (MoveIt `/compute_fk`).
They do not see link bending, backlash or hand-mounting errors.

## What gets measured

Every execution writes one row per stage and link (`<arm>_wrist_yaw_link` and
`<arm>_palm_force_sensor`) to `/workspace/karis_goal_logs/stage_errors.csv`:

| stage | joints used | error it reveals |
|---|---|---|
| `ik` | IK solution | IK / bias-compensation offset (≈0 without bias) |
| `planned` | last point of the MoveIt plan | **planning error** (joint goal tolerance) |
| `track_end` | measured when the trajectory ends | tracking lag |
| `settled` | measured when the action server declares success / gives up | steady offset (gains, gravity model) |
| `corrected` | measured after wrist correction (only if it ran) | what correction achieves |
| `final` | median `/joint_states` 0.35 s after the action returns | **actual vs desired** (same instant as the old accuracy CSV) |

The action server writes the `track_end` / `settled` / `corrected` joints to
`/workspace/karis_goal_logs/action_stages.jsonl` (`G1_STAGE_LOG`). It does this
for every goal, including failed ones.

Normal KARIS runs (`karis_object_review_execute.py`) also write stage rows
(mode `object`). The old `<arm>_execution_accuracy.csv` is unchanged.

## Benchmark (fixed targets)

`karis_benchmark_targets.json` contains 7 right-arm and 5 left-arm wrist targets.
Each is a pose that was already planned **and executed** successfully earlier,
chosen to cover the workspace: centre, near/far × inner/outer, high, and yawed.
`left_center_mirrored` has never been executed, so review it carefully.
Before every target the arm returns to `2_arm_ready`, so each run starts from
the same pose. Every motion (home and target) is shown in RViz and needs the
operator to type `execute`. `skip` and `quit` are always available.

```bash
# Docker terminal, after the MoveIt-XR pipeline is running (run_g1.sh)
cd /workspace/scripts
python3 karis_motion_benchmark.py --arm right --run-label r0_baseline --repeats 2
python3 karis_motion_benchmark.py --arm left  --run-label r0_baseline --repeats 2
python3 karis_error_report.py /workspace/karis_goal_logs/stage_errors.csv \
    --markdown /workspace/karis_goal_logs/report.md
```

Useful options are `--only right_center,right_far_outer` and `--repeats 1`.

## Rounds (one change each, same targets)

| round | how to run | what it tests |
|---|---|---|
| `r0_baseline` | defaults | reference: current behaviour |
| `r1_tol001` | add `--goal-joint-tolerance 0.001` | planning error (IK → planned) |
| `r2_holdtarget` | restart pipeline with `G1_SUCCESS_HOLD_MODE=target bash run_g1.sh`, keep `--goal-joint-tolerance 0.001` | drift after success (settled → final) |
| `r3_bias` | add `--bias-comp-mm X,Y,Z` from the report's *Bias suggestion* (per arm) | systematic offset |
| `r4_correct2mm` | restart with `G1_WRIST_CORRECTION_MODE=execute G1_WRIST_CORRECTION_OPERATOR_ACK=G1_WRIST_CORRECTION_SUPERVISED G1_WRIST_POS_TOL_M=0.002 G1_WRIST_ROT_TOL_DEG=1.0 G1_SUCCESS_HOLD_MODE=target bash run_g1.sh` | closed-loop wrist correction inside the old 5 mm band |

Notes:
- `G1_SUCCESS_HOLD_MODE=target` keeps commanding the planned final joints after
  success instead of freezing the measured position. XR still rejects the
  retained hold if it is more than 0.003 rad from the last trajectory sample or
  more than 0.05 rad from the measured joints.
- In `r4`, goals that do not converge within the correction limits **abort**,
  and the arm is held where it is. They are still logged as `action_outcome=aborted`.
  The report counts outcomes, so the abort rate is visible.
- Don't change the velocity scaling between rounds; it changes tracking lag.

## After each round, send

- `/workspace/karis_goal_logs/stage_errors.csv`
- `/workspace/karis_goal_logs/action_stages.jsonl`
- the report output, plus anything you noticed on the robot (for example: the
  hand looked visibly off, a target was skipped and why)
