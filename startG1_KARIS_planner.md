# Unitree G1 — Marc startup, networking, MoveIt–XR and KARIS planner

**System:** Marc (Ubuntu) ↔ G1 and Kim (KARIS/YOLO)  
**Container:** `g1_xr_clean_humble`  
**Workspace:** `/workspace` inside Docker  
**Verified workflow:** KARIS object ID → MoveIt IK → MoveIt plan → RViz review → separate, operator-confirmed MoveIt execution.

**Current KARIS version documented: V11.** The corrected V9 left-arm wrist -Y-down orientation has now been physically tested and behaved as desired. V10 introduced direct object-ID input, a single `execute` approval command, and interactive 3D accuracy reports. V11 defaults to 100% requested MoveIt velocity/acceleration scaling, enables left-arm execution without a startup override, and automatically chooses an arm-specific accuracy log. It still plans only until the operator separately enters `execute` after RViz review.

> **KARIS history:** V5 adaptive IK; V6 planned-goal logging; V7 logging only after successful execution; V8 actual final wrist TF accuracy and bullseye graphs; V9 physically verified mirrored left-hand orientation; V10 interactive 3D error plotting and simpler commands; **V11 automatic left/right log paths, 1.00 scaling defaults and left execution enabled by default.**

> **Where commands run matters.** Commands marked **Marc host** must run on Ubuntu outside Docker. Commands marked **Docker terminal** run at `marc@DOCKER:/workspace`. Commands marked **G1** run after SSH into the robot. Never run two independent owners of the G1 arms simultaneously (VR/XR and MoveIt).

## 1. Physical connections and IPs

```text
                          Marc Ubuntu
                  ┌───────────┴───────────┐
                  │                       │
               Ethernet                 Wi-Fi
           enx50a03000b0dc            wlp0s20f3
                  │                       │
                  ▼                       ▼
              Unitree G1                 Kim PC
          SDK/robot .161           KARIS/YOLO .184
          SSH/eth0  .164           ROS 2 object poses
                  │                       │
                  └───────────┬───────────┘
                              ▼
                       MoveIt on Marc
```

| Endpoint / purpose | Address / interface | Notes |
|---|---|---|
| G1 robot SDK/control | `192.168.123.161`, via Marc's `enx50a03000b0dc` | Used as `G1_ROBOT_IP` in the working configuration. |
| G1 SSH/management | `unitree@192.168.123.164` | The G1's management address from the existing guide; may require its own host route. |
| Kim / KARIS ROS peer | `192.168.123.184`, via Marc's `wlp0s20f3` | Used as `G1_ROS_PEERS`. |
| Marc Wi-Fi (last observed) | `192.168.123.181/24` on `wlp0s20f3` | Check current address rather than assuming it is unchanged. |
| Marc USB Ethernet (previously observed) | `192.168.123.222/24` on `enx50a03000b0dc` | Check current address rather than assuming it is unchanged. |
| ROS 2 domain | `ROS_DOMAIN_ID=0` | Current working environment. |

**Why routing needs care:** Both Marc interfaces have used the same `192.168.123.0/24` IPv4 network. The Linux route to Kim can otherwise accidentally select Ethernet. The routing script below adds **temporary `/32` host routes**, not persistent NetworkManager settings.

## 2. Daily quick start — follow this order

### A. Marc host — plug in, inspect, and fix routing

Connect the Ethernet cable from **Marc to the G1**, and connect Marc's Wi-Fi to the network that reaches **Kim**. On **Marc host**:

```bash
ip -br -4 addr show enx50a03000b0dc
ip -br -4 addr show wlp0s20f3

ip -4 route get 192.168.123.161  # must use enx50a03000b0dc
ip -4 route get 192.168.123.184  # must use wlp0s20f3
```

**Option A — automatic, temporary routing (recommended):** save `marc_g1_network_routes.sh` on Marc and run:

```bash
bash ~/Downloads/marc_g1_network_routes.sh
```

The script checks both interfaces, adds a route **only if needed**, and verifies the chosen interface. It does **not** start Docker or control the robot, and does **not** make network settings permanent. If you copied it to your repository, use that location instead:

```bash
bash ros2_ws/scripts/marc_g1_network_routes.sh
```

**Option B — manual route fix (Marc host):**

```bash
sudo ip -4 route replace 192.168.123.161/32 dev enx50a03000b0dc
sudo ip -4 route replace 192.168.123.184/32 dev wlp0s20f3

ip -4 route get 192.168.123.161
ip -4 route get 192.168.123.184
```

If you use SSH to `192.168.123.164` and it routes over the wrong interface, add a **separate** temporary route for G1 management:

```bash
ip -4 route get 192.168.123.164
sudo ip -4 route replace 192.168.123.164/32 dev enx50a03000b0dc
```

Only apply that management route when `.164` is still the G1's Ethernet management address. `ping -I wlp0s20f3 -c 3 192.168.123.184` and `ping -I enx50a03000b0dc -c 3 192.168.123.161` can help, but a blocked ping does not by itself prove ROS 2 or the Unitree SDK is unavailable.

### B. G1 — start/check Inspire FTP hand driver

The **automatic service** is preferred when installed. On **Marc host**, connect to G1:

```bash
ssh unitree@192.168.123.164
```

On **G1**:

```bash
systemctl status g1-inspire-driver.service --no-pager -l
# If the service is installed but stopped:
sudo systemctl start g1-inspire-driver.service
```

Use the **manual driver alternative** only if the automatic service is stopped; instructions are in [Section 7](#7-g1-hand-driver-management-and-manual-alternative). Never run the service and manual driver together.

### C. Marc host — start the existing Docker environment

```bash
cd ~/dev/Kitting-Humanoid-Robots-HT26

# Only for first installation or rebuilding the image:
# bash ros2_ws/scripts/install.sh

bash ros2_ws/scripts/start.sh
```

Your container is intended to be persistent. Do not delete/rebuild it for an ordinary startup. Start the physical G1 pipeline separately; `start.sh` alone is not physical arm activation.

### D. Docker terminal 1 — start G1 / MoveIt–XR (keep running)

On **Marc host**:

```bash
docker exec -it g1_xr_clean_humble bash
```

Then **inside Docker**:

```bash
cd /workspace

env -u CYCLONEDDS_URI -u G1_ROS_EXTRA_INTERFACES \
G1_INTERFACE=enx50a03000b0dc \
G1_ROBOT_IP=192.168.123.161 \
G1_ROS_WIFI_INTERFACE=wlp0s20f3 \
G1_ROS_PEERS=192.168.123.184 \
ROS_DOMAIN_ID=0 \
G1_GRAVITY_MODEL=inspire_ftp \
G1_GOAL_CHECK_MODE=wrist \
G1_WRIST_POS_TOL_M=0.015 \
G1_WRIST_ROT_TOL_DEG=3.0 \
G1_WRIST_CORRECTION_MODE=preview \
G1_INSPIRE_FTP_ENABLE=1 \
G1_INSPIRE_FTP_MOTION=1 \
G1_INSPIRE_FTP_OPERATOR_ACK=G1_INSPIRE_FTP_SUPERVISED \
G1_INSPIRE_FTP_MOVEIT_TRAJECTORY=1 \
G1_INSPIRE_FTP_TRAJECTORY_OPERATOR_ACK=G1_INSPIRE_FTP_TRAJECTORY_SUPERVISED \
bash /workspace/scripts/run_g1.sh
```

These are the **tested settings used in this project**; avoid modifying them casually. `env -u` removes inherited DDS overrides for this launch so `run_g1.sh` can generate its own configuration. Leave this terminal and its running processes in place while planning; physical command ownership must remain with the intended MoveIt pipeline.

### E. Docker terminal 2 — start the KARIS object planner

Open another **Marc host** terminal:

```bash
docker exec -it g1_xr_clean_humble bash
```

Then **inside Docker**, with the working launcher already installed:

**Right arm (default: 100% MoveIt scaling, auto right-arm accuracy log):**

```bash
bash /tmp/karis_object_planner_launch.sh --arm right
```

**Left arm (default: 100% MoveIt scaling, verified wrist -Y down, auto left-arm accuracy log):**

```bash
bash /tmp/karis_object_planner_launch.sh --arm left
```

Both variants still require entering an object ID to plan and a separate `execute` command to move. `--arm right` can be omitted entirely because right is the default. `--allow-left-execution`, `--left-palm-axis minus-y`, both scaling options and `--accuracy-log` are **no longer required**. Optional slower planning: add `--velocity-scaling 0.30 --acceleration-scaling 0.20` when appropriate. **100% scaling is a requested percentage of configured MoveIt limits, not a promise of a particular physical speed or accuracy; inspect the planned trajectory and test only under supervision.**

The launcher should report that it found **one active MoveIt PID**, copied its ROS/DDS settings, and discovered `/karis/object_poses_base`. It also loads the KARIS Python/ROS overlay. **Do not separately `source /workspace/karis_ros_env.sh` and expect it to give your terminal the same DDS configuration as `run_g1.sh`.** The launcher deliberately replaces the environment script's DDS setting with the running MoveIt process's setting.

> The working launcher and planner have been deployed to `/tmp` during testing. **`/tmp` is not a version-controlled installation location and may disappear if the container is recreated.** See [Section 6](#6-deploy-or-update-the-karis-planner) for deployment. The launcher searches `/workspace/scripts/karis_object_review_execute.py` **before** `/tmp/karis_object_review_execute.py`. Check that it actually launches **V11**, not an old workspace copy.

### F. At the `karis>` prompt — choose, plan, review, execute

```text
karis> list
karis> ratblock_chamfer_2
```

Use the **current** object ID from `list`; track IDs can change when the object moves. KARIS reads the detection in the `pelvis` frame, searches collision-checked IK candidates for a downward-facing wrist pose, asks MoveIt to **plan only**, and publishes the planned path to RViz (`/display_planned_path`).

If MoveIt reports `IK ... code=1`, `MoveIt code=1`, and `PLAN READY`, inspect the **actual palm** orientation, collision clearances, wrist offset, table representation, and trajectory in RViz before considering movement. This planner currently targets only a **pre-grasp wrist pose**; no descent or hand closure is included.

To **reject** a plan:

```text
karis> discard
```

To **request physical execution through MoveIt** after reviewing the plan and confirming the robot/workspace is safe:

```text
karis> execute
```

There is **no second typed confirmation** in V11: the `execute` command itself is the explicit physical-motion authorization. Object selection/plan generation never moves the robot. The planner rechecks the current state and object, then sends the stored reviewed trajectory to MoveIt's `/execute_trajectory`. A plan expires after 90 seconds by default, and object movement over 20 mm invalidates it. **Only successful MoveIt executions with fresh final wrist TF get logged.**

## 3. KARIS planner options (V11)

All CLI options are supplied **when launching**, before `karis>` appears. To switch arms or change options, use `quit` and restart the launcher with new arguments.

| CLI option | Default | Function / limits |
|---|---|---|
| `--arm left` or `--arm right` | `right` | MoveIt arm group; goal link is `<arm>_wrist_yaw_link`. Left-hand mirrored orientation was physically tested; keep checking each new planned path in RViz. |
| `--left-palm-axis minus-y` | `minus-y` | **V11:** mirrored left hand: wrist **−Y** points down. `plus-y` selects original upside-down V8 orientation for planning-only comparison. Ignored on right arm. |
| `--allow-left-execution` | **On** | Left physical execution is enabled by default, but `execute` still requires a valid reviewed plan. Use `--no-allow-left-execution` to force left-arm preview-only operation. |
| `--velocity-scaling 1.00` | `1.00` | Fraction of MoveIt's configured velocity limits; allowed `(0, 1]`. The physical controller can be slower. |
| `--acceleration-scaling 1.00` | `1.00` | Fraction of MoveIt's configured acceleration limits; allowed `(0, 1]`. |
| `--height 0.15` | `0.15` m | Preferred wrist pre-grasp height above the object; allowed `0.10–0.40` m. IK search may select another allowed candidate height. |
| `--wrist-backoff 0.13` | `0.13` m | Preferred backoff in `pelvis` X; allowed `0.05–0.25` m. **Empirical, not calibrated to the palm/tool centre.** |
| `--max-ik-trials 48` | `48` | Number of automatically tried collision-checked IK candidates, `1–60`. More trials can take longer. |
| `--ik-timeout 1.5` | `1.5` s | Timeout per IK request; `0.5–5.0` s. |
| `--max-plan-age 90` | `90` s | Stored trajectory expiry window; `10–300` s. |
| `--max-start-error 0.06` | `0.06` rad | Maximum initial joint-angle mismatch before execution is refused; `0.01–0.08` rad. |
| `--accuracy-log /path/file.csv` | `/workspace/karis_goal_logs/<arm>_execution_accuracy.csv` | **V11:** CSV of successfully executed and measured goals, including object, desired wrist and actual final wrist TF, X/Y/Z and 3D errors, and orientation error. Produces `<stem>_bullseye.svg` and `<stem>_3d.html`. The older `--goal-log` spelling remains an alias, but prefer `--accuracy-log`. **Use a new filename, not a V6/V7 CSV.** |

**Example: slower, right-arm plan with default geometry:**

```bash
bash /tmp/karis_object_planner_launch.sh \
  --arm right --velocity-scaling 0.30 --acceleration-scaling 0.20
```

**Example: left arm, higher approach and more IK trials (optional overrides):**

```bash
bash /tmp/karis_object_planner_launch.sh \
  --arm left --height 0.18 --max-ik-trials 60 \
  --velocity-scaling 0.30 --acceleration-scaling 0.20
```

**Important:** The X/Y/Z target search is not a continuous moving-object follower; it calculates a new pose each time you request a new plan, with one possible refresh during IK search. On the right wrist +Y points downward; on the left wrist **−Y points downward** by default, based on mirrored Inspire FTP mounting. The V9 RViz marker shows the actual desired green **wrist +Y** arrow (which points up on the left) and a **blue** arrow for the nominal palm-facing direction (down). The corrected left orientation has been physically tested, but inspect the actual 3D hand model before each newly planned execution. Correct physical palm alignment and grasp offsets still require verification. Higher velocity/acceleration scaling affects trajectory timing, not IK success.

### Planner prompt commands

| Command | Purpose |
|---|---|
| `list` (or `ls`) | Print current detected object IDs, pelvis positions, confidence, mode and `age_s`. |
| `OBJECT_ID` (or `plan OBJECT_ID`) | Fresh object lookup → search IK → plan through MoveIt → RViz preview. **Does not execute.** |
| `plan-class CLASS_NAME` | Plan using class name; refuses ambiguous multiple objects unless it can safely match a previously selected position. |
| `execute` | Revalidate the existing plan, then authorize its MoveIt execution immediately; **no second typed confirmation**. |
| `discard` | Drop stored plan without physical movement. |
| `quit` / `exit` / `q` | Exit interactive planner. |

### Execution-accuracy logging, bullseye and 3D error graphs (V11)

**When a row is written:** only after the operator confirms `execute`, MoveIt reports **error code 1 / action status SUCCEEDED**, and the planner receives at least four fresh post-completion wrist TF readings. V8 collects up to seven readings, reporting the median final **X/Y/Z** and latest measured wrist quaternion. It checks for fresh wrist TF before requesting physical execution too. **Planning, discarding, canceling, plan expiry or failed execution never add rows.** If MoveIt succeeds but the final TF is unavailable or stale, it prints a warning and **does not log an invented measurement**.

Each completed, measured execution adds **one row** containing:

- **Object pose** from KARIS, at planning time (quaternion only if an orientation was measured).
- **Desired wrist pose** passed to MoveIt (position + quaternion).
- **Actual final wrist pose** computed from `robot_state_publisher` TF after execution (position + quaternion).
- **Signed X/Y/Z errors in millimetres**, `error_3d_mm`, and wrist orientation error in degrees. It also includes arm, object ID, timestamp, chosen approach offsets/yaw and TF stamp.

All three positions are expressed in **`pelvis`**. The goal and actual measurement both refer to `<arm>_wrist_yaw_link`, **not** the fingertip or palm centre. Error = **actual − desired** for each axis; total position error is `sqrt(dx² + dy² + dz²)` in millimetres. The *intentional* distance from the object to the desired wrist is **not** a tracking error.

**Automatically selected per-arm paths (no command-line log argument needed):**

```text
/workspace/karis_goal_logs/right_execution_accuracy.csv
/workspace/karis_goal_logs/right_execution_accuracy_bullseye.svg
/workspace/karis_goal_logs/left_execution_accuracy.csv
/workspace/karis_goal_logs/left_execution_accuracy_bullseye.svg
/workspace/karis_goal_logs/right_execution_accuracy_3d.html
/workspace/karis_goal_logs/left_execution_accuracy_3d.html
```

**Bullseye graph:** the SVG plots all signed errors in **X/Y**, **X/Z**, and **Y/Z** projections. The centre is **zero goal error**. Reference rings show **5, 10 and 15 mm**. One successfully executed, measured movement supplies a point to all three panels, revealing bias and spread along each axis. The latest execution is highlighted. The **15 mm wrist tolerance is a 3D criterion**, not a guarantee that being inside a two-axis ring meets the 3D criterion. The graph uses the latest **120 execution measurements**, while the CSV keeps the full history.

**Interactive 3D graph:** `<arm>_execution_accuracy_3d.html` shows the full X/Y/Z error cloud, the goal at (0,0,0), and 5/10/15 mm guide spheres. It is updated after a successful, measured execution and can be opened in Firefox on Marc. This is a TF-based kinematic assessment, not external metrology.

**Read the measurements inside Docker:**

```bash
ls -lh /workspace/karis_goal_logs/
tail -n 8 /workspace/karis_goal_logs/right_execution_accuracy.csv
tail -n 8 /workspace/karis_goal_logs/left_execution_accuracy.csv
```

**Copy and open the bullseye graph on Marc host:**

```bash
mkdir -p ~/Downloads/karis_logs

docker cp g1_xr_clean_humble:/workspace/karis_goal_logs/right_execution_accuracy_bullseye.svg ~/Downloads/karis_logs/
docker cp g1_xr_clean_humble:/workspace/karis_goal_logs/left_execution_accuracy_bullseye.svg ~/Downloads/karis_logs/

firefox ~/Downloads/karis_logs/right_execution_accuracy_bullseye.svg
# For left arm:
# firefox ~/Downloads/karis_logs/left_execution_accuracy_bullseye.svg
```

To analyze numeric values outside Docker, copy the matching `.csv` with `docker cp` as well. To open the interactive 3D view, on **Marc host**:

```bash
docker cp g1_xr_clean_humble:/workspace/karis_goal_logs/left_execution_accuracy_3d.html ~/Downloads/
firefox ~/Downloads/left_execution_accuracy_3d.html
```


> **Measurement limitation:** The "actual" wrist is a **model-based TF pose derived from `/joint_states`**, not an independent physical tracker or camera measurement. It assesses modeled wrist tracking to the desired MoveIt goal. It does not establish independently measured palm, fingertip, object-contact, or camera-calibration accuracy. `G1_WRIST_POS_TOL_M=0.015` and `G1_WRIST_ROT_TOL_DEG=3.0` are configured goal tolerances, not guaranteed observed accuracy.

> **Keep previous logs separate:** V6 `*_goal_poses.csv` includes merely planned poses (which might later be discarded). V7 logged only successfully executed goal poses but did not measure actual wrist TF. **Do not append V8 rows to an older CSV schema**. Use new `*_execution_accuracy.csv` paths; old logs are left untouched.

## 4. G1 startup environment variables

The tested command in Section 2D is the reference. These are **settings for `/workspace/scripts/run_g1.sh`**, not options to the KARIS Python planner.

| Variable | Working value | Intended purpose |
|---|---|---|
| `G1_INTERFACE` | `enx50a03000b0dc` | Marc interface used for Unitree SDK/physical robot communication. |
| `G1_ROBOT_IP` | `192.168.123.161` | Robot SDK address on the Ethernet path. |
| `G1_ROS_WIFI_INTERFACE` | `wlp0s20f3` | Marc interface for ROS 2 DDS traffic with Kim. |
| `G1_ROS_PEERS` | `192.168.123.184` | Kim's ROS 2 peer. |
| `ROS_DOMAIN_ID` | `0` | ROS 2 communication domain. |
| `G1_GRAVITY_MODEL` | `inspire_ftp` | XR/arm gravity model configured for the Inspire FTP setup. |
| `G1_GOAL_CHECK_MODE` | `wrist` | Wrist-pose-based goal checking. |
| `G1_WRIST_POS_TOL_M` | `0.015` | Wrist position goal tolerance, **15 mm**. |
| `G1_WRIST_ROT_TOL_DEG` | `3.0` | Wrist orientation goal tolerance, **3 degrees**. |
| `G1_WRIST_CORRECTION_MODE` | `preview` | Wrist correction in preview mode, not assumed to be an active correction. |
| `G1_INSPIRE_FTP_ENABLE` | `1` | Enable Inspire FTP integration. |
| `G1_INSPIRE_FTP_MOTION` | `1` | Enable authorized physical hand motion. |
| `G1_INSPIRE_FTP_OPERATOR_ACK` | `G1_INSPIRE_FTP_SUPERVISED` | Operator authorization for the hand-motion path. |
| `G1_INSPIRE_FTP_MOVEIT_TRAJECTORY` | `1` | Enable Inspire hand trajectories in the MoveIt path. |
| `G1_INSPIRE_FTP_TRAJECTORY_OPERATOR_ACK` | `G1_INSPIRE_FTP_TRAJECTORY_SUPERVISED` | Operator authorization for the hand-trajectory path. |

The table describes the project's selected configuration. Actual enforcement and physical behavior depend on the installed repository/controller version. **The goal tolerances are not camera calibration accuracy, nor guaranteed palm-to-object accuracy.**

## 5. ROS / DDS verification and troubleshooting

The successful setup uses `run_g1.sh` to start MoveIt with CycloneDDS on Wi-Fi and explicit peers. In testing, `karis_ros_env.sh` alone configured a *different* `CYCLONEDDS_URI` (multicast-default, no explicit peers). That allowed KARIS detections from Kim but left the G1's ROS joint states and MoveIt services undiscoverable in a separate terminal.

**Working solution:** run the KARIS planner through `karis_object_planner_launch.sh`. The launcher sources the overlay, then copies **the active `move_group` process's actual ROS/DDS environment** before launching its child planner. The parent shell may still have its older DDS settings; ROS CLI tests in the parent do not necessarily reflect the child's working environment. Avoid changing or restarting the working G1 pipeline merely because a plain `ros2 node list` is empty in another terminal.

| Symptom | What to check / do |
|---|---|
| `ROS peer 192.168.123.184 routes via Ethernet, not Wi-Fi` | On **Marc host**, run the routing script in Section 2A; verify both `ip route get` results. Do not try to repair host routes only inside Docker. |
| `No fresh complete G1 arm /joint_states`, missing `/move_group` | Use the working **KARIS launcher**, not a plain `source karis_ros_env.sh && python3 ...` run. Check that `run_g1.sh` is running and that launcher reports the active MoveIt PID. |
| `No MoveIt with readable DDS settings`, or multiple live `move_group` instances | Ensure the G1 startup is running; inspect `ps -eo pid,ppid,stat,args | grep '[m]ove_group'`. `Z` entries are zombies, not active servers. **Do not blindly kill controllers.** |
| `AMENT_TRACE_SETUP_FILES: unbound variable` | The launcher must **not** use `set -u` while sourcing ROS 2 Humble's setup files. The working launcher uses `set -eo pipefail`. |
| Planner immediately prints `Exiting without executing` | Old launcher has lost stdin because of a heredoc. Use the **interactive-fixed launcher** that restores `/dev/tty` before launching Python. |
| Left palm appears upside-down in RViz | Use V11 and `--arm left`; -Y-down is its physically tested default orientation. Ensure the launcher did not start a legacy V8 script. |
| Left `execute` is blocked | Check whether `--no-allow-left-execution` was passed or `--left-palm-axis plus-y` was selected; V11 permits normal left execution with the tested minus-y orientation, but still requires a valid plan and all execution preflight checks. |
| `IK error_code=-31` | No valid collision-checked IK for that requested pose. V8 searches nearby wrist pose candidates; check object position, arm choice, scene collisions and actual palm orientation; don't bypass collisions. |
| `Object detection is stale`, or ID changes | Run `list`, use the current ID; V8 can wait briefly for a fresh observation and offers `plan-class`, subject to ambiguity checks. |
| `PLAN READY`, but no motion | Expected: planning is **plan-only**. Review RViz, then explicitly choose `execute`; no second confirmation is requested. |
| Plan invisible in RViz | Enable MotionPlanning **Planned Path** or an appropriate display subscribing to `/display_planned_path`; check RViz is on the matching ROS/DDS environment. |
| Physical movement slower than expected | Compare planned trajectory duration with actual execution time; check `--velocity-scaling`, `--acceleration-scaling`, then controller limits if needed. Do not remove safety limits to hide a tracking problem. |
| `/tmp/karis_object_review_execute.py` not found, or `--accuracy-log` unrecognized | Deploy V11; `python3 /tmp/karis_object_review_execute.py --help` should list `--accuracy-log`. The launcher prefers `/workspace/scripts/karis_object_review_execute.py` if present, so check its `Running ...` line. |
| MoveIt reports successful execution but no accuracy row | Requires **fresh post-execution wrist TF** (`pelvis` → `<arm>_wrist_yaw_link`) and at least four readings. Check the warning in the terminal; do not replay a movement solely to repair the log. |
| Bullseye SVG absent | A successful **plan** alone creates no file. It requires a successful **execution with valid measured final wrist TF**. |
| Incompatible CSV schema | V8 received a V6/V7 goal-pose CSV. Pick a new `*_execution_accuracy.csv` path. |

Useful **read-only** checks from a shell that is known to share the working MoveIt DDS environment:

```bash
ros2 action list -t | grep -E '/move_action|/execute_trajectory'
ros2 topic info /joint_states -v
ros2 topic echo /joint_states --once --qos-reliability best_effort
ros2 param get /move_group allow_trajectory_execution
```

Do **not** rely on a successful `ros2 topic list` or `ros2 node list` alone to prove data is flowing. A separate test should confirm reception of fresh messages. The KARIS planner requires valid arm feedback before planning/execution.

## 6. Deploy or update the KARIS planner

The working examples in this document assume the launcher exists at `/tmp/karis_object_planner_launch.sh` and **V11** exists at `/tmp/karis_object_review_execute.py` **inside the container**. If you have rebuilt/recreated the container, deploy them again. After downloading the files on **Marc host**:

```bash
docker cp ~/Downloads/karis_object_review_execute_v11.py \
  g1_xr_clean_humble:/tmp/karis_object_review_execute.py

docker cp ~/Downloads/karis_object_planner_launch_interactive_fixed.sh \
  g1_xr_clean_humble:/tmp/karis_object_planner_launch.sh
```

The launcher checks `/workspace/scripts/karis_object_review_execute.py` before `/tmp/karis_object_review_execute.py`. If you maintain a version-controlled, supported copy in `ros2_ws/scripts`, ensure it is V11 and is the one selected. Do not assume copying to `/tmp` overrides an older workspace copy.

You can check the installed script's options without commanding the robot:

```bash
python3 /tmp/karis_object_review_execute.py --help | grep -E 'accuracy-log|goal-log|arm|velocity-scaling|left-palm-axis|allow-left-execution'
```

V11 accepts `--accuracy-log` (and the old `--goal-log` alias). Inspect the launcher's `Running ...` output: **it chooses `/workspace/scripts/karis_object_review_execute.py` first**, if that exists. If the launcher is selecting an older workspace copy, update the actual selected file rather than assuming `/tmp` always wins.

> **Important:** Documentation does not install the new planner. The left-hand orientation has been physically verified, and the existing wrist-TF logs contain live execution measurements. V11's simplified command-line defaults were tested offline, but V11 has not been run on the physical robot yet. Your `run_g1.sh`, ROS/DDS configuration and existing controller do not need replacing for this update.

For future reproducibility, consider storing the reviewed launcher and V11 planner under **the repository's `ros2_ws/scripts/`** and updating the normal install/start procedure to make them available at `/workspace/scripts/`. This is **not** required for the current working test; no automatic repository installation has been verified here.

## 7. G1 hand driver management and manual alternative

**On G1 (`ssh unitree@192.168.123.164`) only.** Choose **service OR manual** driver, never both.

### Option A — automatic systemd service (preferred if installed)

```bash
# Verify status and boot enablement
systemctl status g1-inspire-driver.service --no-pager -l
systemctl is-enabled g1-inspire-driver.service

# Start / stop service
sudo systemctl start g1-inspire-driver.service
sudo systemctl stop g1-inspire-driver.service

# If startup failed
sudo systemctl reset-failed g1-inspire-driver.service
sudo systemctl start g1-inspire-driver.service

# Optional: enable / disable starting at robot boot
sudo systemctl enable g1-inspire-driver.service
sudo systemctl disable g1-inspire-driver.service
```

**Initial installation or service update (only if needed):**

```bash
conda activate inspire
bash ~/install_g1_pc2_inspire_service.sh
```

**Uninstall (only if intentionally removing the service):**

```bash
bash ~/uninstall_g1_pc2_inspire_service.sh
# Alternative: additionally remove service-added routes
# bash ~/uninstall_g1_pc2_inspire_service.sh --remove-routes
```

These uninstall choices are alternatives; don't run both.

### Option B — start the hand driver manually on the G1

Use this **instead of** the running systemd service:

```bash
sudo systemctl stop g1-inspire-driver.service

# Robot-side routing (only if still appropriate to its current eth0 configuration)
sudo ip route replace 192.168.123.161/32 dev eth0 src 192.168.123.164
sudo ip route replace 192.168.123.210/32 dev eth0 src 192.168.123.164
sudo ip route replace 192.168.123.211/32 dev eth0 src 192.168.123.164

conda activate inspire
cd ~/inspire_hand_ws
python inspire_hand_sdk/example/Headless_driver_double.py
```

Keep that G1 terminal running; press `Ctrl+C` to stop it before switching back to the service. These **robot-side routes are separate** from the Marc host routing script in Section 2A. Confirm `eth0` still owns `192.168.123.164` before applying them.

## 8. Shutdown

1. At `karis>`, use `discard` if a plan remains, then `quit`. Do not leave a proposed trajectory pending.
2. Ensure G1 motion has stopped; end the MoveIt–XR physical pipeline using its supported shutdown sequence in **Docker terminal 1**. Do not interrupt active physical motion unnecessarily.
3. On Marc, the persistent container can remain running for development. If intentionally stopping it *after* all physical control has ended: `docker stop g1_xr_clean_humble`.
4. On G1, stop the manual Inspire driver with `Ctrl+C`, or stop the systemd service if required by your robot shutdown procedure.

---

**Daily checklist:** Correct Marc host routes → G1 Inspire driver (one owner) → Docker `start.sh` → Docker terminal 1 `run_g1.sh` → Docker terminal 2 KARIS **V11** launcher → `list` / `OBJECT_ID` → RViz inspection → explicit MoveIt `execute` only when safe → view executed-only accuracy CSV and bullseye SVG if fresh wrist TF was recorded.
