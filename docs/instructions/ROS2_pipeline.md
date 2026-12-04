# KARIS over ROS 2: camera → vision → motion

Everything off the robot runs **ROS 2 Humble** in Docker. The G1 keeps its own **Foxy**: it publishes its camera, its joint states and the robot model TF up to the camera (`start_cam_both.sh` on the robot).

```
 G1 PC2 (Foxy, no Docker, robot WiFi)        Vision computer (Docker, Humble, host network)            Motion laptop (MoveIt, Humble)
 ────────────────────────────────────        ──────────────────────────────────────────────           ──────────────────────────────
 g1_camera_ros2.py                    ───▶   perception  (karis/perception:humble)              ───▶  /karis/object_poses_base
   /g1/head_camera/... colour JPEG,            RF-DETR (or YOLO) segmentation, every 5th frame          → MoveIt plans the arm
   depth 16-bit PNG, camera_info, 15 Hz        KARIS tracker, tray estimator, pose averaging
 g1_tf_ros2.py (rt/lowstate, read only) ───▶   pelvis frame from TF
   TF pelvis → waist → torso_link → d435_link        │  /karis/fp/estimate_pose
 g1_joint_state_pub.py → /g1/joint_states            ▼
                                             isaac_fp  (karis/isaac_fp:3.2-trt10.13, the helper)
                                               Isaac ROS 3.2 FoundationPose (TensorRT FP16), one register +
                                               one tracking node per part class, KARIS bridge
```

The vision computer is either a laptop on the robot WiFi ([Perception_startup.md](Perception_startup.md))
or the Eskilstuna PC (RTX 5090) over the VPN: then the motion laptop's Zenoh bridge carries the
camera, TF and joints to the PC and the poses back ([Perception_on_PC_Zenoh.md](Perception_on_PC_Zenoh.md)).
Only one perception may run at a time.

## Foxy on the robot, Humble everywhere else

ROS 2 distributions can talk to each other when all sides use the same DDS implementation and the messages they share have the same definitions. This is not officially supported, so the setup keeps the shared part small ([discussion](https://discourse.openrobotics.org/t/ros-cross-distribution-communication/27335)):

- **The same DDS everywhere.** Every side uses CycloneDDS 0.10: Unitree's build on the G1 (its own DDS) and Humble's in every container. `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` is set by `karis_ros_env.sh` in the containers and by `start_head_camera.sh` on the robot.
- **Few messages cross Foxy↔Humble.** Only standard messages cross the distribution boundary: the camera (`sensor_msgs/CompressedImage`, `CameraInfo`), `sensor_msgs/JointState` and `tf2_msgs/TFMessage`; their definitions did not change between Foxy and Humble. The robot reads its joints with the Unitree SDK (`rt/lowstate`, read only) and publishes them as these messages.
- **KARIS messages stay on Humble.** `karis_interfaces` messages travel only between the Humble containers.

## FoundationPose: in the Isaac helper

FoundationPose runs only in the `isaac_fp` helper container: NVIDIA Isaac ROS 3.2
FoundationPose with TensorRT FP16 engines. Tracking takes ~45–70 ms per part on an RTX 3060
laptop GPU and ~18 ms on the Eskilstuna PC's RTX 5090; registering a new part ~0.25 s on the
5090 (`local_data/results/RESULTS.md`, Table C). It needs an RTX GPU, NVIDIA driver ≥ 560, and
native Linux (on WSL it is unofficial but works); the RTX 50xx needs the TensorRT 10.13 image
([Isaac_TensorRT10_Blackwell.md](Isaac_TensorRT10_Blackwell.md)). Each part class has its own
engines: one class fits on the 6 GB laptop GPU, all three on the 5090. The perception image has
no FoundationPose of its own (the earlier PyTorch backend was removed).

Only FoundationPose itself is in the helper. Detection, matching detections to tracks, re-detection, drift handling (re-register when the rendered part and its mask overlap less than IoU 0.2), ids, topics and TF stay in the KARIS perception, so motion planning sees no difference.

Two steps after FoundationPose, also in the perception:

- **Pose averaging** (`pose_average.py`): each published part pose is the mean of its last 10
  tracked poses; it restarts when the part moves more than 5 mm / 6° or is registered again. The
  round nut averages only its symmetry axis. Settings `pose_average*` in `perception.yaml`.
- **Tray and slots** (`tray_pose.py`): not FoundationPose. A RANSAC plane through the tray's depth,
  the detected slots matched to the CAD slot layout (`local_data/tray_layout.yaml`, made by
  `ros2 run karis_perception make_tray_layout`), and a state per slot (empty, filled, not seen).

The helper is called once per part per frame. Images go to it only with the first call of each frame. Isaac's tracking state for every part is kept by the helper.

## The interface between vision and motion (`karis_interfaces`)

| Name | Type | What |
|---|---|---|
| `/karis/object_poses` | `karis_interfaces/ObjectPoseArray` | every part in the current frame, in the camera optical frame |
| `/karis/object_poses_base` | `karis_interfaces/ObjectPoseArray` | the same in `pelvis` (when the robot model runs) |
| TF `head_camera_color_optical_frame → karis/<object_id>` | tf2 | one frame per part, e.g. `karis/rund_mutter_1` |
| `/karis/get_objects` | `karis_interfaces/srv/GetObjects` | ask for parts by class or id, in any TF frame |
| `/karis/reset`, `/karis/detect_now` | `std_srvs/srv/Trigger` | start over / run the detector now |
| `/karis/markers`, `/karis/viz/annotated/compressed`, `/karis/viz/masks/compressed` | MarkerArray, CompressedImage | RViz boxes, the live overlay and the detector's masks (also in the browser: `web_port:=8081`) |
| `/karis/save_tray_layout` | `std_srvs/srv/Trigger` | measure the tray's slot layout with the camera (overwrites the CAD one) |
| `/karis/fp/estimate_pose` | `karis_interfaces/srv/EstimatePose` | internal: perception ↔ Isaac helper |

Each `ObjectPose` carries:

- `object_id`: lower case with underscores, e.g. `rund_mutter_1`. It stays the same while the part is tracked.
- `class_name` and `confidence`.
- `mode`: `register`, `track` or `centre`.
- `pose`: the frame of the CAD model, averaged over the last 10 tracked poses.
- `box_pose` and `box_size`: the tight bounding box.
- `fit_iou` and `age_s`.

Tray slots (classes without a mesh) have `has_orientation: false`; only their position is valid.

## Packages and files

| Path | Runs in | Contents |
|---|---|---|
| `ros2_ws/src/karis_interfaces` | every container | messages, services |
| `ros2_ws/src/karis_perception` | perception | `pose_estimator` (with `tracker.py`, `tray_pose.py`, `pose_average.py`), `web_view`, `camera_player`, `bag_reindex`, `make_isaac_meshes`, `make_tray_layout` |
| `ros2_ws/src/karis_isaac_fp` | isaac_fp | `isaac_fp.launch.py` (Isaac ROS FoundationPose nodes), `fp_bridge` |
| `ros2_ws/src/karis_task` | MoveIt | `pose_listener` (prints the poses the perception publishes) |
| `ros2_ws/src/karis_bringup` | perception, MoveIt | launch file (`perception.launch.py` incl. the camera mount TF), `config/perception.yaml` |
| `robot/` | the G1 | `start_head_camera.sh` (camera, and with `--tf` the robot model TF `pelvis → d435_link` from the real waist joints), `g1_camera_ros2.py`, `g1_tf_ros2.py`, `g1_waist_reader.py` |
| (not here) `g1_description`, `g1_moveit_config`, `g1_xr_bridge`, `install.sh`, `start.sh`, `run_g1.sh` | MoveIt | the motion team's MoveIt stack and container: on their branch `feature/g1-xr-clean-deployment` |
| `ros2_ws/karis_ros_env.sh`, `ros2_ws/build.sh` | every container | environment and build. Each container builds into its own folders (`install_perception/`, `install_isaac/`, `install/`), chosen by `KARIS_ROLE`. |
| `docker/compose.yaml`, `docker/setup_env.sh`, `docker/.env.example`, `docker/compose.wsl.yaml` | vision computer | the perception and Isaac containers |
| `docker/perception/Dockerfile` | | Ubuntu 22.04, Humble, PyTorch 2.4 (for YOLO), Ultralytics ≥ 8.4, RF-DETR (own venv); no FoundationPose |
| `docker/isaac_fp/` | | `build.sh`, `Dockerfile` (on NVIDIA's Isaac ROS 3.2 base image), `prepare_models.sh` (NGC models → TensorRT engines) |
| `robot/g1_camera_ros2.py`, `robot/start_head_camera.sh` | G1 (Foxy) | camera → ROS 2 topics |
| (only on the robot) `~/start_cam_both.sh`, `~/g1_bridge/g1_joint_state_pub.py` | G1 (Foxy) | the usual camera start: WiFi DDS with the peer list, `/g1/joint_states`, then `start_head_camera.sh --tf` |
| `docker/pc_perception.sh` | Eskilstuna PC | start / status / stop of the Isaac helper and the perception in tmux |
| `zenoh/motion_laptop/` | motion laptop | `start_zenoh.sh` + `zenoh_motion.json5`: the Zenoh bridge to the Eskilstuna PC |
| `local_data/results/` | | the measured results for the report (`RESULTS.md`) and the scripts that made them |

All code is in the ROS 2 packages: the detector, tracker and helpers in `karis_perception/karis_perception/`, the part classes with their CAD meshes in `karis_perception/config/classes.yaml` and `karis_perception/meshes/`, and every setting (confidence, detector rate, depth range, ...) in `karis_bringup/config/perception.yaml`. Only local data stays in `local_data/` (`$KARIS_DIR`): the trained models (`models/`), test photos and recordings, and the generated `meshes_isaac/`.

---

## One-time setup

### 1. The vision computer

You need:

- an NVIDIA GPU, with driver ≥ 560 for the Isaac helper (CUDA 12.6);
- Docker Engine with the Docker Compose plugin;
- the [NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html).

Native Ubuntu 22.04 is best. The team's Ubuntu PC is a good choice if it has an RTX GPU.

**Network:**
- Be on the robot network: by cable, or on the team router.
- Make the receive buffers bigger, so camera frames are not dropped. Run this on the host, not in a container:
  ```bash
  sudo sysctl -w net.core.rmem_max=33554432 net.core.rmem_default=8388608
  printf 'net.core.rmem_max=33554432\nnet.core.rmem_default=8388608\n' | sudo tee /etc/sysctl.d/10-karis-dds.conf
  ```

**Only on Windows + WSL 2:**

- **Networking.** The G1 must be able to reach the containers, so WSL needs mirrored networking. Put this in `C:\Users\<you>\.wslconfig`:
  ```ini
  [wsl2]
  networkingMode=mirrored
  ```
  Then run in PowerShell as administrator:
  ```powershell
  Set-NetFirewallHyperVVMSetting -Name '{40E0AC32-46A5-438A-A0B2-2B479E8F2E90}' -DefaultInboundAction Allow
  wsl --shutdown
  ```
- **Docker.** Use Docker Engine inside WSL, not Docker Desktop.
- **Compose.** Add `-f docker/compose.wsl.yaml` to every compose command.
- **Isaac helper.** Isaac ROS is not officially supported on WSL. If the helper fails there, run it on a Linux PC: the perception container finds it over the network.

### 2. Repo and settings

```bash
cd ~
git clone https://github.com/MDU-C2/Kitting-Humanoid-Robots-HT26.git
cd Kitting-Humanoid-Robots-HT26
bash docker/setup_env.sh                # writes docker/.env (paths of this clone); --robot <ip> for WiFi
```

Nothing in the repo has to be edited by hand: `setup_env.sh` takes the paths from where you
cloned it, and inside the containers `$KARIS_REPO` (the repo) and `$KARIS_DIR` (`local_data/`, the local
data folder) point to it. Models (`local_data/models/`), test data and the Docker images stay on
each computer (not in git).

### 3. Perception container

```bash
docker compose -f docker/compose.yaml build perception        # 10-30 min the first time (downloads)
docker compose -f docker/compose.yaml up -d perception
docker compose -f docker/compose.yaml exec perception bash
# inside:
bash $KARIS_WS/build.sh
python3 -c "import torch, rclpy; print(torch.cuda.is_available())"          # True
```

### 4. Isaac helper

```bash
bash docker/isaac_fp/build.sh                                   # NVIDIA's Isaac ROS 3.2 base + KARIS layer (large)
docker compose -f docker/compose.yaml exec perception \
    bash -ic "ros2 run karis_perception make_isaac_meshes"      # CAD meshes -> textured OBJ in KARIS_DIR/meshes_isaac
docker compose -f docker/compose.yaml --profile isaac up -d isaac_fp
docker compose -f docker/compose.yaml exec isaac_fp bash
# inside:
/opt/karis/prepare_models.sh      # downloads FoundationPose ONNX from NGC, builds TensorRT engines (minutes)
bash $KARIS_WS/build.sh
```
Run `make_isaac_meshes` again after changing `classes.yaml` (and rebuild first). Run `prepare_models.sh --force` again after changing GPU or driver.

### 5. The G1

```bash
scp robot/*.py robot/start_head_camera.sh unitree@192.168.123.164:~/
```

`start_cam_both.sh` and `g1_bridge/` are already on the robot (not in the repo).

### 6. MoveIt container (motion team)

The MoveIt container and its scripts (`install.sh`, `start.sh`, `run_g1.sh`) are on the motion team's branch `feature/g1-xr-clean-deployment` and run on their laptop. Inside it, build the KARIS motion nodes from this repository once: `bash /workspace/build.sh && source /workspace/karis_ros_env.sh`.

---

## Every day

Step by step: [Perception_startup.md](Perception_startup.md) (laptop) or
[Perception_on_PC_Zenoh.md](Perception_on_PC_Zenoh.md) (Eskilstuna PC). In short:

**G1** (`ssh unitree@192.168.123.213`, choose 1 = Foxy):
```bash
tmux new -s cam 'bash ~/start_cam_both.sh'     # camera + TF + joint states over WiFi
```

**Perception** (`docker compose -f docker/compose.yaml up -d perception`, then `... exec perception bash`):
```bash
ros2 topic hz /g1/head_camera/color/image_raw/compressed       # ~15 Hz: the camera arrives
ros2 launch karis_bringup perception.launch.py model:=rfdetr_seg_small.pth web_port:=8081   # needs the Isaac helper running
```

**Isaac helper** (start it first; `docker compose -f docker/compose.yaml --profile isaac up -d`, then `... exec isaac_fp bash`):
```bash
ros2 launch karis_isaac_fp isaac_fp.launch.py                      # all classes in meshes.yaml
ros2 launch karis_isaac_fp isaac_fp.launch.py classes:="Rund mutter,Ratblock Chamfer"   # less GPU memory
```

**MoveIt container** (motion team, their laptop; each shell: `source /workspace/karis_ros_env.sh`):
```bash
bash /workspace/scripts/run_g1.sh          # their MoveIt stack (robot model, move_group, arm control); see their README
ros2 run karis_task pose_listener          # second shell: prints the poses in pelvis
```
Perception tests without MoveIt/arm control: the robot publishes the robot model TF itself, `bash ~/start_cam_both.sh` on the G1 (it runs `start_head_camera.sh --tf`; see `Perception_startup.md`). Never together with `run_g1.sh`: they publish the same TF.

**Try it** (any container):
```bash
ros2 topic echo /karis/object_poses_base --once
ros2 service call /karis/get_objects karis_interfaces/srv/GetObjects "{class_name: 'Rund mutter', target_frame: 'pelvis', fresh: true}"
ros2 run rqt_image_view rqt_image_view /karis/viz/annotated        # transport "compressed"
```

**Without the robot:** add `player:=...` to the perception launch. There is no robot model TF then, so only `/karis/object_poses` (camera frame), not `/karis/object_poses_base`. Step by step: [ROS2_video_test_quickstart.md](ROS2_video_test_quickstart.md).

- **A recording:** `player:=$KARIS_DIR/videos/<name>.bag`, or a frame folder with `timestamps.csv`.
- **The image-test photos:** `player:=$KARIS_DIR/data`. It needs `rgb/`, `depth/` and `cam_K/` subfolders. Each photo is shown as a still camera view for `player_still_s` seconds (default 20). The perception is reset at every new photo, so parts of one photo are not carried into the next. For photos with many parts use e.g. `player_still_s:=40`.

## Troubleshooting

| Problem | Fix |
|---|---|
| `/g1/head_camera/...` topics not visible | All sides must use `ROS_DOMAIN_ID=0`. The line printed by `karis_ros_env.sh` must name the 192.168.123.x interface. The robot's camera sends without multicast, only to its peer list: run `bash docker/setup_env.sh --robot 192.168.123.213` (cable: `--cable`), recreate the containers, and check that this computer's address is in `start_cam_both.sh` on the robot. |
| Topics listed but few frames | Receive buffers (setup 1), then the firewall. |
| G1 side errors | See `robot/start_head_camera.sh`: conda env (`CONDA_ENV=...`), `teleimager.service`, interface (`ROBOT_IF=eth0`). |
| "not available: is the Isaac helper running?" | Start `isaac_fp.launch.py`. `ros2 service list` must show `/karis/fp/estimate_pose`. |
| Isaac helper: missing engines or meshes | `/opt/karis/prepare_models.sh` in the helper; `make_isaac_meshes` in perception. |
| Isaac helper: out of GPU memory | Each class has its own engines: start fewer classes (`classes:=...`), or use the Eskilstuna PC. |
| Isaac helper: timeouts | Check the log of `karis_fp_container`. After a failed registration, Isaac ignores new input of that class for up to 5 s, so the next calls can time out too; they recover on their own. |
| Bridge says "meshes.yaml is from an older make_isaac_meshes" | Run `make_isaac_meshes` again; the meshes are now written centred. |
| No `/karis/object_poses_base` | No robot model TF: `start_cam_both.sh` (with `--tf`) on the G1, or the motion team's `run_g1.sh`, is not running, so there is no TF `pelvis → camera`. |
| RViz drops `karis/*` frames | Outputs use the vision computer's clock (`stamp_source: now`); keep that unless chrony syncs the G1. |
| `InvalidParameterTypeException` | Humble checks types: write decimals, e.g. `-p confidence:=0.60`. |
