# Perception on the Eskilstuna PC (RTX 5090) over the Zenoh bridge

The perception and the Isaac FoundationPose helper run on the PC in Eskilstuna. The motion laptop in
Västerås runs the **robot-side Zenoh bridge** over the MITC VPN: the robot's camera, TF and joint
states go to the PC, and the PC's part / tray / hole poses come back to the motion laptop (and
MoveIt on it). Nobody else's laptop needs to be on.

```
robot (.213) ──DDS, robot WiFi──> motion laptop (.181) ══ VPN, Zenoh ══> PC bridge (tcp 7447) ──> perception on the PC
  camera, TF, joints                zenoh-bridge-ros2dds       <══ /karis/object_poses(_base) ══
                                    MoveIt on this laptop gets the poses locally
```

Every time: start the camera path (steps 1–4), then the helper and the perception in **fresh
containers**, each in its own tmux session on the PC (step 5: one script, or by hand), then check
in Västerås (step 6). Recreating the containers every time stops anything left over from an earlier
start; two helpers or two perceptions at once make every pose ~1 s slow.

| What you check | Where |
|---|---|
| The camera arrives on the PC | `ros2 topic hz /g1/head_camera/color/camera_info` ≈ 15 Hz on the PC (step 4) |
| One helper and one perception run | `bash docker/pc_perception.sh status`: `isaac launch: 1   fp_bridge: 1   perception launch: 1` (step 5) |
| The parts get a 6D pose | the browser <http://172.17.10.215:8081/>, or `/karis/object_poses`: `mode: track`, `fit_iou` about 0.5-0.8 (step 5) |
| The poses arrive in Västerås | `ros2 topic hz /karis/object_poses_base` on the motion laptop (step 6) |

Good to know:
- **One robot-side bridge at a time**: the motion laptop's, or `start_zenoh.ps1` on Gustav's laptop
  (`.171`), never both (the PC gets every camera frame twice, Västerås every pose twice).
- **One perception at a time**: while the PC's runs, the laptop's (`Perception_startup.md`) must be
  off, or Västerås gets two sets of poses with different part numbers.
- **One camera program on the robot**: `start_cam_both.sh`, not also `start_head_camera.sh`. It sends
  to the computers in its peer list (`.184`, `.171` and the motion laptop `.181`).
- The RTX 5090 (Blackwell) needs the Isaac image with TensorRT 10.13,
  `karis/isaac_fp:3.2-trt10.13` (the default in `docker/compose.yaml`); see
  `Isaac_TensorRT10_Blackwell.md`.
- The tray pose uses `local_data/tray_layout.yaml` (made from the tray CAD); the PC has its own copy
  in `~/perception_pipeline/local_data/`.
- The PC is shared: do not stop or remove other people's containers, images or tmux sessions. The
  commands below only touch `karis_perception`, `karis_isaac_fp` and the tmux sessions
  `karis_isaac` / `karis_perception`.

## Terminals

Everything is done from the **motion laptop**: it is on the robot WiFi (for the robot) and has the
VPN (for the PC). Each terminal is a **new terminal window (or tab) on the motion laptop**. The PC
terminals can also be opened from any other computer with the VPN.

| Terminal | How to open it | Prompt when ready |
|---|---|---|
| **Laptop** | a new terminal | `marc@Marc ~ →` |
| **Eskilstuna PC** | a new terminal, then `ssh xrs01@172.17.10.215` | `xrs01@XRS01-PC01:~$` |
| **Robot** | a new terminal, then `ssh unitree@192.168.123.213` | `unitree@ubuntu:~$` |
| **Isaac** | tmux session `karis_isaac` on the PC (step 5): `tmux attach -t karis_isaac` | `root@XRS01-PC01:.../ros2_ws#` |
| **Perception** | tmux session `karis_perception` on the PC (step 5): `tmux attach -t karis_perception` | `root@XRS01-PC01:.../local_data#` |
| **Laptop check** | a new terminal on the motion laptop (step 6) | `marc@Marc ~ →` |

The bridge, the camera, the helper and the perception all run in **tmux sessions**, so they keep
running when you close a terminal or lose the VPN. tmux in one line: `tmux new -s NAME` opens a
session, **Ctrl+B then D** leaves it running (you are back at the terminal's prompt),
`tmux attach -t NAME` goes back, `tmux ls` lists them.

## Addresses

| | |
|---|---|
| PC (Eskilstuna, over VPN) | `172.17.10.215`, user `xrs01`, repo `~/perception_pipeline` (branch `perception-pipeline`) |
| Zenoh on the PC | `tcp/172.17.10.215:7447` (tmux session `zenoh_eskilstuna`, `~/zenoh_ws/zenoh_eskilstuna.json5`) |
| Motion laptop | `192.168.123.181` (robot WiFi, `wlp0s20f3`), `192.168.123.222` (robot cable), `172.16.50.x` (VPN) |
| Motion laptop's bridge | `~/zenoh/`: `start_zenoh.sh`, `zenoh_motion.json5` (from [`zenoh/motion_laptop/`](../../zenoh/motion_laptop/)) and the `zenoh-bridge-ros2dds` v1.10.2 binary (same version as the PC) |
| Robot | `192.168.123.213` (wlan0), `192.168.123.164` (eth0) |

---

# Start

## 1. Laptop terminal: Zenoh-Bridge (Motion PC)

1. Connect the motion laptop to the robot WiFi and connect the **MITC VPN** (Plasma network applet
   in the taskbar). The WiFi must be on **5 GHz** (`iw dev wlp0s20f3 link` → `freq: 5xxx`; both
   VR-Wifi profiles are locked to 5 GHz with `802-11-wireless.band a`). On 2.4 GHz the camera
   crosses the crowded channel twice (in from the robot, out to the VPN) and only ~3 of 15 frames/s
   reach the PC.
2. Make sure `start_zenoh.ps1` on Gustav's laptop is **not** running.

3.  In a Terminal on the motion laptop:
```bash
tmux ls | grep zenoh               # "zenoh: ..." = the bridge already runs: go to step 2
tmux new -s zenoh 'bash ~/zenoh/start_zenoh.sh'
```

It must print `Zenoh bridge: robot WiFi 192.168.123.181 (peer 192.168.123.213) <-> Eskilstuna PC ...`
and **no** `WARNING: ... does not go through the VPN`. Then **Ctrl+B, D**: the bridge keeps running
in the tmux session `zenoh`.

(Instead of the motion laptop, Gustav's Windows laptop can be the robot-side bridge: PowerShell,
`cd C:\Users\gusta\zenoh`, `.\start_zenoh.ps1`. Never both.)

## 2. PC terminal: the PC's Zenoh bridge (Motion PC. Can skip, usually always on)

Open a new terminal on the motion laptop and log in to the PC:

```bash
ssh xrs01@172.17.10.215
tmux ls                            # "zenoh_eskilstuna: ..." in the list = the PC's bridge runs: go to step 3
```

If `zenoh_eskilstuna` is missing, start only the bridge (it keeps running in tmux):

```bash
tmux new-session -d -s zenoh_eskilstuna "export ROS_DISTRO=humble; zenoh-bridge-ros2dds -c ~/zenoh_ws/zenoh_eskilstuna.json5; bash"
```

(`~/start_g1_remote.sh` also starts it, but it also restarts the `g1_control` container and a web
stream: not needed for the perception.) Leave it running when you stop: others use it.

## 3. Robot terminal: the camera (Motion PC)

Open a new terminal on the motion laptop and log in to the robot:

```bash
ssh unitree@192.168.123.213                    # the robot over WiFi (or .164 over its cable)
tmux new -s cam 'bash ~/start_cam_both.sh'     # starts sending images to perception
```

It must print `Publishing 640x480 at 15 Hz ...` and every 10 s `15.0 frames/s`. Then **Ctrl+B, D**.

**Restarted the camera while the bridge from step 1 was already running?** Restart the bridge too
(laptop terminal: `tmux kill-session -t zenoh; tmux new -s zenoh 'bash ~/zenoh/start_zenoh.sh'`),
or the PC gets every frame twice or more (see Troubleshooting).

**Start the camera only this way.** A camera started by hand (`python3 g1_camera_ros2.py` in a
plain shell) uses the robot's default DDS config and reaches nobody over WiFi; it also has no
robot TF. After a robot reboot, check with `tmux ls` that `cam` and `g1_joints` exist.

`start_cam_both.sh` stops old camera/TF processes, sends over `wlan0` to the computers in its peer
list (`/tmp/cyclonedds_wlan0.xml` in the script: `192.168.123.181` for the motion laptop must be in
it), starts `/g1/joint_states` (tmux `g1_joints`) and runs `~/start_head_camera.sh ... --tf`
(camera + robot model TF `pelvis`). With `--tf` it publishes the waist/torso TF; if the motion team's
`robot_state_publisher` publishes the same frames, agree on one of them (two sources give
`TF_OLD_DATA` warnings and mixed pelvis poses).

## 4. PC terminal: does the camera arrive? (Eskilstuna PC. Not needed)

```bash
docker run --rm --network host karis/perception:humble bash -c 'source /opt/ros/humble/setup.bash; export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_DOMAIN_ID=0; timeout 8 ros2 topic list | grep -E "g1|tf"; timeout 6 ros2 topic hz /g1/head_camera/color/camera_info 2>&1 | grep average'
```

Must list the three `/g1/head_camera/...` topics, `/tf`, `/tf_static`, and `average rate: ~15`.

## 5. PC terminal: the Isaac helper and the perception (Eskilstuna PC)

Open a new terminal (on the motion laptop or any computer with the VPN) and log in to the PC:

```bash
ssh xrs01@172.17.10.215
cd ~/perception_pipeline
bash docker/pc_perception.sh
```

[`docker/pc_perception.sh`](../../docker/pc_perception.sh) does everything of the manual way below
in one go:
1. recreates the two KARIS containers (stops any old helper / perception / browser view in them),
2. starts the Isaac helper (the three part classes) in the tmux session `karis_isaac`,
3. waits until the helper is up (max 3 min; if not, it prints the helper's last lines and stops),
4. starts the perception (`rfdetr_seg_small.pth`, confidence 0.5, browser port 8081) in the tmux
   session `karis_perception`,
5. prints the status. It must end with:
   ```
   isaac launch: 1   fp_bridge: 1   perception launch: 1
   ```

The helper and the perception keep running in tmux when you close the terminal. Running the script
again restarts both (fresh containers, never two helpers).

| Command (in `~/perception_pipeline`) | What |
|---|---|
| `bash docker/pc_perception.sh` | start (or restart) |
| `bash docker/pc_perception.sh status` | sessions, containers, exactly 1 helper / 1 perception? |
| `bash docker/pc_perception.sh stop` | stop both, frees the GPU (`zenoh_eskilstuna` keeps running) |
| `tmux attach -t karis_isaac` / `tmux attach -t karis_perception` | the logs (Ctrl+B, D to leave) |

Other settings for one run, e.g. `CLASSES="Ratblock Chamfer" WEB_PORT=8082 bash docker/pc_perception.sh`
(also `ISAAC_ARGS`, `MODEL`, `CONFIDENCE`, `PERCEPTION_ARGS`; the defaults are at the top of the
script). Test without the robot, e.g. on the laptop:
`CLASSES="Ratblock Chamfer" PERCEPTION_ARGS="player:=$PWD/local_data/videos/test_video.bag player_rate:=5" bash docker/pc_perception.sh`.

### Or by hand (same result)

Use either the script or these steps, not both at once (that would start a second helper).

#### 5a. Fresh containers

This stops everything left over in the two KARIS containers (an old helper, an old perception, a browser view still holding port 8081) and starts them new from their images:

```bash
ssh xrs01@172.17.10.215
cd ~/perception_pipeline
tmux kill-session -t karis_isaac 2>/dev/null; tmux kill-session -t karis_perception 2>/dev/null
docker compose -f docker/compose.yaml --profile isaac up -d --force-recreate perception isaac_fp
docker ps --format '{{.Names}}  {{.Status}}  {{.Image}}' | grep karis_
```

Both must say `Up … seconds`, the Isaac one with `karis/isaac_fp:3.2-trt10.13`. Other containers on
the PC (e.g. `g1_curobo`) are not touched. Nothing needs building again: the builds, models and
engines are outside the containers.

#### 5b. Isaac terminal: the Isaac helper

Still in the PC terminal: open the tmux session `karis_isaac` and go into the Isaac container:

```bash
tmux new -s karis_isaac
cd ~/perception_pipeline && docker compose -f docker/compose.yaml exec isaac_fp bash
```

Inside the container (`root@XRS01-PC01:.../ros2_ws#`):

```bash
source $KARIS_WS/karis_ros_env.sh
ros2 launch karis_isaac_fp isaac_fp.launch.py classes:="Ratblock Chamfer,Rund mutter,Ihalig bojd kvadrat" refine_iterations:=3 max_depth:=2
```

Only the three part classes: the tray (`bricka`) gets its pose from its slots in the perception,
not from FoundationPose, and leaving it out saves GPU memory. Wait for
`Isaac ROS FoundationPose bridge for ['Ihalig bojd kvadrat', 'Ratblock Chamfer', 'Rund mutter'] ...`
and `Node was started` for each of the 6 nodes, then **Ctrl+B, D**: the helper keeps running in
`karis_isaac`, and you are back in the PC terminal (`xrs01@XRS01-PC01:~$`).

#### 5c. Perception terminal: the perception

Still in the PC terminal: open the tmux session `karis_perception` and go into the perception
container:

```bash
tmux new -s karis_perception
cd ~/perception_pipeline && docker compose -f docker/compose.yaml exec perception bash
```

Inside the container (`root@XRS01-PC01:.../local_data#`; the first line says
`CycloneDDS on none on 192.168.123.x found`: expected on the PC):

```bash
source $KARIS_WS/karis_ros_env.sh
ros2 launch karis_bringup perception.launch.py model:=rfdetr_seg_small.pth confidence:=0.5 web_port:=8081
```

It must print `tray 'bricka': slot layout .../tray_layout.yaml (13 slots, 8 two-hole places, ...)`.
Then **Ctrl+B, D**: the perception keeps running in `karis_perception`, and you are back in the PC
terminal.

The first registration of each class takes ~50 s after the helper starts (CUDA code prepared for
the 5090): a few `timeout after 10.0 s (register)` warnings and slow poses in the first minutes are
expected. Afterwards a tracked part takes ~10-20 ms.

No `show:=true` over ssh (no display on your screen). Instead, **watch it in a browser** on any
computer on the VPN: **http://172.17.10.215:8081/** shows the annotated image (boxes, axes, poses,
the tray and its numbered holes), the detector's masks (updated on detection frames, every 5th
frame) and the raw camera. (Port 8080 is the PC's other web stream, `stream_live.py`.) The image is
only drawn while a browser shows it. Anyone on the VPN who knows the address can watch.

## 6. Laptop check terminal: do the poses arrive in Västerås?

Open a new terminal on the motion laptop:

```bash
ros2 node list | grep zenoh                                   # /zenoh_bridge_motion
ros2 topic hz /karis/object_poses_base                        # the PC's rate; Ctrl+C to stop
ros2 topic echo /karis/object_poses_base --field objects | grep -E "object_id|mode"
```

`ros2 topic echo` needs the `karis_interfaces` package built and sourced (it defines
`ObjectPoseArray`); `ros2 topic hz` and `ros2 topic list` work without it.

MoveIt on this laptop gets the same topics if its CycloneDDS peers include `127.0.0.1` or
`192.168.123.181`, `ROS_DOMAIN_ID=0`, and `karis_interfaces` is built in its container.

---

# Look at it while it runs

- **Browser** (any computer on the VPN): <http://172.17.10.215:8081/>.
- **The helper or the perception**: a new terminal, `ssh xrs01@172.17.10.215`, then
  `tmux attach -t karis_isaac` or `tmux attach -t karis_perception` (Ctrl+B, D to leave again).
- **The motion laptop's bridge**: laptop terminal, `tmux attach -t zenoh`.
- **The robot's camera**: robot terminal, `tmux attach -t cam`.

# Stop

Only stop what nobody else uses.

1. **PC terminal** (`xrs01@XRS01-PC01:~$`, not inside a container): stop the helper and the
   perception (frees the GPU for others):
   ```bash
   cd ~/perception_pipeline
   bash docker/pc_perception.sh stop
   ```
   or by hand:
   ```bash
   tmux kill-session -t karis_perception 2>/dev/null; tmux kill-session -t karis_isaac 2>/dev/null
   docker compose -f docker/compose.yaml --profile isaac stop perception isaac_fp
   ```
   Leave the PC's `zenoh_eskilstuna` tmux session running (others use it).
2. **Laptop terminal**: `tmux kill-session -t zenoh` (the motion laptop's bridge).
3. **Robot terminal**: `tmux kill-session -t cam` (the robot's camera).

Then `exit` in the ssh terminals and close them. The next start is step 1 again (steps 1–4 are
quick when everything still runs).

---

## What goes through the bridge

| From → to | Topics |
|---|---|
| robot → PC | `/g1/head_camera/...` (colour, depth, camera_info), `/g1/joint_states`, `/tf`, `/tf_static` |
| PC → motion laptop | `/karis/object_poses_base` (pelvis frame), `/karis/object_poses` (camera frame) |
| both ways | the `/g1_xr_bridge/follow_joint_trajectory` action (as in Gustav's setup) |

Not through: the `/karis/get_objects` service (the PC bridge's config has no `service_servers` line for it)
and the `karis/*` TF frames (`/tf` only goes robot → PC; both ways would loop).

## Messages you can ignore

| Message | Why |
|---|---|
| `CycloneDDS on none on 192.168.123.x found: DDS picks one` | The PC is not on the robot network; the camera comes from the bridge on the PC itself. |
| `small network receive buffers` | A note about the PC's kernel settings; only matters if frames get dropped. |
| `TRT WARNING: The logger passed into createInferRuntime differs ...` | Several TensorRT engines in one process share one logger. |
| GXF `Using unregistered parameter` / `'min_size' ... deprecated` | From NVIDIA's graph files. |
| `sm_120 is not compatible with the current PyTorch installation` | The perception image's own PyTorch; RF-DETR uses its own, newer one. Only YOLO `.pt` is affected. |
| In the first minutes after starting the helper: `timeout after 10.0 s (register)` a few times, then `Isaac output stamped -50000 ms ... dropped` | The first registration of each class takes ~50 s (CUDA code prepared for the 5090 once per helper start). Afterwards a registration takes ~0.2 s. |
| `TF_OLD_DATA ignoring data from the past for frame waist_yaw_link ...` (many) | Two programs publish the robot's waist/torso TF with different clocks (the robot's `g1_tf` and the motion team's `robot_state_publisher`): agree on one of them (step 3). |

## Troubleshooting

**Network and bridge (motion laptop)**

| Problem | Fix |
|---|---|
| `start_zenoh.sh`: "no address 192.168.123.181" | The robot WiFi is not connected. |
| Warning "does not go through the VPN" | Connect the VPN; `ip route get 172.17.10.215` must show `src 172.16.50.x`. |
| `ip route get 192.168.123.213` says `dev enx…` | The WiFi's host routes are missing, so the cable takes the robot's traffic: reconnect the robot WiFi (its NetworkManager profile has the `/32` routes). |
| `tmux ls` has no `zenoh`, or the session shows `[exited]` | The bridge stopped: start it again (step 1) and read its last lines. |
| Zenoh `ERROR ... timestamp ...` in a bridge log | The motion laptop's and the PC's clocks differ: turn on time sync (NTP) on both. |
| Every message twice | Gustav's `start_zenoh.ps1` runs as well: stop one of them. |
| The browser shows `/g1/head_camera/...` at 30 or 45 frames/s instead of ~15 (every frame 2-3 times), only one bridge runs | The robot's camera was restarted, or the VPN reconnected, while the motion laptop's bridge kept running: each leaves one extra route in the bridge, and each forwards the same frames. Restart the bridge (laptop terminal): `tmux kill-session -t zenoh; tmux new -s zenoh 'bash ~/zenoh/start_zenoh.sh'`. After restarting the camera (step 3) or reconnecting the VPN, always restart the bridge too. |
| Only ~2-5 frames/s reach the PC, but the robot's camera says 15.0 | The motion laptop is on 2.4 GHz WiFi (`iw dev wlp0s20f3 link`: `freq: 24xx`; ping to the router 50 ms to seconds). Lock VR-Wifi to 5 GHz: `sudo nmcli connection modify <uuid> 802-11-wireless.band a` for each VR-Wifi profile (`nmcli connection show`), then reconnect the WiFi and the VPN, and restart the bridge. |
| VPN does not come back after a WiFi reconnect (`No valid secrets`) | Its password is not stored: reconnect it at the motion laptop (network applet), or `sudo nmcli --ask connection up "MITC VPN"` over SSH. |
| WSL laptop: `ssh xrs01@172.17.10.215` says `No route to host`, VPN connected | Docker's `docker0` network covers `172.17.0.0/16`, which includes the PC (`ip route get 172.17.10.215` says `dev docker0`). Move it once: add `"bip": "172.30.0.1/16", "default-address-pools": [{"base": "172.31.0.0/16", "size": 24}]` to `/etc/docker/daemon.json`, `sudo systemctl restart docker`. No manual route needed afterwards. |

**Camera (robot → PC)**

| Problem | Fix |
|---|---|
| Step 4 shows no `/g1/...` topics | Check backwards: `tmux ls` on the PC (`zenoh_eskilstuna`, step 2), the motion laptop's bridge (step 1, VPN on?), the robot's `cam` session (step 3) and `192.168.123.181` in its peer list. |
| Topics listed but no rate | The robot script runs but sends nothing: robot terminal for errors; `Device or resource busy` → another camera program runs (`start_head_camera.sh`, `teleimager.service`). |
| Poses arrive slowly / gaps | The camera crosses WiFi + VPN; large transfers on the same link slow it down. |

**Helper and perception (PC)**

| Problem | Fix |
|---|---|
| `Unsupported SM: 0xc00` in the Isaac terminal | The old image: remove an `ISAAC_IMAGE=karis/isaac_fp:3.2` line from `docker/.env` (or `git pull` for the new default), then step 5 again. |
| Helper: `deserialize` / `engine ... incompatible` | Engines from another TensorRT version or GPU in `/models`: `rm /models/*.plan`, run `prepare_models.sh` again. |
| `/karis/fp/estimate_pose is not available` in the perception | The Isaac helper (step 5) is not running yet; without it the perception publishes nothing. |
| Every pose takes ~1 s or more, GPU-Util ~0 % in `nvidia-smi` | Two Isaac helpers (or two perceptions) run, one of them broken: `bash docker/pc_perception.sh status` shows more than one. Run `bash docker/pc_perception.sh` again (fresh containers, one of each). |
| Helper: `OutOfMemory` / `Requested amount of GPU memory ... could not be allocated` | Another helper still holds the GPU memory (start again with step 5: fresh containers), or other people's programs use it (`nvidia-smi`). Start only the three part classes (the script's default). |
| `Error response from daemon: ... is not running` on `exec` | The container was stopped: step 5 again. |
| `pc_perception.sh`: "The helper did not report ready" | Read the lines it prints, or `tmux attach -t karis_isaac`: TensorRT engine or GPU memory errors (rows above). |
| `unknown class '...'` | The helper was started with `classes:=` (or `CLASSES=`) without that class. |
| `could not connect to display :0` → `process has died` | `show:=true` over ssh: there is no screen. Start without `show:=true`, with `web_port:=8081`, and use the browser. |
| `ros2 topic echo` fails with `!rclpy.ok()` | `ros2 daemon stop`, or use `--no-daemon`. |
| Browser: `http://172.17.10.215:8081/` does not load | Perception started without `web_port:=8081`? VPN on? `curl -s localhost:8081/status` on the PC works but not from outside → the PC's firewall blocks 8081 (ask the PC owner: `sudo ufw allow 8081/tcp`). |
| Browser: page loads, image stays black / "no image yet" | The perception gets no camera (step 4) or has not processed a frame yet. `http://172.17.10.215:8081/status` shows frames/s per topic. |

**Poses in Västerås**

| Problem | Fix |
|---|---|
| Bridge runs, no `/karis/...` topics on the motion laptop | Perception running on the PC (step 5, `status`)? `tmux ls` on the PC shows `zenoh_eskilstuna`? |
| `The message type 'karis_interfaces/...' is invalid` | `karis_interfaces` is not built / sourced on this laptop: use `ros2 topic hz`, or build it. |
| MoveIt doesn't see the poses | Its CycloneDDS peers include `127.0.0.1` or `192.168.123.181`, `ROS_DOMAIN_ID=0`, and `karis_interfaces` is built. |
| Västerås gets two sets of poses (different part numbers) | The laptop's perception runs too: stop it. Or two robot-side bridges run (step 1). |
