#!/usr/bin/env bash
# Report item 3: pipeline timing per segmentation model, on the recorded video (same input for all).
# Runs ON THE PC in ~/perception_pipeline. Uses ROS domain 42 (isolated from the robot camera and the
# Zenoh bridge), stops the live perception first and starts it again at the end.
#   bash local_data/results/pipeline_timing.sh  (copy it to the PC first) [run_seconds]
# Note: closing a tmux session does NOT stop the programs started with `docker compose exec` in it;
# a perception is stopped with Ctrl+C in its pane and checked (stop_perception).
set -uo pipefail
cd ~/perception_pipeline
RUN_S="${1:-180}"
OUT=local_data/report/pipeline_timing
VIDEO="$PWD/local_data/videos/test_video.reindexed.bag"
MODELS="rfdetr_seg_nano.pth rfdetr_seg_small.pth rfdetr_seg_medium.pth rfdetr_seg_nano.pth"
mkdir -p "$OUT"
log() { echo "[$(date +%H:%M:%S)] $*"; }
last() { tmux capture-pane -p -t karis_perception -S -5 2>/dev/null | grep processed | tail -1 | sed 's/.*]: //'; }
in_container() { docker exec karis_perception pgrep -fc "$1" 2>/dev/null || echo 0; }

perception_cmd() {   # $1 = model file
    echo "cd ~/perception_pipeline && docker compose -f docker/compose.yaml exec perception bash -ic 'source \$KARIS_WS/karis_ros_env.sh; ros2 launch karis_bringup perception.launch.py model:=$1 confidence:=0.5 web_port:=8081 player:=$VIDEO player_rate:=15; exec bash'"
}
wait_for() {         # $1 = regex in the perception pane, $2 = timeout s; 0 = found
    local t=0
    while [ "$t" -lt "$2" ]; do
        tmux capture-pane -p -t karis_perception -S -300 2>/dev/null | grep -qE "$1" && return 0
        sleep 5; t=$((t + 5))
    done
    return 1
}
running() {          # perception launch, video players, RF-DETR helpers in the container
    echo "launch $(in_container 'bin/ros2 launch karis_bringup'), player $(in_container 'lib/karis_perception/camera_player'), rfdetr helper $(in_container 'rfdetr_server.py')"
}
stop_perception() {  # Ctrl+C, wait until everything of it is gone; force if needed
    tmux send-keys -t karis_perception C-c 2>/dev/null
    for _ in $(seq 1 24); do
        [ "$(in_container 'bin/ros2 launch karis_bringup')" = 0 ] && [ "$(in_container 'rfdetr_server.py')" = 0 ] \
            && [ "$(in_container 'lib/karis_perception/camera_player')" = 0 ] && break
        sleep 5
    done
    if [ "$(in_container 'bin/ros2 launch karis_bringup')$(in_container 'rfdetr_server.py')$(in_container 'lib/karis_perception/camera_player')" != 000 ]; then
        log "  still running after 2 min ($(running)): stopping them"
        docker exec karis_perception pkill -INT -f 'bin/ros2 launch karis_bringup'; sleep 10
        docker exec karis_perception pkill -KILL -f 'rfdetr_server.py|lib/karis_perception/(camera_player|pose_estimator|web_view)'; sleep 3
    fi
    tmux kill-session -t karis_perception 2>/dev/null
    log "  stopped: $(running)"
}

log "stopping the live perception (robot camera and bridges keep running)"
bash docker/pc_perception.sh stop >/dev/null 2>&1
log "starting helper (all 3 classes) + perception on the video, ROS domain 42 (warm-up model: small)"
ROS_DOMAIN_ID=42 MODEL=rfdetr_seg_small.pth PERCEPTION_ARGS="player:=$VIDEO player_rate:=15" \
    bash docker/pc_perception.sh 2>&1 | grep -E "isaac launch|did not" | sed 's/^/    /'
log "warm-up: waiting until 3+ parts are tracked, then 2 more minutes (first registration ~50 s per class)"
if wait_for "[3-9] parts tracked" 420; then log "  3+ parts tracked: $(last)"; else log "  WARNING: not 3 parts after 7 min: $(last)"; fi
sleep 120
log "warm-up done: $(last)"
stop_perception

for m in $MODELS; do
    tag="${m%.pth}"; [ -f "$OUT/log_${tag}.txt" ] && tag="${tag}_run2"
    log "=== $m ($tag): starting the perception (helper stays warm)"
    tmux new-session -d -s karis_perception -x 220 -y 50 "$(perception_cmd "$m")"
    if wait_for "frames/s processed" 180; then log "  processing: $(running)"; else log "  ERROR: no frames processed within 3 min: $(running)"; fi
    log "  running ${RUN_S} s ..."
    for ((s = 60; s <= RUN_S; s += 60)); do
        sleep 60
        log "  ${s} s: $(last)"
    done
    log "  stopping (Ctrl+C) -> summary"
    tmux send-keys -t karis_perception C-c
    wait_for "Pose jitter per track" 60 || log "  WARNING: no summary within 60 s"
    sleep 5
    tmux capture-pane -p -t karis_perception -S -3000 > "$OUT/log_${tag}.txt"
    grep -E "Timing over|Detector per|Register per|Track per|Frame, |tracking rate|Registrations:" \
        "$OUT/log_${tag}.txt" | sed 's/^\[pose_estimator-1\] //; s/^/    /'
    stop_perception
done

log "starting the live perception again (domain 0, robot camera)"
bash docker/pc_perception.sh 2>&1 | grep -E "isaac launch" | sed 's/^/    /'
log "DONE. logs: $OUT/log_*.txt"
