#!/usr/bin/env bash
# Start / check / stop the KARIS Isaac helper and perception, each in its own tmux session
# (karis_isaac, karis_perception), in freshly recreated containers. Made for the Eskilstuna PC
# (docs/instructions/Perception_on_PC_Zenoh.md, steps 6-8); works on the laptop too (WSL detected).
#
#   bash docker/pc_perception.sh            # = start: fresh containers, helper, then perception
#   bash docker/pc_perception.sh status     # sessions, containers, one helper / one perception?
#   bash docker/pc_perception.sh stop       # stop both (frees the GPU)
#
# Settings (environment variables, defaults below), e.g.:
#   CLASSES="Ratblock Chamfer" WEB_PORT=8082 bash docker/pc_perception.sh
#
# Only touches the containers karis_isaac_fp / karis_perception and the tmux sessions
# karis_isaac / karis_perception (the PC is shared).
set -euo pipefail

REPO="$(cd "$(dirname "$0")/.." && pwd)"
CLASSES="${CLASSES:-Ratblock Chamfer,Rund mutter,Ihalig bojd kvadrat}"
ISAAC_ARGS="${ISAAC_ARGS:-refine_iterations:=3 max_depth:=2}"
MODEL="${MODEL:-rfdetr_seg_small.pth}"
CONFIDENCE="${CONFIDENCE:-0.5}"
WEB_PORT="${WEB_PORT:-8081}"
PERCEPTION_ARGS="${PERCEPTION_ARGS:-}"
WAIT_S="${WAIT_S:-180}"                 # max wait for the helper before starting the perception

COMPOSE=(docker compose -f "$REPO/docker/compose.yaml")
grep -qi microsoft /proc/version 2>/dev/null && COMPOSE+=(-f "$REPO/docker/compose.wsl.yaml")
COMPOSE_STR="${COMPOSE[*]}"

stop_sessions() {
    tmux kill-session -t karis_isaac 2>/dev/null || true
    tmux kill-session -t karis_perception 2>/dev/null || true
}

# A tmux session that runs CMD inside SERVICE's container, with the KARIS environment sourced.
# `bash -i` reads the container's .bashrc, like a manual `exec ... bash`. When the launch ends
# (Ctrl+C or a crash) the session stays open in the container's shell, so its output can be read.
start_session() {
    local session="$1" service="$2" cmd="$3"
    tmux new-session -d -s "$session" -x 200 -y 50 \
        "cd '$REPO' && $COMPOSE_STR exec $service bash -ic 'source \$KARIS_WS/karis_ros_env.sh; $cmd; exec bash'"
}

status() {
    echo "== tmux sessions"
    tmux ls 2>/dev/null | grep -E '^karis_(isaac|perception):' || echo "(none)"
    echo "== containers"
    docker ps --format '{{.Names}}  {{.Status}}  {{.Image}}' | grep -E '^karis_(isaac_fp|perception) ' || echo "(none running)"
    echo "== processes (exactly 1 of each)"
    local n_launch n_bridge n_perc
    n_launch=$(docker exec karis_isaac_fp pgrep -fc 'bin/ros2 launch karis_isaac_fp' 2>/dev/null || true)
    n_bridge=$(docker exec karis_isaac_fp pgrep -fc 'karis_isaac_fp/fp_bridge' 2>/dev/null || true)
    n_perc=$(docker exec karis_perception pgrep -fc 'bin/ros2 launch karis_bringup' 2>/dev/null || true)
    echo "isaac launch: ${n_launch:-0}   fp_bridge: ${n_bridge:-0}   perception launch: ${n_perc:-0}"
    echo "== browser: http://$(hostname -I | awk '{print $1}'):$WEB_PORT/   attach: tmux attach -t karis_isaac | karis_perception"
}

case "${1:-start}" in
start)
    command -v tmux >/dev/null || { echo "tmux is not installed" >&2; exit 1; }
    echo "== fresh containers (stops anything left over in them)"
    stop_sessions
    "${COMPOSE[@]}" --profile isaac up -d --force-recreate perception isaac_fp

    echo "== Isaac helper (tmux karis_isaac): $CLASSES"
    start_session karis_isaac isaac_fp \
        "ros2 launch karis_isaac_fp isaac_fp.launch.py classes:=\"$CLASSES\" $ISAAC_ARGS"

    echo -n "== waiting for the helper (max ${WAIT_S} s) "
    ok=0
    for _ in $(seq 1 "$WAIT_S"); do
        sleep 1; echo -n "."
        tmux has-session -t karis_isaac 2>/dev/null || break
        if tmux capture-pane -p -t karis_isaac -S -500 | grep -q "FoundationPose bridge for"; then ok=1; break; fi
    done
    echo
    if [ "$ok" != 1 ]; then
        echo "The helper did not report ready. Its output: tmux attach -t karis_isaac" >&2
        echo "Last lines:" >&2
        tmux capture-pane -p -t karis_isaac -S -30 2>/dev/null | grep -v '^$' | tail -15 >&2 || true
        exit 1
    fi

    echo "== perception (tmux karis_perception): $MODEL, browser port $WEB_PORT"
    start_session karis_perception perception \
        "ros2 launch karis_bringup perception.launch.py model:=$MODEL confidence:=$CONFIDENCE web_port:=$WEB_PORT $PERCEPTION_ARGS"
    sleep 15
    tmux capture-pane -p -t karis_perception -S -200 | grep -E "tray '|ERROR" | tail -5 || true
    echo
    echo "Started. The first registration of each class takes ~50 s (timeouts until then are normal)."
    status
    ;;
status)
    status
    ;;
stop)
    stop_sessions
    "${COMPOSE[@]}" --profile isaac stop perception isaac_fp
    echo "Stopped the containers."
    ;;
*)
    echo "usage: bash $0 [start|status|stop]" >&2; exit 2
    ;;
esac
