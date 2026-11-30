#!/usr/bin/env bash
# Launch karis_motion_benchmark.py with the SAME ROS/DDS settings as the
# running MoveIt move_group (same approach as karis_object_planner_launch.sh).
# A plain terminal gets a different CYCLONEDDS_URI and cannot see the G1
# /joint_states or MoveIt services. This launcher starts no G1 controller and
# requests no motion; every motion still needs a typed execute.
# Usage (Docker terminal):
#   bash /workspace/scripts/karis_benchmark_launch.sh --arm right --run-label r0_baseline --repeats 2
set -eo pipefail

cd /workspace
if [[ -r /workspace/karis_ros_env.sh ]]; then
  source /workspace/karis_ros_env.sh
else
  echo 'ERROR: /workspace/karis_ros_env.sh missing; source the correct ROS overlay.' >&2
  exit 1
fi

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BENCHMARK="$HERE/karis_motion_benchmark.py"
for needed in "$BENCHMARK" "$HERE/karis_motion_stages.py" "$HERE/karis_object_review_execute.py"; do
  [[ -f "$needed" ]] || { echo "ERROR: missing $needed" >&2; exit 1; }
done

python3 - "$BENCHMARK" "$@" <<'PY'
import os
import pathlib
import sys

benchmark = sys.argv[1]
running = []
for proc in pathlib.Path('/proc').iterdir():
    if not proc.name.isdigit():
        continue
    try:
        cmd = (proc / 'cmdline').read_bytes().split(b'\0')
        if not cmd or not cmd[0] or os.path.basename(os.fsdecode(cmd[0])) != 'move_group':
            continue
        if (proc / 'stat').read_text().split(') ', 1)[1].split()[0] == 'Z':
            continue
        env = {}
        for entry in (proc / 'environ').read_bytes().split(b'\0'):
            if b'=' in entry:
                key, value = entry.split(b'=', 1)
                env[os.fsdecode(key)] = os.fsdecode(value)
        if 'CYCLONEDDS_URI' in env:
            running.append((int(proc.name), env))
    except OSError:
        continue

if len(running) != 1:
    raise SystemExit(f'ERROR: Expected exactly one live MoveIt move_group with accessible DDS '
                     f'environment; found {len(running)}. Start run_g1.sh first.')

pid, moveit_env = running[0]
env = os.environ.copy()
for key in ('CYCLONEDDS_URI', 'RMW_IMPLEMENTATION', 'ROS_DOMAIN_ID', 'ROS_LOCALHOST_ONLY',
            'G1_INTERFACE', 'G1_ROBOT_IP', 'G1_ROS_WIFI_INTERFACE', 'G1_ROS_PEERS',
            'G1_STAGE_LOG'):
    if key in moveit_env:
        env[key] = moveit_env[key]
    else:
        env.pop(key, None)
print(f'Using active MoveIt PID {pid} ROS/DDS settings.', flush=True)
print(f'Running {benchmark}. Every motion still needs a typed execute.', flush=True)

# The wrapper runs from a heredoc: restore stdin to the interactive terminal.
try:
    tty_fd = os.open('/dev/tty', os.O_RDONLY)
except OSError as exc:
    raise SystemExit(f'ERROR: Interactive terminal stdin unavailable: {exc}')
try:
    os.dup2(tty_fd, 0)
finally:
    os.close(tty_fd)
os.execvpe(sys.executable, [sys.executable, benchmark, *sys.argv[2:]], env)
PY
