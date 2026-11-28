#!/usr/bin/env bash
# Robot-side Zenoh bridge on the motion laptop: robot topics -> Eskilstuna PC, /karis poses back.
# Needs: the MITC VPN connected, the robot WiFi (wlp0s20f3, 192.168.123.181) and the
# zenoh-bridge-ros2dds v1.10.2 binary next to this script (or ZENOH_BRIDGE=<path>).
#
#     tmux new -s zenoh 'bash ~/zenoh/start_zenoh.sh'      # keeps running; detach: Ctrl+B, D
#
# Only ONE robot-side bridge at a time: not together with start_zenoh.ps1 on Gustav's laptop (.171).
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
ME="${ME:-192.168.123.181}"              # this laptop on the robot WiFi (where the robot's camera DDS is)
ROBOT="${ROBOT:-192.168.123.213}"        # the robot's WiFi address (start_cam_both.sh)
PC="172.17.10.215"
BRIDGE="${ZENOH_BRIDGE:-$HERE/zenoh-bridge-ros2dds}"

[ -x "$BRIDGE" ] || { echo "zenoh-bridge-ros2dds not found at $BRIDGE (set ZENOH_BRIDGE)" >&2; exit 1; }
ip -4 -o addr | grep -q " $ME/" || { echo "this laptop has no address $ME (robot WiFi connected?)" >&2; exit 1; }
if ! ip route get "$PC" | grep -q "src 172.16."; then
    echo "WARNING: $PC does not go through the VPN ($(ip route get "$PC" | head -1)). Connect the MITC VPN." >&2
fi

export ROS_DISTRO=humble
export ROS_DOMAIN_ID=0
# DDS on the robot WiFi only; unicast to the robot, and to this laptop itself (127.0.0.1) so the
# MoveIt containers on this laptop find the bridge. No multicast (unreliable over WiFi).
export CYCLONEDDS_URI="<CycloneDDS><Domain><General><Interfaces><NetworkInterface address=\"$ME\"/></Interfaces><AllowMulticast>false</AllowMulticast></General><Discovery><Peers><Peer address=\"$ROBOT\"/><Peer address=\"127.0.0.1\"/><Peer address=\"$ME\"/></Peers><ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>100</MaxAutoParticipantIndex></Discovery></Domain></CycloneDDS>"

echo "Zenoh bridge: robot WiFi $ME (peer $ROBOT) <-> Eskilstuna PC tcp/$PC:7447"
exec "$BRIDGE" -c "$HERE/zenoh_motion.json5"
