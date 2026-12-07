#!/usr/bin/env bash
# G1_PRECISE_PLACE_V1: start the physical pipeline with the settings that the
# motion-error benchmark showed to be best (round r3, wrist ~6 mm -> ~1 mm):
#   - closed-loop wrist correction, 2 mm / 1 deg success band
#   - keep commanding the target after success (success_hold=target)
#   - 30 s MoveIt goal margin so correction is not cancelled (TIMED_OUT)
#   - correction speed watchdog ignores single stick-slip spikes (see
#     src/g1_xr_bridge/g1_correction_speed.py)
# plus the tested Marc network/hand settings. Every value can still be
# overridden by setting it in front of the command.
#
# Usage (inside the G1 Docker container):
#   bash /workspace/scripts/run_g1_precise.sh
# run_g1.sh still asks for G1_REGULAR_MODE_SUPERVISED; this script first asks
# for the wrist-correction acknowledgement. Neither is an emergency stop.
set -Eeuo pipefail

# The tested Marc command clears these; a stale value breaks discovery.
unset CYCLONEDDS_URI G1_ROS_EXTRA_INTERFACES

export G1_INTERFACE="${G1_INTERFACE:-enx50a03000b0dc}"
export G1_ROBOT_IP="${G1_ROBOT_IP:-192.168.123.161}"
export G1_ROS_WIFI_INTERFACE="${G1_ROS_WIFI_INTERFACE:-wlp0s20f3}"
export G1_ROS_PEERS="${G1_ROS_PEERS:-192.168.123.184}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"

export G1_GRAVITY_MODEL="${G1_GRAVITY_MODEL:-inspire_ftp}"
export G1_INSPIRE_FTP_ENABLE="${G1_INSPIRE_FTP_ENABLE:-1}"
export G1_INSPIRE_FTP_MOTION="${G1_INSPIRE_FTP_MOTION:-1}"
export G1_INSPIRE_FTP_OPERATOR_ACK="${G1_INSPIRE_FTP_OPERATOR_ACK:-G1_INSPIRE_FTP_SUPERVISED}"
export G1_INSPIRE_FTP_MOVEIT_TRAJECTORY="${G1_INSPIRE_FTP_MOVEIT_TRAJECTORY:-1}"
export G1_INSPIRE_FTP_TRAJECTORY_OPERATOR_ACK="${G1_INSPIRE_FTP_TRAJECTORY_OPERATOR_ACK:-G1_INSPIRE_FTP_TRAJECTORY_SUPERVISED}"

export G1_GOAL_CHECK_MODE="${G1_GOAL_CHECK_MODE:-wrist}"
export G1_WRIST_POS_TOL_M="${G1_WRIST_POS_TOL_M:-0.002}"
export G1_WRIST_ROT_TOL_DEG="${G1_WRIST_ROT_TOL_DEG:-1.0}"
export G1_WRIST_CORRECTION_MODE="${G1_WRIST_CORRECTION_MODE:-execute}"
export G1_SUCCESS_HOLD_MODE="${G1_SUCCESS_HOLD_MODE:-target}"
export G1_MOVEIT_GOAL_MARGIN_S="${G1_MOVEIT_GOAL_MARGIN_S:-30}"
# Tolerate short stick-slip speed spikes during correction (3 samples / 0.30 rad/s hard).
export G1_CORRECTION_SPEED_FILTER="${G1_CORRECTION_SPEED_FILTER:-1}"
# A joint closing its existing lag towards the command may move fast for <=10 samples
# (<=0.45 rad/s; otherwise 0.30 rad/s stays the hard limit).
export G1_CORRECTION_SPEED_CATCHUP="${G1_CORRECTION_SPEED_CATCHUP:-1}"
# Prefer elbow/wrist over the gravity-loaded shoulder during correction.
export G1_CORRECTION_JOINT_COST="${G1_CORRECTION_JOINT_COST:-shoulder_pitch=4,shoulder_roll=2}"
# Anti-windup: a stuck joint may lag its correction command by at most 12 mrad
# (p5 logs: stuck joints release at 4-12 mrad wrist, 8-20 mrad shoulder).
export G1_CORRECTION_LEAD_LIMIT="${G1_CORRECTION_LEAD_LIMIT:-0.012}"
# If correction runs out of passes/time without reaching 2 mm / 1 deg, accept
# the goal within the original pre-correction band (safety stops still abort).
export G1_CORRECTION_FALLBACK_POS_TOL_M="${G1_CORRECTION_FALLBACK_POS_TOL_M:-0.005}"
export G1_CORRECTION_FALLBACK_ROT_TOL_DEG="${G1_CORRECTION_FALLBACK_ROT_TOL_DEG:-2.0}"

if [[ "$G1_WRIST_CORRECTION_MODE" == execute && \
      "${G1_WRIST_CORRECTION_OPERATOR_ACK:-}" != G1_WRIST_CORRECTION_SUPERVISED ]]; then
  echo 'Wrist correction moves the arm by itself after each trajectory (max 0.035 rad, 0.04 rad/s).'
  read -r -p 'Type G1_WRIST_CORRECTION_SUPERVISED to allow it: ' CORRECTION_ACK
  [[ "$CORRECTION_ACK" == G1_WRIST_CORRECTION_SUPERVISED ]] || {
    echo 'Cancelled; nothing started.'
    exit 2
  }
  export G1_WRIST_CORRECTION_OPERATOR_ACK="$CORRECTION_ACK"
fi

echo "G1 precise profile: band=${G1_WRIST_POS_TOL_M} m / ${G1_WRIST_ROT_TOL_DEG} deg;" \
     "correction=${G1_WRIST_CORRECTION_MODE}; hold=${G1_SUCCESS_HOLD_MODE};" \
     "moveit_margin=${G1_MOVEIT_GOAL_MARGIN_S} s; speed_filter=${G1_CORRECTION_SPEED_FILTER};" \
     "catchup=${G1_CORRECTION_SPEED_CATCHUP};" \
     "joint_cost=${G1_CORRECTION_JOINT_COST}; lead_limit=${G1_CORRECTION_LEAD_LIMIT};" \
     "fallback=${G1_CORRECTION_FALLBACK_POS_TOL_M} m / ${G1_CORRECTION_FALLBACK_ROT_TOL_DEG} deg"
exec bash "$(dirname "$0")/run_g1.sh" "$@"
