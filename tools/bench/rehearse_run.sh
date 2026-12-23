#!/usr/bin/env bash
# rehearse_run.sh -- fly a mission over a drawn floor, record it and score it: no board, no water.
#
#   tools/bench/rehearse_run.sh                                    # bottom_track, still water
#   tools/bench/rehearse_run.sh bottom_track --drift 0.05 0.0      # a current to starboard, m/s
#   tools/bench/rehearse_run.sh bottom_track --lens 0.08 -0.04     # a lens not where frames.yaml says
#   tools/bench/rehearse_run.sh my_route --floor-kind grain        # your own mission
#   tools/bench/rehearse_run.sh bottom_track --sun 0.05            # sunlight moving on the floor
#   tools/bench/rehearse_run.sh sauvc_qualification --gate qual_gate 5 0.5 1.5 1.0 0.6
#                                  # class, m ahead, m right, width, height, depth of its middle
#   tools/bench/rehearse_run.sh my_bin --prop bin 1.5 0.3 0.4      # class, m ahead, m right, size
#
#   REHEARSE_SHIELD=1.35 tools/bench/rehearse_run.sh ...           # a mission deeper than 0.88 m
#
# Everything after the mission's name goes to rehearse_board.py. The real manager,
# flow node, mission runner and recorder run against that stand-in board on a ROS
# domain of their own, so a stack already up on this machine is not touched. The
# folder it prints holds the logs, the bag, and truth.json: where the hull truly
# went, in the form a tape is written down. A run with measured legs is graded by
# bottom_track_score.py, the pool day's own scorer.
#
# It proves the wiring, the units and the signs, never the tuning: the hull is a
# first-order lag. Samples that come late end a leg LOST_VELOCITY, so it runs ahead of the
# machine's other work where that is allowed (`ulimit -r`); REHEARSE_PLAIN=1 stops that.
# If legs are still lost, look at the memory first (/proc/pressure/memory).
set -euo pipefail

if [ -z "${REHEARSE_PLAIN:-}" ] && chrt -r 1 true 2>/dev/null; then
  export REHEARSE_PLAIN=1
  exec chrt -r 1 bash "$0" "$@"
fi

MISSION="${1:-bottom_track}"
[ $# -gt 0 ] && shift
case "$MISSION" in -*) sed -n '2,25p' "$0"; exit 1 ;; esac
WS="$(cd "$(dirname "$0")/../.." && pwd)"
OUT="${ARATI_RUN_DIR:-$HOME/arati_runs}/rehearsal_${MISSION}_$(date +%Y%m%d_%H%M%S)"
PORT="${REHEARSE_PORT:-14655}"
mkdir -p "$OUT"

set +u        # ROS's setup.bash reads variables it never sets
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash 2>/dev/null || source /opt/ros/humble/setup.bash
# shellcheck disable=SC1091
source "${ARATI_INSTALL:-$WS/install}/setup.bash"
set -u
export ARATI_RUN_DIR="$OUT" ROS_DOMAIN_ID="${REHEARSE_DOMAIN:-87}" ROS_LOCALHOST_ONLY=1
export ARATI_BRINGUP=/dev/null      # the shipped defaults, not this machine's deck file

# shellcheck source=tools/_record_lib.sh
source "$WS/tools/_record_lib.sh"
declare -A PIDS=()
cleanup() {
  set +e
  local name
  for name in bag localization flow manager board; do
    [ -n "${PIDS[$name]:-}" ] && stop_tree "${PIDS[$name]}" "$name"
  done
}
trap cleanup EXIT

run_resettable python3 "$WS/tools/bench/rehearse_board.py" --port "$PORT" --floor 1.5 \
  --truth "$OUT/truth.json" "$@" >"$OUT/board.log" 2>&1 &
PIDS[board]=$!
run_resettable ros2 run arati_manager auv_manager_node --ros-args \
  -p mav_device:="udpin:127.0.0.1:$PORT" -p allow_unknown_kill_switch:=true -p shield_max_depth_m:="${REHEARSE_SHIELD:-1.0}" \
  >"$OUT/manager.log" 2>&1 &
PIDS[manager]=$!
FLOW=''
for _ in $(seq 120); do        # --sun films its light first
  FLOW="$(sed -n 's/^flow_node: //p' "$OUT/board.log")"
  [ -n "$FLOW" ] && break
  sleep 0.5
done
[ -n "$FLOW" ] || { echo "ERROR: the board did not start:"; tail -5 "$OUT/board.log"; exit 1; }
# shellcheck disable=SC2086  # one word per parameter
run_resettable ros2 run arati_vision flow_node --ros-args $FLOW >"$OUT/flow.log" 2>&1 &
PIDS[flow]=$!
# As bringup.launch.py runs it.
run_resettable ros2 run arati_localization localization_node --ros-args -r __node:=arati_localization \
  -p flow_camera:=downward >"$OUT/localization.log" 2>&1 &
PIDS[localization]=$!
NO_RAW=(--exclude '/arati/vision/downward/image_raw')       # Humble
[ "$ROS_DISTRO" = humble ] || NO_RAW=(--exclude-topic-types sensor_msgs/msg/Image)
run_resettable ros2 bag record -s mcap -a --include-hidden-topics "${NO_RAW[@]}" -o "$OUT/bag" >"$OUT/bag.log" 2>&1 &
PIDS[bag]=$!
sleep 9        # the flow node loads its calibration, the manager warms up

# A leg is lost when the pictures stop for 0.3 s, which other work on this computer does.
for _ in $(seq 30); do
  BUSY="$(sed -n 's/^some avg10=\([0-9]*\).*/\1/p' /proc/pressure/cpu 2>/dev/null || true)"
  [ "${BUSY:-0}" -ge 25 ] || break
  sleep 2
done
[ "${BUSY:-0}" -lt 25 ] || echo "WARNING: this computer is busy (tasks waited ${BUSY} % of the last 10 s): a lost leg may be its fault"
echo "rehearsing $MISSION in $OUT"
RESULT=0
ros2 run arati_planner mission "$MISSION" --countdown 0 2>&1 | tee "$OUT/mission.log" || RESULT=$?
cleanup
trap - EXIT
if [ -s "$OUT/truth.json" ]; then
  python3 "$WS/tools/pool/bottom_track_score.py" "$OUT/bag" "$OUT/truth.json" | tee "$OUT/score.log" || RESULT=$?
else
  echo "no measured leg was flown, so there is nothing to score"
fi
exit "$RESULT"
