#!/usr/bin/env bash
# Run one ROS 2 mission on the Pi: host bridge (camera+fan, or --sim) + the six-node stack in docker.
# usage: scripts/ros_mission.sh <target_cm> <duration_s> [--sim] [extra node args, e.g. --no-q --pick 35=3]
# Hardware runs (no --sim) drive the fan: run them only with a person at the power switch (AGENTS.md section 3-1).
set -u
TARGET=${1:?target cm}; DURATION=${2:?duration s}; shift 2
SIM=""; ARGS=()
for a in "$@"; do if [ "$a" = "--sim" ]; then SIM="--sim"; else ARGS+=("$a"); fi; done
cd "$(dirname "$0")/.."
python3 -m src.ros2_ball_levitation.host_bridge $SIM --max-seconds $((DURATION + 60)) &
BRIDGE=$!
sleep 2
docker run --rm --network host -e ROS_LOCALHOST_ONLY=1 -e PYTHONDONTWRITEBYTECODE=1 -e PYTHONPATH=/ws -v "$PWD":/ws:ro -v "$PWD/logs":/ws/logs   ros:jazzy-ros-core bash -c "source /opt/ros/jazzy/setup.bash && cd /ws &&   python3 -m src.ros2_ball_levitation.nodes --target $TARGET --duration $DURATION --group control ${ARGS[*]:-} &   python3 -m src.ros2_ball_levitation.nodes --target $TARGET --duration $DURATION --group sense ${ARGS[*]:-}; wait"
RC=$?
sleep 1
kill $BRIDGE 2>/dev/null; wait $BRIDGE 2>/dev/null; sleep 0.5
exit $RC
