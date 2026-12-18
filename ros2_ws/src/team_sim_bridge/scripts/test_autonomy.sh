#!/bin/bash
# Scored autonomous run. Usage: bash test_autonomy.sh [track] [odom_source]
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="${WS:-$(cd "$HERE/../../.." && pwd)}"        # the ros2_ws this script lives in (override with WS=...)
TRACK=${1:-task2}; ODOM=${2:-ekf}
export PYTHONUNBUFFERED=1
source /opt/ros/jazzy/setup.bash
# one workspace (this repo) by default; TEAM_WS=<other ws> tests a different build of the team packages
if [ -n "$TEAM_WS" ]; then source "$TEAM_WS/install/setup.bash"; source "$WS/install/local_setup.bash"
else source "$WS/install/setup.bash"; fi
bash "$HERE/stop_sim.sh" >/dev/null
ros2 launch team_sim_bridge autonomy.launch.py gazebo_gui:=false track:=$TRACK odom_source:=$ODOM ${EXTRA_PARAMS:+extra_params:=$EXTRA_PARAMS} > /tmp/auto.log 2>&1 &
sleep 4
timeout -k 5 500 ros2 run team_sim_bridge evaluate_run --ros-args -p use_sim_time:=true -p track:=$TRACK > /tmp/eval.log 2>&1 &
EVAL=$!
[ -n "$RECORD_PATHS" ] && (python3 "$HERE/record_paths.py" 70 > /tmp/paths.log 2>&1 &)
sleep 22
echo "--- topic rates (wall clock)"
for t in /odometry/filtered /visualization/overlay /lane_perception/debug_image /lane_planning/selected_path /control/pure_pursuit_target; do
  printf "%s: " $t; timeout -k 2 7 ros2 topic hz $t 2>/dev/null | grep -m1 average || echo none; done
echo "pure_pursuit odom_topic: $(ros2 param get /pure_pursuit odom_topic)"
wait $EVAL
tail -14 /tmp/eval.log
bash "$HERE/stop_sim.sh"
