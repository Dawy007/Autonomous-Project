#!/bin/bash
# Headless Task 2 run with wheel odometry + EKF, scored against Gazebo ground truth.
# Usage: bash test_localization.sh [steering_bias_deg] [duration_s]
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="${WS:-$(cd "$HERE/../../.." && pwd)}"        # the ros2_ws this script lives in (override with WS=...)
BIAS=${1:-0.0}; DUR=${2:-35.0}
source /opt/ros/jazzy/setup.bash
# one workspace (this repo) by default; TEAM_WS=<other ws> tests a different build of the team packages
if [ -n "$TEAM_WS" ]; then source "$TEAM_WS/install/setup.bash"; source "$WS/install/local_setup.bash"
else source "$WS/install/setup.bash"; fi
bash "$HERE/stop_sim.sh" >/dev/null
ros2 launch team_sim_bridge autonomy.launch.py gazebo_gui:=false localization:=false odom_source:=gazebo > /tmp/auto.log 2>&1 &
ros2 launch rc_car_localization localization.launch.py steering_bias_deg:=$BIAS > /tmp/loc.log 2>&1 &
sleep 8
ros2 run rc_car_localization compare_localization --ros-args -p use_sim_time:=true -p duration_s:=$DUR 2>&1 | tail -6
bash "$HERE/stop_sim.sh"
