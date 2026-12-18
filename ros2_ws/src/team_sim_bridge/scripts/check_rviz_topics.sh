#!/bin/bash
# Starts the autonomy demo headless and checks the topics the RViz view needs.
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="${WS:-$(cd "$HERE/../../.." && pwd)}"        # the ros2_ws this script lives in (override with WS=...)
export PYTHONUNBUFFERED=1
source /opt/ros/jazzy/setup.bash
# one workspace (this repo) by default; TEAM_WS=<other ws> tests a different build of the team packages
if [ -n "$TEAM_WS" ]; then source "$TEAM_WS/install/setup.bash"; source "$WS/install/local_setup.bash"
else source "$WS/install/setup.bash"; fi
bash "$HERE/stop_sim.sh" >/dev/null
ros2 daemon stop >/dev/null 2>&1
ros2 launch team_sim_bridge autonomy.launch.py gazebo_gui:=false > /tmp/auto.log 2>&1 &
sleep 40
python3 "$HERE/count_topics.py"
bash "$HERE/stop_sim.sh"
