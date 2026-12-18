#!/bin/bash
# Stop every part of a Gazebo / RViz / team-pipeline run, including leftovers whose window closed.
# Usage:  bash stop_sim.sh
pkill -INT -f "ros2 launch" 2>/dev/null
sleep 3
for p in "gz sim" "ruby.*gz" rviz2 rqt_plot parameter_bridge robot_state_publisher \
         lane_preprocessing path_generator path_converter obstacle_detector lane_manager \
         pure_pursuit speed_control ackermann_to_twist scan_to_distance evaluate_run \
         teleop_twist_keyboard wheel_odometry ekf_node compare_localization rviz_overlay static_transform_publisher; do
  pkill -9 -f "$p" 2>/dev/null
done
sleep 1
left=$(ps -eo cmd | grep -E "gz sim|rviz2|lane_manager|parameter_bridge" | grep -vc grep)
echo "simulation processes still running: $left"
