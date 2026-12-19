#!/bin/bash
# Timed autonomous run on the real car.
#   bash task_run.sh <seconds> [speed_mps] [obstacle_threshold_m] [label]
# Needs hardware.launch.py and localization.launch.py running. Starts the team pipeline with
# dry_run:=false, logs odometry, commands and the detected lane to ~/hw_tests/runs/<label>.csv,
# and stops the pipeline after <seconds> (the motor driver's watchdog then stops the wheels).
DUR=${1:?seconds}; SPEED=${2:-0.2}; OBST=${3:-0.3}; LABEL=${4:-run_$(date +%H%M%S)}
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
mkdir -p ~/hw_tests/runs
cat > /tmp/run_params.yaml <<EOF
speed_controller:
  ros__parameters:
    max_speed_mps: $SPEED
    min_turn_speed_mps: $SPEED
    lane_change_speed_mps: $SPEED
obstacle_detector:
  ros__parameters:
    obstacle_threshold: $OBST
EOF
echo "temp before: $(vcgencmd measure_temp)"
ros2 launch rc_car_hardware autonomy.launch.py dry_run:=false extra_params:=/tmp/run_params.yaml \
    > ~/hw_tests/runs/$LABEL.log 2>&1 &
CSV=~/hw_tests/runs/$LABEL.csv
rm -f "$CSV.moving" "$CSV.stop"
timeout $((DUR + 50)) python3 ~/hw_tests/run_logger.py "$CSV" $((DUR + 45)) &
LOGGER=$!
# The drive timer starts when the first non-zero speed command appears (pipeline start-up ~15 s).
for i in $(seq 1 400); do [ -f "$CSV.moving" ] && break; sleep 0.1; done
if [ -f "$CSV.moving" ]; then echo "car moving: driving for $DUR s"; sleep "$DUR"
else echo "car did not start within 40 s: stopping"; fi
bash ~/hw_tests/stop_pipeline.sh
sleep 2; touch "$CSV.stop"           # log the stop, then end the logger
wait $LOGGER
echo "temp after: $(vcgencmd measure_temp) $(vcgencmd get_throttled)"
python3 ~/hw_tests/run_logger.py --summary ~/hw_tests/runs/$LABEL.csv
