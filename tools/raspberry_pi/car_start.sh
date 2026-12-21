#!/bin/bash
# Clean start of the car: stop everything, remove leftover ROS shared-memory files, start the drivers and
# localization, and wait until every sensor AND the localization really arrive at a new program.
#   bash ~/hw_tests/car_start.sh          (keep the car still: the IMU calibrates)
bash ~/hw_tests/stop_pipeline.sh > /dev/null; bash ~/hw_tests/stop_drivers.sh | tail -1
source /opt/ros/jazzy/setup.bash; source ~/ros2_ws/install/setup.bash; export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 daemon stop > /dev/null 2>&1; sleep 1
# Killed programs leave these behind. Broken ones made /odometry/filtered silently disappear (2026-12-21).
if ! pgrep -f "[r]os-args" > /dev/null; then echo "leftover shared-memory files removed: $(ls /dev/shm | grep -c fastrtps)"; rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_*
else echo "other ROS programs still running: shared memory not cleaned"; fi
setsid nohup ros2 launch rc_car_hardware hardware.launch.py > ~/hw_tests/drivers.log 2>&1 < /dev/null &
setsid nohup ros2 launch rc_car_localization localization.launch.py use_sim_time:=false publish_tf:=true > ~/hw_tests/loc.log 2>&1 < /dev/null &
for i in $(seq 1 60); do grep -q "IMU calibrat.*:" ~/hw_tests/drivers.log && grep -q "CSI camera:" ~/hw_tests/drivers.log && break; sleep 0.5; done
sleep 2; python3 ~/hw_tests/data_check.py
