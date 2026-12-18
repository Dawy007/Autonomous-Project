#!/bin/bash
# Stop everything the car runs (drivers, robot model, localization, their launch files), cleanly:
# SIGINT first (nodes stop the motors and centre the servo), SIGTERM for anything left.
# Patterns are matched against full command lines, but this script's own PID is excluded.
#   ~/hw_tests/stop_drivers.sh
PATTERNS='ros2 launch rc_car_|lib/rc_car_hardware/|lib/rc_car_localization/|robot_localization/ekf_node|robot_state_publisher/robot_state_publisher|lib/autonomous_control/|lib/autonomous_perception/'

pids() { pgrep -f -- "$PATTERNS" | grep -vx "$$" ; }

p=$(pids); [ -n "$p" ] && kill -INT $p 2>/dev/null
for i in $(seq 1 12); do [ -z "$(pids)" ] && break; sleep 0.5; done
p=$(pids); [ -n "$p" ] && { kill -TERM $p 2>/dev/null; sleep 1; }
p=$(pids); [ -n "$p" ] && { kill -KILL $p 2>/dev/null; sleep 0.5; }

# make sure the motors are stopped even if a driver died without cleaning up
timeout 3 python3 -c "
from smbus2 import SMBus
with SMBus(1) as b: b.write_i2c_block_data(0x34, 51, [0, 0, 0, 0])
print('motors set to 0')" 2>/dev/null || echo "WARNING: could not reach the motor driver on I2C (bus stuck or car power off)"

[ -z "$(pids)" ] && echo "all car processes stopped" || { echo "WARNING: still running:"; ps -o pid,args -p $(pids); }
