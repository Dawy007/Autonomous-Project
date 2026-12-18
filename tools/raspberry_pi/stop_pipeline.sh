#!/bin/bash
# Stop only the team pipeline (autonomy.launch.py and its nodes); drivers and localization keep running.
PATTERNS='launch rc_car_hardware autonomy|lib/autonomous_control/|lib/autonomous_perception/'
pids() { pgrep -f -- "$PATTERNS" | grep -vx "$$" ; }
p=$(pids); [ -n "$p" ] && kill -INT $p 2>/dev/null
for i in $(seq 1 10); do [ -z "$(pids)" ] && break; sleep 0.5; done
p=$(pids); [ -n "$p" ] && kill -TERM $p 2>/dev/null
[ -z "$(pids)" ] && echo "pipeline stopped" || echo "WARNING: pipeline still running"
