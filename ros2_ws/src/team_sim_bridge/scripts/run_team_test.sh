#!/bin/bash
# Scored Gazebo run with a chosen team workspace, plus a summary of the pipeline's log.
# Usage: bash run_team_test.sh <task1|task2> [odom_source] [team_ws]
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="${WS:-$(cd "$HERE/../../.." && pwd)}"        # the ros2_ws this script lives in (override with WS=...)
TEAM_WS=$3 timeout 720 bash "$HERE/test_autonomy.sh" "$1" "${2:-ekf}" > /tmp/run_raw.log 2>&1
bash "$HERE/stop_sim.sh" >/dev/null 2>&1; pkill -f record_path[s].py
sed -n '/=====/,$p' /tmp/eval.log
echo "--- code used:"; grep -m1 -oE "cmd .[^ ]*lane_manager" /tmp/auto.log
echo "--- lane_manager / lane_preprocessing messages (count):"
grep -E "\[(lane_manager|lane_preprocessing)" /tmp/auto.log | grep -vE "process (started|has died)|sending signal" \
  | sed -E 's/\[[0-9.]+\] //' | cut -c1-190 | sort | uniq -c | sort -rn | head -12
echo "--- 'lane path temporarily unavailable' episodes (sim-time stamps of the warnings):"
python3 "$HERE/warn_timing.py;" grep -E "temporarily unavailable" /tmp/auto.log | grep -oE "\[[0-9]+\.[0-9]+\]" | tr -d '[]' | python3 -c "
import sys
t = [float(x) for x in sys.stdin.read().split()]
if not t: print('  none'); sys.exit()
ep = [[t[0], t[0], 1]]
for x in t[1:]:
    if x - ep[-1][1] < 0.5: ep[-1][1] = x; ep[-1][2] += 1
    else: ep.append([x, x, 1])
print('  %d warnings in %d episodes, run from %.1f to %.1f s' % (len(t), len(ep), t[0], t[-1]))
for a, b, n in ep[:12]: print('  %8.1f s  lasts %.1f s  (%d warnings)' % (a - t[0], b - a, n))
"
