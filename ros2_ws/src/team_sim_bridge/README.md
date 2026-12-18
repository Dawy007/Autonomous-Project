# team_sim_bridge

Runs the team's autonomous pipeline (`autonomous_perception`, `autonomous_control`) on the
`rc_car_description` Gazebo model of the real car, on the Task 1 or Task 2 track, and scores the run.

## Run

```bash
cd ros2_ws && colcon build --symlink-install && source install/setup.bash
ros2 launch team_sim_bridge autonomy.launch.py [track:=task1]   # Gazebo + RViz; the car starts after ~15 s
ros2 run team_sim_bridge evaluate_run --ros-args -p use_sim_time:=true -p track:=task2   # optional: scores the run
```

Options: `gazebo_gui:=false` (no Gazebo window, faster), `extra_params:=<file.yaml>` (settings
layered on top of the team's, for experiments; examples in `config/tuning/`).

## What is in it

| Part | Purpose |
|---|---|
| `ackermann_to_twist` | team `/ackermann_cmd` (speed, steering angle) → `/cmd_vel` for the Gazebo drive plugin: angular.z = v·tan(δ)/0.23 |
| `scan_to_distance` | simulated ultrasonic `/ultrasonic/scan` → team `/obstacle_distance` (nearest echo, +∞ if none) |
| `evaluate_run` | scores a run from `/odom` and the lane-manager state: wheel/tape contact, lane error, box clearance, finish |
| `config/gazebo_overrides.yaml` | only simulation needs: `use_sim_time`, debug windows off, camera height above the ground (0.207 m) |
| `launch/autonomy.launch.py` | car on the track with a level camera and the team's 81.2° lens, then the team's nodes with the team YAML |

## Result (2026-12-15, team settings unchanged)

Three scored runs, all **PASS**: course finished; no touch of the outer tapes; the centre tape only
crossed during the two sensor-triggered lane changes (started at 2.0 m and 6.1 m, settled 2 m
later); closest wheel to an outer tape 4.8–5.3 cm; lane-centre error once settled under 5 cm;
closest approach to the boxes 9.3 cm (box 1) and 7.6 cm (box 2).

The fix that made it pass was in the car model, not the team code: the Gazebo steering plugin's
default gain (`steer_p_gain` 1) gave about 1 s of steering lag, so the car overshot after each lane
change and touched the tape. `steer_p_gain` 10 (about 0.1 s, close to the MG996R servo) removed it.

Known limits: the team's lane manager reports a lane change complete about halfway across (it
uses the detected current lane); speed is the team's constant 0.8 m/s; on CPU rendering the
simulation runs at about 0.45× real time (all nodes use simulation time).

## RViz view and localization (added)

`autonomy.launch.py` now also starts:

- **Localization** (`rc_car_localization`): wheel odometry + MPU6050 gyro fused by an EKF →
  `/odometry/filtered`. By default the team pipeline uses it (`odom_topic`) for speed feedback and
  the adaptive look-ahead. `odom_source:=gazebo` switches back to the Gazebo plugin's `/odom`;
  `localization:=false` turns the EKF off.
- **`rviz_overlay`**: draws the track (tapes, start/finish, boxes) in RViz and a status label over
  the car: lane-manager state, speed, steering, range reading; red during an obstacle or lane change.
- **RViz layout `config/autonomy.rviz`**: car, lane-detection debug image, left/right lane paths
  (blue/green), the selected path the car follows (red), the Pure Pursuit target (yellow), the
  ultrasonic beam, the IMU, the EKF trail (red arrows) and ground truth (white arrows).

Scored run with the EKF in the loop (Task 2, team code 95c6b82): **PASS**, no outer-tape touch,
lane changes at x = 1.99 m and 6.03 m, settled within 4.9 cm of the lane centre, 11.3 / 11.5 cm
from the boxes.

```bash
bash ros2_ws/src/team_sim_bridge/scripts/test_autonomy.sh task2 ekf      # headless scored run
bash ros2_ws/src/team_sim_bridge/scripts/check_rviz_topics.sh            # checks the RViz topics
```

## Scripted, scored runs (`scripts/`)

```bash
bash ros2_ws/src/team_sim_bridge/scripts/run_team_test.sh task2            # headless run + score + log summary
EXTRA_PARAMS=$PWD/ros2_ws/src/team_sim_bridge/scripts/threshold_2m.yaml \
  bash ros2_ws/src/team_sim_bridge/scripts/run_team_test.sh task2          # with a settings file on top
```

| Script | Purpose |
|---|---|
| `run_team_test.sh <task1\|task2> [odom_source] [team_ws]` | headless scored run with a time limit and cleanup, plus a summary of the lane manager's log |
| `test_autonomy.sh` | the scored run itself (`EXTRA_PARAMS=<yaml>`, `RECORD_PATHS=1`) |
| `test_localization.sh` | EKF vs ground truth (`[steering_bias_deg] [duration_s]`) |
| `record_paths.py`, `warn_timing.py` | which lane paths were published during a run; when "path unavailable" warnings started |
| `threshold_2m.yaml`, `threshold_1p8m.yaml`, `car_cpu_settings_test.yaml` | settings used in the obstacle-threshold and CPU-option checks |

## Results with the current team code (Gazebo, 2026-12-19)

| Run | Result |
|---|---|
| Task 1, single lane | PASS: 0 tape touches, closest wheel 6.7 cm from a tape, max 1.6 cm from the lane centre |
| Task 2, obstacle threshold 1.5 m | FAIL: the lane change starts too late, the box hides the tapes, the left lane is lost |
| Task 2, obstacle threshold 1.8 m | FAIL: finishes but touches the left outer tape |
| Task 2, obstacle threshold 2.0 m | PASS: 0 touches, 13.8 / 7.5 cm from the boxes |
| Task 2, 2.0 m + the car's CPU-saving settings | PASS: 0 touches, 9.8 / 4.9 cm from the boxes |
