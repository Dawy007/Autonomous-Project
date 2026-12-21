# Autonomous RC Car

A small ROS 2 car that follows a lane of black tape and avoids boxes by changing lanes. It uses one camera, an
ultrasonic sensor, wheel encoders and an IMU, and all computing runs on the car's Raspberry Pi 4. The same code
drives the real car and its Gazebo model. Course project for MCT443 Design of Autonomous Systems.

| Task | What the car does |
|---|---|
| 1 | follows the centre of a 40 cm lane for 10 m |
| 2 | starts in the right lane, changes to the left lane before a box at 4 m, and back before a box at 8 m |

**Run it:** [in simulation](#run-the-simulation) · [on the real car](#run-the-real-car)

## Results

| Real car | Speed setting | Distance | Time | Result |
|---|---|---|---|---|
| Task 1 | 0.8 m/s | 9.69 m | 13.3 s | stayed inside the tapes |
| Task 2 | 0.3 m/s | 10.01 m | about 35 s | both lane changes, no touches |
| Task 2 | 0.8 m/s | 10.75 m | 14.3 s | both lane changes |

## Install

You need Ubuntu 24.04 (WSL works), [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation.html) and `rosdep`
(run `sudo rosdep init` once if you never used it).

```bash
git clone https://github.com/Dawy007/Autonomous-Project.git
cd Autonomous-Project/ros2_ws
source /opt/ros/jazzy/setup.bash
rosdep update
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

In every new terminal, run `source /opt/ros/jazzy/setup.bash` and `source install/setup.bash` again.

## Run the simulation

```bash
ros2 launch team_sim_bridge autonomy.launch.py                  # Task 2
ros2 launch team_sim_bridge autonomy.launch.py track:=task1     # Task 1
```

Gazebo and RViz open, and the car starts after about 15 seconds. On a slow computer, add `gazebo_gui:=false`.

To get a score (tape touches, lane error, distance to the boxes, PASS or FAIL) without the Gazebo window, run this from
`ros2_ws`:

```bash
bash src/team_sim_bridge/scripts/test_autonomy.sh task2         # or task1; takes a few minutes
```

If the computer is overloaded, the simulated camera falls behind and Task 2 can touch a tape. Close other programs
and try again.

## Run the real car

Set up the Raspberry Pi once with the [Raspberry Pi guide](docs/hardware/raspberry-pi-guide.md), and connect the parts as in
the [wiring diagram](docs/wiring/wiring-diagram.png). Run each command in its own terminal on the Pi:

```bash
ros2 launch rc_car_hardware hardware.launch.py                  # 1. drivers; keep the car still for 15 s
ros2 launch rc_car_localization localization.launch.py use_sim_time:=false publish_tf:=true     # 2. position
ros2 launch rc_car_hardware autonomy.launch.py                  # 3. dry run: the car does not move
```

If the dry run finds the lane, stop command 3 and start it with `dry_run:=false`. **The car then drives**, at 0.3 m/s by
default. Clear the track, and be ready to pick the car up or press the emergency stop. For timed and logged runs, use
`task_run.sh` from [tools/](tools/README.md).

The car stops by itself when it loses the lane for 1 s, when sensor data gets too old, or when an obstacle appears after
the second lane change.

## How it works

```text
camera ──► lane_preprocessing ──► path_generator ──► path_converter
           find the tapes         lane centres       pixels to metres
                                                          │
ultrasonic ──► obstacle_detector ───────────────────► lane_manager      choose the lane, plan the change
                                                          │
wheel encoders ──► wheel_odometry ──┐                     ▼
                                    ├──► EKF ────────► pure_pursuit     steering
IMU (turn rate) ────────────────────┘                     │
                                                          ▼
                                                   speed_controller ──► /ackermann_cmd ──► motors, servo
```

- **Lane detection** uses only the camera. If one tape is hidden, it is rebuilt from the other one and the lane width.
- **Lane changes** are triggered only by the ultrasonic sensor: on the real car, when a box is closer than 2.2 m.
- **Position** comes from an extended Kalman filter that combines the wheel speed with the gyroscope's turn rate.

More detail: [perception and lane processing](docs/perception_and_lane_processing.md).

## Settings

| File | Used for |
|---|---|
| `autonomous_control/config/autonomous_params.yaml` | all pipeline settings (defaults) |
| `team_sim_bridge/config/gazebo_overrides.yaml` | changes for Gazebo |
| `rc_car_hardware/config/car_team_overrides.yaml` | changes for the real car: camera, thresholds, speed |
| `rc_car_hardware/config/csi_camera.yaml` | camera calibration; repeat it if the camera mount moves ([how](tools/README.md)) |

The paths start at `ros2_ws/src/`. After changing a file on the car, build again.

## Repository layout

| Folder | Contents |
|---|---|
| `ros2_ws/src/autonomous_perception` | lane detection |
| `ros2_ws/src/autonomous_control` | paths, obstacle detection, lane manager, steering and speed control |
| [`ros2_ws/src/rc_car_hardware`](ros2_ws/src/rc_car_hardware/README.md) | drivers for the motors, servo, camera, ultrasonic sensor and IMU |
| [`ros2_ws/src/rc_car_localization`](ros2_ws/src/rc_car_localization/README.md) | wheel odometry and Kalman filter |
| [`ros2_ws/src/rc_car_description`](ros2_ws/src/rc_car_description/README.md) | robot model from the CAD, Gazebo worlds for both tasks |
| [`ros2_ws/src/team_sim_bridge`](ros2_ws/src/team_sim_bridge/README.md) | runs the pipeline in Gazebo and scores it |
| [`tools`](tools/README.md) | camera calibration, bench tests, run scripts, small tests |
| `docs` | wiring, Raspberry Pi guide, perception details |
| `matlab_bonus` | MATLAB simulation: `run_autonomous(1)` or `run_autonomous(2)` |
| `RC_Car_Assembly_ultrasonic_camera_URDF` | robot model exports |
| `Issac_Sim_Env`, `Assets` | first simulation, in Isaac Sim ([notes](docs/isaac_sim.md)); no longer used |

## ROS bags and large files

ROS bags and other large files that cannot be uploaded to GitHub are available in the [Google Drive folder](https://drive.google.com/drive/folders/1EmJf8H8wta75omdWdYyUTumoh3N_2NfD?usp=drive_link).
