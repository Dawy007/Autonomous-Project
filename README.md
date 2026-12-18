# Autonomous-Project

ROS 2 software and simulation assets for an autonomous Leatherback vehicle. The driving pipeline uses camera images to detect lane boundaries, builds candidate lane paths, reacts to obstacle-distance readings, and publishes steering and speed commands. The repository also contains an Isaac Sim environment and the visual assets used by the project.

## How the pipeline works

```text
Isaac Sim camera
      │ /camera/image_raw
      ▼
lane_preprocessing ──► path_generator ──► path_converter
                                              │ left/right paths
Obstacle sensor ──► obstacle_detector ──► lane_manager
                                              │ selected path
                                              ▼
Isaac Sim /odom ──► odom_pose_estimator ──► /estimated_odom ──► pure_pursuit
                                  │
                                  ▼
                              speed_controller
                                                               │
                                                               ▼
                                                        /ackermann_cmd
```

- `lane_preprocessing` segments dark lane markings, tracks and labels boundaries, and publishes lane-boundary data and debug images.
- `path_generator` creates left- and right-lane center paths from the detected boundaries.
- `path_converter` projects those image-space paths onto the ground plane and publishes them in the vehicle's `base_link` frame.
- `obstacle_detector` turns distance readings into an obstacle state. `lane_manager` uses that state and the candidate paths to select a lane, manage lane changes, or request an emergency stop.
- `odom_pose_estimator` seeds from Isaac Sim's raw `/odom`, integrates its body-frame velocity and yaw rate into `/estimated_odom`, and re-anchors from Isaac's pose if source timestamps jump. Pure Pursuit and speed control use the estimated topic.
- `pure_pursuit` follows the selected path and calculates steering. `speed_controller` combines steering, estimated odometry, and behavior state to publish Ackermann drive commands.
- `topic_csv_logger` records discovered ROS 2 topics for later analysis.

For a detailed explanation of camera segmentation, boundary tracking, lane-center construction, ground projection, lane selection, and troubleshooting, see [Perception and Lane Processing](docs/perception_and_lane_processing.md).

## Planar Odometry Pose Estimator

`odom_pose_estimator` replaces raw Isaac Sim odometry as the odometry source used by the controllers and visualizer. It subscribes to Isaac's `/odom` and publishes `/estimated_odom`. The shared `odom_topic` parameter is set to `/estimated_odom`; only the estimator's `input_odom_topic` remains `/odom`.

This is planar dead reckoning from odometry twist, not IMU fusion. It assumes `linear.x` and `linear.y` are expressed in the vehicle child frame and `angular.z` is yaw rate. There is no IMU in the current setup, so integration error can accumulate.

### Initialization

The first valid Isaac message seeds the estimate:

$$
x_0 = x_{Isaac},\qquad y_0 = y_{Isaac},\qquad z_0 = z_{Isaac}
$$

Yaw is extracted from the source quaternion $(q_x,q_y,q_z,q_w)$:

$$
\psi_0 = \operatorname{atan2}\left(2(q_wq_z + q_xq_y),\; 1 - 2(q_y^2 + q_z^2)\right)
$$

### Integration

For each later message, elapsed time is calculated from the source header timestamps, not the computer wall clock:

$$
t_k = \text{stamp.sec}_k + 10^{-9}\,\text{stamp.nanosec}_k,\qquad
\Delta t = t_k - t_{k-1}
$$

For a valid interval $0 < \Delta t \leq 0.25\,\text{s}$, yaw change and midpoint heading are:

$$
\Delta\psi = \omega_z\Delta t,\qquad
\psi_{mid} = \psi_{k-1} + \frac{\Delta\psi}{2}
$$

The body-frame velocities are rotated into the world/odometry frame at the midpoint heading:

$$
\begin{aligned}
\Delta x &= (v_x\cos\psi_{mid} - v_y\sin\psi_{mid})\Delta t\\
\Delta y &= (v_x\sin\psi_{mid} + v_y\cos\psi_{mid})\Delta t\\
x_k &= x_{k-1} + \Delta x\\
y_k &= y_{k-1} + \Delta y\\
\psi_k &= \operatorname{atan2}(\sin(\psi_{k-1}+\Delta\psi),\;\cos(\psi_{k-1}+\Delta\psi))
\end{aligned}
$$

The vertical position $z_k$ is copied from Isaac Sim because this estimator only integrates planar motion. The output orientation is a yaw-only quaternion:

$$
q_x = q_y = 0,\qquad q_z = \sin(\psi_k/2),\qquad q_w = \cos(\psi_k/2)
$$

The output preserves Isaac's timestamp, frame IDs, twist, and covariance fields, but replaces its pose with the integrated estimate.

### Timestamp Discontinuities

If timestamps repeat, move backward, or have a gap greater than `maximum_integration_dt_s` (`0.25 s`), the estimator does not integrate across that interval. It re-seeds X, Y, Z, and yaw from the current Isaac pose, updates its timestamp, and continues. This prevents a large one-step jump but does not remove ordinary integration drift between re-anchors.

To launch, build and source `ros2_ws`, then run `ros2 launch autonomous_control autonomous_lane_pipeline.launch.py`. The estimator starts with the pipeline; `/odom` must be published by Isaac Sim before `/estimated_odom` can be produced.

The launch file expects the simulator or another ROS 2 source to provide camera images on `/camera/image_raw`, raw Isaac odometry on `/odom`, and obstacle distance readings on `/obstacle_distance`. Controllers consume the pose estimate on `/estimated_odom`.

## Repository layout

```text
Autonomous-Project/
├── README.md
├── Assets/
│   ├── Floor/
│   │   ├── beige-limestone-tiles-4k.jpg
│   │   └── brown_floor_tiles_4k.blend/
│   │       ├── brown_floor_tiles_4k.blend
│   │       └── textures/
│   └── Lighting /
│       └── wide_street_02_4k.hdr
├── Issac_Sim_Env/
│   └── Isaac_Sim_Env.usd
└── ros2_ws/
    ├── src/
    │   ├── autonomous_control/
    │   │   ├── autonomous_control/   # ROS 2 control and planning nodes
    │   │   ├── config/               # Shared node parameters
    │   │   ├── launch/               # Pipeline launch description
    │   │   ├── resource/             # ROS 2 package marker
    │   │   ├── test/                 # Package lint tests
    │   │   ├── package.xml
    │   │   ├── setup.cfg
    │   │   └── setup.py
    │   └── autonomous_perception/
    │       ├── autonomous_perception/ # Camera and lane perception nodes
    │       ├── resource/
    │       ├── test/
    │       ├── package.xml
    │       ├── setup.cfg
    │       └── setup.py
    ├── build/                        # Generated by colcon
    ├── install/                      # Generated by colcon
    ├── log/                          # Generated by colcon
    └── data/                          # Runtime data, such as topic logs
```

### Main ROS 2 files

**`autonomous_perception`**

- `lane_preprocessing.py` detects and tracks lane boundaries in camera frames.
- `camera_viewer.py` displays a camera topic in an OpenCV window for inspection.
- `backup.py` contains a backup lane-preprocessing implementation.

**`autonomous_control`**

- `path_generator.py` builds image-space paths for the left and right lanes.
- `path_converter.py` converts image-space paths into ground-plane `nav_msgs/Path` messages.
- `obstacle_detector.py` detects obstacles from a distance sensor topic.
- `lane_manager.py` selects lanes and handles lane-change behavior.
- `pure_Pursuit.py` calculates steering to follow the selected path.
- `speed_control.py` calculates speed and publishes `/ackermann_cmd`.
- `leatherback_teleop_pygame.py` provides keyboard teleoperation through Pygame.
- `topic_csv_logger.py` records discovered ROS 2 topics to a CSV file.
- `config/autonomous_params.yaml` contains the shared topics and tuning parameters.
- `launch/autonomous_lane_pipeline.launch.py` starts the autonomous pipeline.

## Build and launch

From a shell with ROS 2 and `colcon` installed, replace `<ros_distro>` with the installed ROS 2 distribution:

```bash
source /opt/ros/<ros_distro>/setup.bash
cd ros2_ws
colcon build --symlink-install
source install/setup.bash
ros2 launch autonomous_control autonomous_lane_pipeline.launch.py
```

Start Isaac Sim and publish the required camera, odometry, and obstacle-distance topics before expecting the vehicle pipeline to operate. Tune topics and controller/perception settings in `src/autonomous_control/config/autonomous_params.yaml`.

## Real car and Gazebo model

The same pipeline also runs on the real car (Raspberry Pi 4B) and on a Gazebo model of it.

| Package / folder | Contents |
|---|---|
| `ros2_ws/src/rc_car_hardware` | Pi drivers (motors + encoders, steering servo, ultrasonic, camera, IMU) and `autonomy.launch.py` for the team pipeline on the car |
| `ros2_ws/src/rc_car_localization` | wheel odometry + MPU6050 gyro fused by an EKF (`robot_localization`) -> `/odometry/filtered`; `ISAAC_SIM_IMU.md` for adding the IMU in Isaac Sim |
| `ros2_ws/src/rc_car_description` | URDF of the real car from the CAD (sensors at their mounting points), Gazebo worlds for Task 1 and Task 2 |
| `ros2_ws/src/team_sim_bridge` | runs this pipeline on the Gazebo model, scores runs (tape contact, lane error, box clearance), test scripts |
| `tools/` | Pi setup and bench-test scripts, Arduino IMU test, `find-pi.ps1` |
| `docs/wiring/`, `docs/hardware/` | wiring diagram, Raspberry Pi guide |

```bash
# Gazebo (laptop):
ros2 launch team_sim_bridge autonomy.launch.py [track:=task1]
# Real car (Pi):
ros2 launch rc_car_hardware hardware.launch.py
ros2 launch rc_car_localization localization.launch.py use_sim_time:=false publish_tf:=true
ros2 launch rc_car_hardware autonomy.launch.py            # dry run; dry_run:=false to drive
```

Settings added for the car (defaults keep the previous behaviour): `lane_preprocessing.publish_debug_images`,
`path_generator.draw_path_image`; `path_converter` skips its visualization work when `publish_visualization`
is false. `obstacle_detector.obstacle_threshold` is now 2.0 m (Gazebo: 1.5 m fails Task 2, 2.0 m passes).

## ROS bags and large files

ROS bags and other large files that cannot be uploaded to GitHub are available in the [Google Drive folder](https://drive.google.com/drive/folders/1EmJf8H8wta75omdWdYyUTumoh3N_2NfD?usp=drive_link).
