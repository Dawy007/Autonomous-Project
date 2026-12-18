# rc_car_description

The team's RC car as a ROS 2 robot description, for RViz and Gazebo Harmonic. It is
generated from the SolidWorks export `urdf/RC_car_steerable.original.urdf`; the original is
kept unchanged.

| File | Use it for |
|---|---|
| `urdf/rc_car.urdf.xacro` | the source model, with adjustable camera and ultrasonic mounts (needs `xacro`) |
| `urdf/rc_car.urdf` | the same model as a plain URDF with the default settings (camera tilt 20°, offsets 0, CAD meshes). Its mesh paths are relative (`../meshes/...`), so use it for tools that cannot run xacro, such as the Isaac Sim URDF importer, which ignores the `<gazebo>` sections. Regenerate it after editing the xacro: `xacro urdf/rc_car.urdf.xacro \| sed 's#package://rc_car_description/meshes#../meshes#' > urdf/rc_car.urdf` |
| `urdf/RC_car_steerable.original.urdf` | the unchanged SolidWorks export, for reference |

## Run it

Put this folder in the `src/` folder of a ROS 2 Jazzy workspace, then from the workspace root:

```bash
colcon build --symlink-install --packages-select rc_car_description
source install/setup.bash

# 1. Look at the model in RViz, with sliders for steering and wheels
ros2 launch rc_car_description display.launch.py

# 2. Drive it in Gazebo (test world: two tapes 0.40 m apart, a box 1.2 m ahead)
ros2 launch rc_car_description gazebo.launch.py rviz:=true
ros2 run teleop_twist_keyboard teleop_twist_keyboard        # second terminal
```

### Demo on the Task 2 track

```bash
ros2 launch rc_car_description demo.launch.py
ros2 run teleop_twist_keyboard teleop_twist_keyboard        # second terminal: i = forward, j/l = steer, k = stop
```

Opens Gazebo with `worlds/task2_track.sdf` (10 m, two 0.40 m lanes of black tape, boxes at 4 m in
the right lane and 8 m in the left lane; the car starts at the start line in the right lane) and
RViz (car, camera image, ultrasonic hits, IMU axes and acceleration, odometry trail).

| Demo argument | Default | Meaning |
|---|---|---|
| `gazebo_gui` | true | false: run Gazebo without its window (faster) |
| `camera_rate` | 15 | camera Hz in the demo |
| `plot` | false | true: also open rqt_plot of the IMU yaw rate and forward acceleration |
| `mesh_detail` | low | low or full CAD meshes |

On a laptop without working GPU rendering (for example WSL, where the D3D12 path crashes Gazebo's
window), everything renders on the CPU and the simulation runs at about 0.4–0.5× real time. All
nodes use simulation time, so the behaviour is the same, only slower.

Launch arguments, accepted by both launch files:

| Argument | Default | Range | Meaning |
|---|---|---|---|
| `camera_tilt_deg` | 20.0 | 0–60 | webcam tilt, positive = looking down |
| `camera_height_offset` | 0.0 | −0.020–0.020 m | webcam slider |
| `ultrasonic_height_offset` | 0.0 | −0.020–0.030 m | HC-SR04 slider |
| `use_meshes` | true | true/false | CAD meshes (true) or simple shapes of the same size (false, faster) |
| `mesh_detail` | low | low/full | `meshes/low` (about 18 % of the triangles, same size) or the original CAD meshes |
| `camera_rate` | 30 | Hz | camera frame rate |
| `camera_hfov_deg` | 82.15 | — | horizontal field of view: the Kisonli PC-2's 90° is diagonal at 16:9 |
| `max_speed` | 0.85 | m/s | top speed: 250 rpm (no load, 12 V) × 65 mm wheel; about 0.79 at the battery's nominal 11.1 V |

Gazebo launch only: `world:=<file.sdf>` and `rviz:=true`, plus `x:=`, `y:=` and `yaw:=` for
the spawn pose.

## Topics

| Topic | Type | Rate | Source |
|---|---|---|---|
| `/cmd_vel` | geometry_msgs/Twist | — | **input**: linear.x (m/s), angular.z (rad/s) |
| `/odom` | nav_msgs/Odometry | 30 Hz | Ackermann plugin (wheel odometry) |
| `/tf` | odom → base_footprint | 30 Hz | Ackermann plugin |
| `/joint_states` | sensor_msgs/JointState | — | wheel and steering angles |
| `/camera/image_raw`, `/camera/camera_info` | Image, CameraInfo | 30 Hz | 640×360 (16:9), 82.15° horizontal FOV, frame `camera_optical_frame` |
| `/imu` | sensor_msgs/Imu | 100 Hz | frame `imu_link` (x backward, y right, z up, as mounted), with noise; at rest z ≈ +9.8 |
| `/ultrasonic/scan` | sensor_msgs/LaserScan | 20 Hz | HC-SR04 as a 9-ray, ±7.5° fan, 0.02–4 m |
| `/clock` | rosgraph_msgs/Clock | — | simulation time (`use_sim_time: true`) |

## Hardware

| Component | Part | Key data used in this model |
|---|---|---|
| Drive motors (2, rear) | JGA25-370 12 V, 250 rpm, 34:1 gearbox, Hall encoder | 250 rpm no load / 140 rpm rated at 12 V; encoder 11 pulses per motor turn = **374 per wheel turn per channel** (1,496 counts with ×4 quadrature) = 0.137 mm per count |
| Wheels | rubber, 65 × 26 mm | radius 0.0325 m (the CAD wheel is 68 × 32.5 mm; its mesh is scaled to match) |
| Steering | MG996R servo, drag link, tie rod | 40° of servo travel gives 35° at the wheels: wheel = 0.875 × servo, servo = 1.143 × wheel (treated as linear). Full lock ±35° at the wheels needs ±40° at the servo. Servo pulse widths still to be calibrated |
| Motor driver | Hiwonder 4-channel encoder driver (SA8870C), I2C | 5–15 V input, 2 A per channel (2.5 A peak), 5 V / 1 A output |
| Computer | Raspberry Pi 4 Model B, 8 GB | can run Ubuntu 24.04 + ROS 2 Jazzy |
| Camera | Kisonli PC-2, USB 2.0 UVC | 1920×1080 at 30 fps, **90° diagonal** FOV, 16:9 → 82.15° horizontal, 52.2° vertical |
| Ultrasonic | HC-SR04 | 2 cm–4 m; echo line through a voltage divider to the Pi's 3.3 V input |
| IMU | MPU6050, I2C | at the centre of the car; mounted with +x backward, +y right, +z up: `base_link` turned 180° about z |
| Battery | 3 × Samsung INR18650-30Q in series (3S) | 11.1 V nominal, 12.6 V full, 3000 mAh; within the driver's 5–15 V; 185 g with holder |
| Mass | measured | **1.8 kg** total, including the shell (≈ 0.25–0.30 kg), camera (0.10 kg), cells and Pi |

## Car geometry

| Quantity | Value |
|---|---|
| Wheelbase | 0.230 m |
| Track (wheel centres) | 0.188 m |
| Overall width with wheels | 0.214 m (limit 0.30 m) |
| Wheel radius / width | 0.0325 m / 0.026 m |
| Steering limit | ±35° → minimum turning radius ≈ 0.33 m |
| Top speed | ≈ 0.79–0.89 m/s with no load (3S battery, 11.1–12.6 V); about 0.48 m/s at rated load |
| Mass | 1.80 kg; chassis link 1.34 kg with its centre of mass assumed at the middle of the body |
| Camera (tilt 20°) | 0.220 m ahead of and 0.176 m above `base_footprint` |
| Ultrasonic | 0.186 m ahead, 0.045 m above the ground (offset 0) |

## Changes from the SolidWorks export

1. The camera height, camera tilt and ultrasonic height were free prismatic or revolute
   joints. They are now **fixed joints** set by the launch arguments above; free joints would
   droop under gravity in Gazebo.
2. **`imu_link` added** for the MPU6050, at the centre of the car: x = y = 0, midway between
   the axles on the centre line, 20 mm above the 5 mm chassis plate (0.025 m above `base_link`,
   0.032 m above the ground).
3. **Wheel collisions are cylinders** instead of meshes, so the wheels roll smoothly in Gazebo.
4. **Steering links: 0.02 kg** with a realistic inertia, instead of 0.01 kg and 1e-6 kg·m².
5. **Mesh paths use `package://rc_car_description/meshes/`**, so RViz and Gazebo find them from
   any workspace. `use_meshes:=false` swaps them for simple shapes of the same size.
6. **`base_footprint` root link** added on the ground. KDL rejects a root link with mass, so
   odometry is reported as odom → base_footprint, with base_link 7 mm above it.
7. **Gazebo plugins:** AckermannSteering (rear drive, front steering, odometry),
   JointStatePublisher, and camera, IMU and ultrasonic sensors.
8. **Measured hardware data** (see Hardware): 65 × 26 mm wheels, 0.85 m/s speed limit, total
   mass 1.8 kg, camera 82.15° horizontal at 640×360, IMU axes x backward, y right, z up (180° yaw).

## CAD meshes

`meshes/low/` holds simplified copies (565,000 → 104,000 triangles, every part at full size),
made by `python tools/simplify_meshes.py` (needs `pip install fast-simplification numpy`). They are
the default because software rendering slows down sharply with the full meshes.

`meshes/` holds the eight STL files from the SolidWorks export (metres, ROS axes, each centred
on its link origin): `base_link.stl`, the four `*_wheel_link.stl`, `ultrasonic_yoke_link.stl`,
`webcam_slider_link.stl`, `webcam_tilt_link.stl`. The chassis mesh is about 307,000 triangles,
so it is used for display only; physics uses a simple box and cylinders. The wheel meshes are
scaled to the real 65 × 26 mm wheels.

## Overall dimensions (from the meshes; camera level, sliders at nominal)

| | |
|---|---|
| Length × width × height | 0.358 × 0.214 × 0.223 m |
| Chassis body | 0.280 × 0.180 m, top 0.145 m above the ground |
| Lowest point (ground clearance) | 7 mm: check this on the real car |

## Known limitations

- **Mass distribution** is estimated: the total (1.8 kg) is measured, but the chassis's centre
  of mass is assumed at the middle of the body, and the wheel mass (65 g) is a guess. Weigh a
  wheel and find the balance point of the car to refine them.
- **Camera intrinsics** come from the nominal 90° diagonal field of view. Calibrate the real
  camera (checkerboard) before relying on the projection for lane positions.
- **IMU orientation:** mounted with x backward, y right, z up, so `imu_joint` has a 180° yaw.
  The raw readings are in that frame; tf (or `robot_localization`) rotates them into
  `base_link`. Quick check on the car:
  - at rest, z acceleration reads about +9.8 m/s²;
  - lifting the **front** makes x acceleration **negative** (x points backward);
  - lifting the **left** side makes y acceleration **negative** (y points right);
  - turning left gives positive z angular velocity (z is still up).
- **The ultrasonic is simulated as a thin horizontal fan.** It does not model the real
  sensor's vertical beam spread, so floor echoes from a 4.6 cm mount height will not appear
  in simulation.
- **Odometry counts wheel rotation**, so it keeps increasing when the car pushes against an
  obstacle with its wheels spinning.
- **Simulation speed:** in WSL without a GPU display, rendering the camera and ultrasonic
  slows the simulation to about 0.6–0.7× real time. Results are still correct, because every
  node uses simulation time.
- **Wheel encoders** are inside the JGA25-370 motors but not drawn in the CAD. In simulation,
  the wheel angles in `/joint_states` stand in for them.
