# rc_car_localization: wheel odometry + IMU fusion (EKF)

Covers the localization part of the brief (§5.4): estimate where the car is and which way it points
by fusing the wheel encoders with the MPU6050 gyro.

```
/joint_states ──► wheel_odometry ──► /wheel/odometry ─┐
 (rear wheel rates,                                   ├─► robot_localization ekf_node ──► /odometry/filtered
  steering angles)                    /imu (gyro z) ──┘      (2-D, odom frame)
```

| Node | Input | Output |
|---|---|---|
| `wheel_odometry` | `/joint_states`: `rear_left/right_wheel_joint` velocity (rad/s), `front_left/right_steer_joint` position (rad) | `/wheel/odometry` (odom → base_footprint): v = r·(ωL+ωR)/2, yaw rate = v·tan(δ)/L |
| `ekf_node` (robot_localization) | `/wheel/odometry` (vx, vy = 0, yaw rate), `/imu` (yaw rate) | `/odometry/filtered` |
| `compare_localization` | the above + `/ground_truth/odom` (Gazebo only) | RMS / max / final position and heading error |

Car constants (parameters of `wheel_odometry`): wheel radius 0.0325 m, wheelbase 0.230 m.
The IMU is mounted rotated (x backward, y right, z up); the EKF rotates its readings into the
car frame using the `imu_link` transform from robot_state_publisher, so the URDF must contain
`imu_link` with `rpy="0 0 π"`.

Why fuse? Wheel odometry gets speed right but its turn rate depends on the steering angle, which
on a real servo is only known roughly (trim, linkage play, the 40° servo → 35° wheel ratio).
A small steering error integrates into a large heading error. The gyro measures turn rate
directly, so the EKF trusts it for heading and the wheels for distance.

## Run

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
# with the simulation (or the car) already running:
ros2 launch rc_car_localization localization.launch.py            # use_sim_time:=false on the car
ros2 topic echo /odometry/filtered --field pose.pose.position
```

Feed it to the team's Pure Pursuit (speed-adaptive lookahead) with
`odom_topic: /odometry/filtered` in their parameters.

Headless test, Task 2 track, scored against ground truth:

```bash
bash ros2_ws/src/team_sim_bridge/scripts/test_localization.sh 0.0 35.0   # args: steering_bias_deg duration_s
```

## Results (Gazebo, Task 2 run, 10.7 m driven, lane change both ways)

| Estimate | Steering calibrated: pos RMS / final / yaw final | Steering 2° off: pos RMS / final / yaw final |
|---|---|---|
| Wheel odometry only | 2.1 cm / 2.1 cm / 0.22° | **77 cm / 121 cm / 36°** |
| **EKF (wheel + IMU)** | **1.7 cm / 1.0 cm / 0.07°** | **2.4 cm / 2.9 cm / 0.35°** |

The "2° off" column adds a fixed 2° error to the steering angle the odometry uses, like a
mis-trimmed servo. Wheel odometry alone drifts more than a metre; with the gyro the error stays
within 3 cm. A repeat run of the 2° case gave 8.1 m / 94° for wheels only and 7 cm / 0.8° for
the EKF: the wheel-only error depends on how long the car drives, the EKF error stays small. (In simulation wheels do not slip, so the calibrated case is optimistic.)

## On the real car

The same launch works if the hardware driver publishes `sensor_msgs/JointState` with the same
joint names: wheel velocity = encoder count rate × 2π / 1496 (Hiwonder 4-channel driver,
JGA25-370 34:1, 11 PPR ×4 edges), steering position = servo angle × 0.875; and an MPU6050 node
publishes `/imu` (`frame_id: imu_link`, rad/s, m/s²). Measure the gyro bias at standstill
and subtract it before publishing.

## Isaac Sim IMU (for the Isaac Sim scene)

See [ISAAC_SIM_IMU.md](ISAAC_SIM_IMU.md).
