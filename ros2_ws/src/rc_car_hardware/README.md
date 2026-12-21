# rc_car_hardware

ROS 2 drivers for the real car on the Raspberry Pi 4B (Ubuntu 24.04, ROS 2 Jazzy). They publish
and accept the same topics as the simulation, so the team's pipeline runs on the car unchanged.

| Node | Hardware | Topics |
|---|---|---|
| `motor_servo_driver` | Hiwonder 4-channel encoder motor driver (I2C 0x34), steering servo (GPIO12, hardware PWM) | in: `/ackermann_cmd`; out: `/joint_states`, `/battery` |
| `ultrasonic_node` | HC-SR04 3.3 V (TRIG GPIO23, ECHO GPIO24) | `/obstacle_distance` (m, +inf = no echo), `/ultrasonic/range` |
| `csi_camera_node` | OV5647 wide camera on the CSI ribbon (`camera:=usb`: old USB webcam, `camera_node`) | `/camera/image_raw` (640x360, 15 Hz), `/camera/camera_info` |
| `imu_node` | MPU6050 (I2C 0x68), mounted x backward, y right, z up | `/imu` (50 Hz) |

## Run

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch rc_car_hardware hardware.launch.py                 # drivers + robot model (TF)
ros2 launch rc_car_localization localization.launch.py use_sim_time:=false publish_tf:=true
ros2 launch rc_car_hardware autonomy.launch.py                 # team pipeline, DRY RUN (car does not move)
ros2 launch rc_car_hardware autonomy.launch.py dry_run:=false  # team pipeline drives the car
```

Keep the car still for the first ~15 s after `hardware.launch.py`: the IMU measures its gyro offset.

- `autonomy.launch.py` starts the team's seven pipeline nodes with their `autonomous_params.yaml` plus
  `config/car_team_overrides.yaml` (real camera, our EKF odometry, 0.3 m/s, no debug images).
  `dry_run` (default true) remaps `speed_control`'s `/ackermann_cmd` to `/ackermann_cmd_dryrun`.
- `hardware.launch.py` also runs `robot_state_publisher` with `rc_car_description`
  (`camera_tilt_deg:=<deg>` for the real camera mount).

## Measured on the car (2026-12-16 to 12-19)

| Item | Value |
|---|---|
| Encoders | 1496 counts per wheel turn (M1 = rear left, M2 = rear right, forward positive) |
| Drive | only the closed-loop speed register (51) works; the PWM register (31) is ignored by this board |
| Speed | 2 m at 0.3 m/s: encoders 2.064 m = tape measure, 0.4 deg heading change |
| Steering | straight ahead = servo 90.6 deg; 5 deg backlash, compensated in the driver; above 90 deg = left |
| Ultrasonic | 0.990 m at 1 m, 2.051 m at 2 m, 2-3 mm spread, no missed echoes |
| Localization (with `rc_car_localization`) | full circle: EKF within 1-2 cm and 1.5 deg of the tape; wheels alone 43 cm / 40 deg off |
| CPU with all drivers + EKF + pipeline | about 70 % (camera 15 Hz); the Pi reaches 75-80 C: fit a heatsink or fan |

## Safety and robustness

- No `/ackermann_cmd` for 0.5 s: motors stop. On shutdown: motors stop, steering centres.
- The motor board keeps its last speed if the I2C bus stops answering: the driver logs
  "USE THE E-STOP" after 0.5 s; the e-stop is the real safety net.
- I2C runs at 50 kHz (`dtparam=i2c_arm_baudrate=50000`) and the driver keeps its traffic low:
  at 100 kHz with heavy polling the board's firmware hung and held SCL low (twice).
- Pi setup scripts and bench tests: `tools/raspberry_pi/` (see `tools/README.md`).
