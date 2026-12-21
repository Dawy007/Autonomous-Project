# Tools for the real car

## `find-pi.ps1` (Windows laptop)

Finds the car's Raspberry Pi on the phone hotspot, by its mDNS name (`jarvis.local`) or, if that
fails, by scanning the network for its MAC address, and updates the `pi-ip` entry in `~/.ssh/config`.

```powershell
powershell -ExecutionPolicy Bypass -File tools\find-pi.ps1     # add -Scan to skip the name lookup
```

## `raspberry_pi/` (copy to `~/hw_tests` on the Pi)

| File | Purpose |
|---|---|
| `setup_pwm_wifi.sh` | one-time (`sudo`): Wi-Fi power saving off, hardware PWM usable without sudo |
| `stop_drivers.sh` | stop everything the car runs (drivers, model, EKF, team pipeline), motors to 0 |
| `stop_pipeline.sh` | stop only the team pipeline |
| `servo_manual.py` | set the steering servo angle by hand (hardware PWM, GPIO12) |
| `ultrasonic_test.py` | HC-SR04 bench test: median, spread, missed echoes |
| `imu_axis_guided.py` | guided IMU axis test (nose up, right side down, turn left/right) |
| `camera_live_view.py` | live camera view in a browser (`http://<pi>:8080`) with a tilt guide: tape mask, tape lines, vanishing point, pitch in degrees |
| `lane_projection_check.py` | projects the detected boundaries onto the floor and prints the gaps (0.40 m expected on a 40 cm lane); args: height, seconds, roi_top, pitch, focal_px |
| `task_run.sh` | timed autonomous run: `bash task_run.sh <seconds> [speed] [obstacle_threshold] [label]`; the timer starts when the car starts moving, the run is logged to `~/hw_tests/runs/<label>.csv` |
| `run_logger.py` | logger used by `task_run.sh` (EKF pose, commands, lane offset 0.5 m ahead, obstacle distance); `--summary <csv>` prints the run summary |
| `car_start.sh` | clean start of drivers + localization: clears leftover ROS shared memory and checks that all data arrives (`data_check.py`) |
| `csi_live_view.py` | plain browser view of the CSI camera, no ROS (`:8080`) |
| `csi_aim_view.py` | aim the CSI camera sideways: stand the car centred and straight in a lane, the text says which way to turn |
| `csi_calib_capture.py` | photos of the chessboard page lying on the floor; `--mount` = only 3, after the mount was moved |

CSI camera calibration (page: `chessboard_A4_25mm.pdf`, print at 100 %): run `csi_calib_capture.py` on the Pi, copy
`~/hw_tests/calib_floor` to `tools/`, run `python3 tools/calibrate_floor.py` (lens, tilt, lean, height). If only the
mount moved: `csi_calib_capture.py --mount`, copy `calib_mount`, `calibrate_floor.py --mount`. Rebuild `rc_car_hardware`.
`tests/`: lane_manager start-up, virtual-lane and lane-change checks (`python3 <test> <path to lane_manager.py>`, ROS sourced).

Lessons from bring-up:
- On a fresh PWM channel write `period` first: this kernel rejects `duty_cycle`/`enable` while it is 0.
- Never use `lgpio` on GPIO12: claiming the pin switches it out of PWM mode until a reboot.
- The Hiwonder board only drives through its speed register (51), after motor type (reg 20 = 3),
  polarity (reg 21 = 0) and a 2 s wait.

## `arduino/mpu6050_nano_test/`

Stand-alone MPU6050 health check on an Arduino Nano (prints acceleration, gyro and a verdict).
Used to confirm a faulty IMU independently of the Pi.
