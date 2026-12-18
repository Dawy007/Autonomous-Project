# Working on the Raspberry Pi

Practical guide for the car's Raspberry Pi 4B (Ubuntu 24.04, user `jarvis`). Read sections 1–4
before the first hardware session; sections 5–7 are reference.

---

## 1. Connecting

| What | Command / action |
|---|---|
| Terminal on the Pi | `ssh pi` (shortcut in `~/.ssh/config` → `jarvis@jarvis.local`; `tools/find-pi.ps1` finds the address if the name fails) |
| Edit code on the Pi in VS Code | `F1` → **Remote-SSH: Connect to Host…** → `pi`. Then **File > Open Folder** → `/home/jarvis/...`. The terminal inside that window runs on the Pi |
| Copy a file to the Pi | `scp my_node.py pi:~/` |
| Copy a file back | `scp pi:~/logs/run1.csv .` |
| Copy a whole folder | `scp -r my_pkg pi:~/ros2_ws/src/` |

The Pi's address comes from the phone hotspot and can change. If `ssh pi` times out, find the new
address (devices whose network ID starts `d8-3a-dd`, `dc-a6-32`, `e4-5f-01` or `b8-27-eb` are
Raspberry Pis) and update `HostName` in the SSH config.

## 2. Powering on and off safely

- **Never pull the power while the Pi is running.** The SD card can corrupt and lose everything.
  Shut down first: `sudo shutdown now`, wait until the green LED stops blinking (about 10 s), then cut power.
- Restart: `sudo reboot`.
- The emergency stop cuts only the motor driver: the Pi stays on, so you can still log in and see what happened.
- Under-voltage makes the Pi slow down or reboot. Check after any odd behaviour:
  `cat /sys/class/thermal/thermal_zone0/temp` (milli-°C; keep under 80 000) and `dmesg | grep -i voltage`.

## 3. Habits that save hours

1. **Wheels off the ground** (car on a box) for every motor test. A wrong sign or a bug drives the car off the table.
2. **One change at a time**, then test. Write down what you changed.
3. **Run long jobs in `tmux`**, so they survive a dropped Wi-Fi connection:
   `tmux new -s car` starts a session; `Ctrl+b` then `d` detaches; `tmux attach -t car` comes back.
   `Ctrl+b` then `%` or `"` splits the window to watch two things at once.
4. **Keep code in git**, not only on the Pi. The SD card is the least reliable part of the car.
5. **Check the battery** before each session (3S pack: 12.6 V full, 11.1 V nominal, stop below about 10.5 V).

## 4. Linux commands you will use daily

| Task | Command |
|---|---|
| Where am I / what is here | `pwd`, `ls -la` |
| Move around | `cd ~/ros2_ws`, `cd ..` |
| Read a file | `cat file`, `less file` (q to quit), `tail -f log.txt` (follow live) |
| Edit a file in the terminal | `nano file` (Ctrl+O save, Ctrl+X exit), or VS Code Remote-SSH |
| Install a package | `sudo apt update && sudo apt install <name>` |
| What is running | `htop` (q to quit) |
| Stop a program | `Ctrl+C`; if stuck: `pkill -f <name>` |
| Disk space | `df -h` |
| Who is using a device | `ls -l /dev/i2c-1 /dev/video0`, `groups` |

## 5. The car's hardware, from the Pi's side

| Part | How the Pi sees it | Quick check |
|---|---|---|
| Motor + encoder driver (Hiwonder 4-ch) | I2C bus 1, address **0x34** | `i2cdetect -y 1` shows `34` |
| MPU6050 IMU | I2C bus 1, address **0x68** (0x69 if AD0 is high) | `i2cdetect -y 1` shows `68` |
| Steering servo | PWM on **GPIO12** (pin 32) | servo test script |
| HC-SR04 ultrasonic | TRIG **GPIO23** (pin 16), ECHO **GPIO24** (pin 18) | ultrasonic test script |
| Camera | USB, `/dev/video0` | `v4l2-ctl --list-devices` |

I2C pins: SDA = pin 3 (GPIO2), SCL = pin 5 (GPIO3). All signals are 3.3 V; nothing 5 V may go into a GPIO pin.

Hiwonder driver registers used by the tests:

| Register | Meaning |
|---|---|
| 0x00 | battery voltage (mV, 2 bytes, little-endian) |
| 0x14 | motor type (encoder motor) |
| 0x15 | encoder polarity (write 0 for this board) |
| 0x1F | motor PWM, 4 signed bytes, −100…100 |
| 0x33 | motor speed command, 4 signed bytes |
| 0x3C | encoder counts, 4 × int32 little-endian |

## 6. ROS 2 on the Pi

```bash
source /opt/ros/jazzy/setup.bash          # every new terminal (or add to ~/.bashrc)
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws
colcon build --symlink-install && source install/setup.bash
```

To see the Pi's topics from the laptop, both must use the same `ROS_DOMAIN_ID`
(`export ROS_DOMAIN_ID=7` in `~/.bashrc` on both). WSL on the laptop needs mirrored networking for
this to work; that is set up when we get there.

## 7. Low-level driver test order

Each step only needs the ones before it. Do not skip ahead.

1. **System check:** OS, ROS 2, I2C enabled, user in the `i2c`, `gpio`, `video` groups.
2. **I2C scan:** the driver at 0x34 and the IMU at 0x68 both answer.
3. **Battery voltage** through the driver (register 0x00): matches a multimeter.
4. **IMU:** at rest, about +9.8 m/s² on the up axis and gyro near 0; tilt and turn the car and watch the signs.
5. **Encoders by hand** (motors off): turn each wheel one turn forward, counts change by about ±1496.
6. **Motors** (wheels lifted, low PWM ±20): each wheel turns the right way; encoder counts follow.
7. **Servo:** centre, then ±35° at the wheels; find the PWM that makes the wheels straight.
8. **Ultrasonic:** a box at 0.5, 1.0 and 2.0 m reads within ±2 cm.
9. **Camera:** 1080p30 frames, correct exposure on the track.

Only after all nine pass: ROS 2 driver nodes that publish the same topics the simulation used.
