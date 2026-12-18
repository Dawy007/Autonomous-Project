# IMU and localization in Isaac Sim: step-by-step guide

This guide adds the MPU6050 IMU to the car in the Isaac Sim scene and runs the localization
(wheel odometry + IMU, fused by an EKF) on top of it. The result is the car's position and heading
on `/odometry/filtered`, which covers the localization requirement of the brief (§5.4).

> The Isaac Sim part is written from NVIDIA's documentation (sources at the end) and has not been
> run on Isaac Sim yet. The localization package itself is tested in Gazebo (results in
> [README.md](README.md)). If a step does not match what you see, note your Isaac Sim version and
> the exact error; see "If it still crashes" below.

**Time needed:** about 30 minutes.

---

## 0. What you need

- The car stage that already drives in Isaac Sim (imported from `RC_car_steerable_edited.urdf`).
- ROS 2 Jazzy on the machine that runs the team nodes, and the ROS 2 bridge enabled in Isaac Sim
  (it already is if the camera topic works).
- This package, `rc_car_localization`, copied to `ros2_ws/src/`.

What Isaac Sim must publish at the end:

| Topic | Type | Details |
|---|---|---|
| `/imu` | `sensor_msgs/Imu` | `frame_id: imu_link`, 60–100 Hz |
| `/joint_states` | `sensor_msgs/JointState` | must include `rear_left_wheel_joint`, `rear_right_wheel_joint` (velocity) and `front_left_steer_joint`, `front_right_steer_joint` (position) |
| `/clock` | `rosgraph_msgs/Clock` | simulation time |

You do **not** need to change the URDF. The launch file creates `imu_link` for you.

---

## 1. Why it probably crashed

Check these before starting again. Most IMU crashes come from one of them:

1. **The IMU is not under the car body.** The IMU sensor measures the motion of the rigid body it
   is attached to. If it sits at `/World`, or inside an empty Xform, it has nothing to measure.
2. **A rigid body, collider or mass was added to the IMU** (or to an `imu_link` prim inside the
   car). A rigid body nested inside the car's articulation breaks the physics. The sensor needs
   no physics of its own.
3. **An `imu_link` was added to the URDF and re-imported.** The importer's *Merge Fixed Joints*
   option removes fixed-joint links, so the link you expected is gone and the graph points at a
   prim that does not exist.
4. **The Action Graph mixes old and new nodes.** Node names changed in Isaac Sim 6.0
   (`omni.isaac.*` → `isaacsim.*`). A graph copied from an older tutorial or project can fail.
5. **The sensor was created while the simulation was playing.** Always stop first.

**Start clean:** delete any IMU prim, `imu_link` prim and IMU Action Graph you added before, and
re-open the car stage.

---

## 2. Add the IMU sensor

1. **Stop** the simulation (square button). Do every step below while it is stopped.
2. In the **Stage** panel, find the car's body link `base_link`.
3. Right-click `base_link` → **Create > Isaac > Sensors > Imu Sensor**.
   The new prim must appear **indented under `base_link`**. Rename it `Imu_Sensor`.
4. Select `Imu_Sensor` and in **Property > Transform** set:

   | Field | Value | Why |
   |---|---|---|
   | Translate | `0, 0, 0.025` | IMU is at the car centre, 25 mm above `base_link` (20 mm standoffs on the 5 mm plate) |
   | Rotate | `0, 0, 180` | the MPU6050 is mounted with +x pointing **backward**, +y right, +z up |
   | Scale | `1, 1, 1` | |

5. Do **not** add anything from *Add > Physics* to this prim.
6. Save the stage (**File > Save**).

---

## 3. Build the Action Graph

1. **Window > Graph Editors > Action Graph** → **New Action Graph**.
2. Add these nodes (search them by name in the graph panel) and set them as shown:

| Node | Settings |
|---|---|
| `On Playback Tick` | – |
| `ROS2 Context` | – |
| `Isaac Read Simulation Time` | – |
| `Isaac Read IMU Node` | **IMU Prim** → `Imu_Sensor` (the sensor, **not** `base_link`); **Read Gravity** = on |
| `ROS2 Publish Imu` | **topicName** = `imu`, **frameId** = `imu_link` |
| `ROS2 Publish Joint State` | **targetPrim** → the car's articulation root (the top prim of the car); **topicName** = `joint_states` |
| `ROS2 Publish Clock` | **topicName** = `clock` |

3. Connect them:

```
On Playback Tick ──exec──► Isaac Read IMU Node ──exec──► ROS2 Publish Imu
                 ├─exec──► ROS2 Publish Joint State
                 └─exec──► ROS2 Publish Clock

Isaac Read IMU Node: Ang Vel   ──► ROS2 Publish Imu: Angular Velocity
                     Lin Acc   ──► ROS2 Publish Imu: Linear Acceleration
                     Orientation ─► ROS2 Publish Imu: Orientation

Isaac Read Simulation Time: Simulation Time ──► Timestamp of all three publishers
ROS2 Context: Context ──────────────────────► Context of all three publishers
```

4. If the scene already has a graph publishing `/clock` or `/joint_states`, do not add a second
   one; two publishers on the same topic confuse the nodes.
5. Save the stage.

---

## 4. Check the IMU (before running anything else)

Press **Play**, then in a terminal:

```bash
ros2 topic hz /imu                          # expect about 60-100 Hz
ros2 topic echo /imu --once                 # car standing still
ros2 topic echo /joint_states --once        # the four joint names above must be present
```

Expected values:

| Situation | Field | Expected |
|---|---|---|
| Standing still, level | `linear_acceleration.z` | about **+9.8** |
| Standing still | `angular_velocity` x, y, z | about **0** |
| Turning **left** (counter-clockwise seen from above) | `angular_velocity.z` | **positive** |
| Speeding up **forward** | `linear_acceleration.x` | **negative** (sensor x points backward) |
| Driving forward | rear wheel velocities in `/joint_states` | **positive** |

If `angular_velocity.z` has the wrong sign or `linear_acceleration.x` is positive when speeding
up, the rotation in step 2.4 is wrong.

---

## 5. Run the localization

Once, on the ROS 2 machine:

```bash
sudo apt install ros-jazzy-robot-localization
cd ~/ros2_ws        # the team workspace, with rc_car_localization in src/
colcon build --packages-select rc_car_localization
source install/setup.bash
```

Each run (Isaac Sim playing):

```bash
ros2 launch rc_car_localization localization.launch.py base_frame:=base_link imu_static_tf:=true
```

- `base_frame:=base_link`: the team URDF's root link is `base_link` (our Gazebo model uses `base_footprint`).
- `imu_static_tf:=true`: publishes the `base_link → imu_link` transform (0, 0, 0.025 m, yaw 180°),
  so the URDF does not need an `imu_link`.
- If driving forward makes the position go **backward**, add `wheel_velocity_sign:=-1.0`.

Three nodes start: `imu_static_tf`, `wheel_odometry` and `ekf_filter_node`.

---

## 6. Check the result

```bash
ros2 topic hz /wheel/odometry               # about the joint_states rate
ros2 topic hz /odometry/filtered            # about 30 Hz
ros2 topic echo /odometry/filtered --field pose.pose
```

Run the lane-following task and watch `/odometry/filtered`:

- At the start: x ≈ 0, y ≈ 0.
- At the end of the 10 m track: x ≈ 10, y ≈ 0 (Task 1), or y back near 0 after both lane changes (Task 2).
- During a lane change to the left lane, y rises by about 0.4 m.

To let the team's Pure Pursuit use it, set in `autonomous_params.yaml`:

```yaml
odom_topic: /odometry/filtered
```

---

## 7. If something goes wrong

| Symptom | Cause | Fix |
|---|---|---|
| Isaac Sim crashes on Play | One of the causes in section 1 | Start clean, follow sections 2–3 exactly |
| `/imu` does not appear | Graph not running, or missing ROS2 Context | Check the Play button is on and Context is wired to the publisher |
| `/imu` values all zero | IMU Prim points at the wrong prim | Set it to `Imu_Sensor` |
| EKF warns "Could not obtain transform from imu_link" | `imu_static_tf:=true` missing, or wrong `frame_id` | Use the launch command in section 5; `frameId` must be `imu_link` |
| `/wheel/odometry` silent | `/joint_states` missing or joint names differ | Check `ros2 topic echo /joint_states --once` |
| Nodes print nothing / time jumps | `/clock` not published | Add `ROS2 Publish Clock` (section 3) |
| Position goes backward | Wheel joint direction | `wheel_velocity_sign:=-1.0` |
| Heading turns the wrong way | IMU rotation wrong | Section 4 sign checks |

**If it still crashes:** stop, then send the last 30 lines of Isaac Sim's console
(**Window > Console**, or the terminal Isaac Sim was started from), the Isaac Sim version
(**Help > About**), and a screenshot of the Stage tree around `base_link` and of the Action Graph.

---

## Sources

- NVIDIA, *Create IMU and OmniGraph for publishing IMU data*:
  https://docs.nvidia.com/learning/physical-ai/going-further-with-robotics/latest/digital-twin-robotics/04-create-imu-and-omnigraph-for-publishing-imu-data.html
- Isaac Sim, *ROS 2 publish rate*:
  https://docs.isaacsim.omniverse.nvidia.com/latest/ros2_tutorials/tutorial_series/tutorial_ros2_publish_rate.html
- Isaac Sim 6.0 ROS 2 OmniGraph migration (renamed nodes and inputs):
  https://docs.isaacsim.omniverse.nvidia.com/6.2.0/migration_guides/isaac_sim_6_0/ros2_omnigraph_migration.html
