# Isaac Sim environment

The first simulation of this project used NVIDIA Isaac Sim. The project now uses Gazebo (see the [README](../README.md));
the Isaac Sim scenes stay in `Issac_Sim_Env/`, with their floor and lighting in `Assets/`.

To use them, build `ros2_ws`, start Isaac Sim so that it publishes `/camera/image_raw`, `/odom` and
`/obstacle_distance`, then run `ros2 launch autonomous_control autonomous_lane_pipeline.launch.py`.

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
