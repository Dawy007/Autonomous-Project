# Camera Perception and Lane Processing

This guide describes the implemented camera-to-steering pipeline in this repository. It follows the live ROS 2 configuration in `ros2_ws/src/autonomous_control/config/autonomous_params.yaml`; parameter-file values override node defaults when the pipeline launch file starts the nodes.

> **Which values apply?** The numbers here are the shared defaults. Gazebo changes a few of them in
> `team_sim_bridge/config/gazebo_overrides.yaml`, and the real car changes many in
> `rc_car_hardware/config/car_team_overrides.yaml` (search area, tape threshold relative to the floor, camera tilt and
> calibration, lane width, obstacle distance). In both, position and speed come from the Kalman filter on
> `/odometry/filtered`; `odom_pose_estimator` is used only with Isaac Sim.

## Pipeline at a Glance

```mermaid
flowchart LR
    CAM[Camera<br/>/camera/image_raw] --> PRE[lane_preprocessing<br/>segment, track, fit B1/B2/B3]
    PRE -->|21-value boundary array| GEN[path_generator<br/>average adjacent boundaries]
    GEN -->|image-space lane centers| CONV[path_converter<br/>project to base_link]
    CONV -->|left/right Path| LM[lane_manager<br/>validate and select]
    LM -->|selected_path| PP[pure_pursuit<br/>lookahead steering]
    ODOM[Wheel encoders + IMU] --> EST[Kalman filter]
    EST -->|/odometry/filtered| PP
    EST -->|/odometry/filtered| SPEED
    DIST[Obstacle range<br/>/obstacle_distance] --> OBS[obstacle_detector]
    OBS -->|/obstacle_detected| LM
    PP --> SPEED[speed_controller]
    LM -->|behavior state| SPEED
    SPEED --> CMD[/ackermann_cmd]
```

The main implementation files are [lane_preprocessing.py](../ros2_ws/src/autonomous_perception/autonomous_perception/lane_preprocessing.py), [path_generator.py](../ros2_ws/src/autonomous_control/autonomous_control/path_generator.py), [path_converter.py](../ros2_ws/src/autonomous_control/autonomous_control/path_converter.py), [lane_manager.py](../ros2_ws/src/autonomous_control/autonomous_control/lane_manager.py), and [pure_Pursuit.py](../ros2_ws/src/autonomous_control/autonomous_control/pure_Pursuit.py). The shared settings are in [autonomous_params.yaml](../ros2_ws/src/autonomous_control/config/autonomous_params.yaml).

## Coordinate Frames and Messages

The processing stages use two different coordinate spaces:

- **Image/ROI space:** `x` is horizontal pixels from the left edge. Normalized `y` runs from `0` at the top of the ROI to `1` at the bottom.
- **Vehicle space:** `base_link` uses `+X` forward, `+Y` left, and `+Z` up. Paths published by `path_converter` are `nav_msgs/Path` in `base_link`.
- **Visualization/world space:** RViz uses Isaac's odometry frame, normally `odom`. The visualization node publishes a separate vehicle frame driven by `/odom` so the visualization model does not conflict with Isaac's TF tree.

Important topics:

| Topic | Type | Purpose |
| --- | --- | --- |
| `/camera/image_raw` | `sensor_msgs/Image` | Camera input |
| `/lane_perception/binary_mask` | `sensor_msgs/Image` | Thresholded dark-marking mask |
| `/lane_perception/debug_image` | `sensor_msgs/Image` | Camera view with detected boundaries and centers |
| `/lane_perception/boundaries` | `std_msgs/Float32MultiArray` | Three boundary fits, validity/confidence, and two lane-center fits |
| `/lane_planning/image_paths` | `std_msgs/Float32MultiArray` | Two image-space center paths and validity flags |
| `/lane_planning/left_path`, `/lane_planning/right_path` | `nav_msgs/Path` | Ground-projected candidate lane centers |
| `/lane_planning/selected_path` | `nav_msgs/Path` | The path currently selected by the lane manager |
| `/control/pure_pursuit_status` | `std_msgs/String` | Tracking or path-invalid status |
| `/control/steering_angle` | `std_msgs/Float32` | Pure Pursuit steering request in radians |

## 1. Image Input and Region of Interest

`lane_preprocessing` converts each incoming image to BGR8 through `cv_bridge`. It crops a horizontal region of interest (ROI) using fractions of the image height:

- `roi_top_ratio = 0.52`
- `roi_bottom_ratio = 0.98`

Thus processing ignores the top 52% of the image and the bottommost 2%. The ROI keeps the near road and most forward lane-marking pixels while excluding sky and irrelevant image regions. `path_generator` uses the same ROI ratios when drawing image-space paths, and `path_converter` uses them to map normalized ROI coordinates back to image rows; keep all three values synchronized.

The current reference camera calibration is 1920 x 1080 with a 2.8 mm focal length, 4.8 mm horizontal aperture, and 2.7 mm vertical aperture. The configured pose relative to `base_link` is X=0.20752 m, Y=0 m, Z=0.2 m. These values are used by `path_converter`; they do not dynamically read camera intrinsics or orientation from Isaac Sim.

## Isaac Odometry Pose Estimation (Isaac Sim only)

`odom_pose_estimator` consumes raw Isaac Sim `/odom` and publishes `/estimated_odom`. All downstream consumers use `/estimated_odom`; the raw topic is reserved as the estimator input.

The estimator seeds X, Y, Z, and yaw from the first valid Isaac pose. For each later sample with a positive timestamp delta no greater than `maximum_integration_dt_s` (currently 0.25 s), it integrates Isaac's child-frame `linear.x`, `linear.y`, and `angular.z`. It uses a midpoint heading for the body-to-world velocity rotation:

```text
delta_yaw = angular_z * dt
mid_yaw = yaw + delta_yaw / 2
delta_x = (linear_x * cos(mid_yaw) - linear_y * sin(mid_yaw)) * dt
delta_y = (linear_x * sin(mid_yaw) + linear_y * cos(mid_yaw)) * dt
```

Yaw is advanced by `delta_yaw` and normalized. Z is copied from Isaac's pose, while the output orientation is planar yaw-only. The source twist and covariance fields are copied to the output message. If timestamps repeat, go backward, or jump by more than the maximum interval, the estimator re-anchors X, Y, Z, and yaw from the current Isaac pose rather than integrating across the discontinuity.

This is dead reckoning from simulator odometry, not independent sensor fusion: there is no IMU correction, and integrating twist can drift. Isaac's pose is used for initialization and discontinuity recovery. The node is launched before the driving consumers; the shared `odom_topic` parameter is `/estimated_odom`, and its explicit input parameter remains `/odom`.

## 2. Dark-Marking Segmentation

The `create_black_mask` stage:

1. Converts the ROI from BGR to CIELAB and extracts its L (lightness) channel.
2. Applies a 3 x 3 Gaussian blur to reduce pixel noise.
3. Applies inverse binary thresholding at `dark_threshold = 55`. Pixels darker than the threshold become white in the mask; brighter pixels become black.
4. Applies a 3 x 3 morphological close to connect small gaps in markings.

Morphological opening is intentionally not used because it can erase thin, distant tape. The active configuration allows tape runs as narrow as one pixel and limits candidate run width to 6.5% of the image width.

## 3. Scanline Candidates and Boundary Tracks

For each frame, `detect_scanline_candidates` samples 100 horizontal rows through the ROI, scanning from bottom to top. On each row, contiguous white regions in the binary mask are possible dark-tape markings.

A run is rejected if it is narrower than `min_tape_width` or wider than the configured maximum. Candidate runs are ranked using their mean lightness plus a small width penalty; up to 40 candidates per row are kept. This favors dark, thin markings without discarding every slightly brighter candidate.

`track_boundaries` links candidates from one scanline to the next:

- A track predicts its next X from its last point, or from the slope between its last two points.
- Predicted slope is clipped to avoid extreme extrapolations.
- Candidate-to-track matches are gated by a horizontal distance that grows with the gap between scanlines.
- All possible matches are sorted by distance; the closest unused track/candidate pairs are assigned first.
- Unmatched candidates start tracks. Tracks survive up to 20 missed scanlines, and the tracker holds at most 60 active tracks.
- Tracks with too few observations are discarded during fitting.

This is geometric image-space tracking. It does not use a trained model or optical flow.

## 4. Curve Fitting and Confidence

Each sufficiently long track is fitted as a quadratic curve:

```text
x = a * y_normalized^2 + b * y_normalized + c
```

The fit uses normalized vertical coordinates so coefficient magnitudes are less dependent on image height. `robust_polynomial_fit` iteratively rejects outliers using residual median and median absolute deviation, then refits. This prevents a few unrelated dark pixels from pulling a lane curve far away from its tape.

A fitted track is accepted only if it meets all of these conditions:

- At least 5 inlier points.
- At least 8% vertical span of the ROI.
- RMS fitting error no larger than 3.5% of the image width.
- Confidence at least 0.25.

The confidence components are calculated as:

```text
point_score = min(1, inlier_count / 20)
span_score = min(1, vertical_span / 0.60)
fit_score = exp(-rms_residual / max(image_width * 0.01, 1))
confidence = 0.30 * point_score + 0.35 * span_score + 0.35 * fit_score
```

Accepted fits carry their quadratic coefficients, confidence, observed vertical extent, average tape width, and fit statistics to boundary selection.

### Hough lines are diagnostic only

The image callback also runs Canny edge detection (thresholds 50 and 150) followed by probabilistic Hough (`rho=1 px`, `theta=1 degree`, threshold 30, minimum segment length 35 px, maximum gap 45 px). Segments with less than 8 px vertical extent or a horizontal-to-vertical ratio above 5 are filtered. These segments are overlaid for debugging; they are not used in `track_boundaries` or the fitted B1/B2/B3 curves.

## 5. B1/B2/B3 Identity, Validation, and Smoothing

The perception node maintains three physical boundary slots ordered from image-left to image-right: B1, B2, and B3. This avoids renumbering a remaining line when one marking disappears.

### Startup with three or more lines

The selector examines candidate triples at normalized ROI height `y=0.70`. It orders each triple left-to-right, rejects adjacent gaps below 2.5% or above 70% of image width, then scores the remaining triples using fit confidence, inlier count, vertical span, and gap balance. The best triple initializes B1/B2/B3.

The triple quality is the sum, over its three boundaries, of `0.50 * confidence + 0.25 * min(inliers / 60, 1) + 0.25 * min(vertical_span / 0.60, 1)`. It is reduced by `0.20 * abs(log(gap_left / gap_right))`, which prefers reasonably balanced adjacent gaps without requiring exact symmetry.

### Startup with exactly two lines

Two plausible candidates can initialize one lane without a third line. The pair must have a plausible gap. Its midpoint relative to the image center determines which adjacent boundary slots it fills:

- Pair midpoint left of image center -> B1/B2, producing the left lane center.
- Pair midpoint right of image center -> B2/B3, producing the right lane center.

A single detected line is not enough to determine a lane center. When three boundaries are visible, both adjacent lane centers can be computed.

For startup pairs, the same y=0.70 reference is used; the gap must be between 2.5% and 70% of image width. Once identities are initialized, a missing boundary is not shifted into another slot. Candidate matching uses the average absolute X difference over reference heights that overlap the candidate's observed vertical span, and the maximum match distance is 20% of image width.

### After identities are initialized

New detections are associated with retained identity curves using mean image-space distance at reference heights. Matching is bounded by 20% of image width. A missing line remains missing rather than shifting another line into its slot. Identity history expires after 45 missed frames, after which an unmatched detection may initialize the expired slot.

Before publication, each boundary is checked for finite, in-image values and each adjacent pair is checked for plausible separation. If a pair is inconsistent, only the lower-confidence member is invalidated. This is intentionally less destructive than rejecting all three lines because of one bad fit.

Valid coefficients are temporally smoothed as 70% of the current fit plus 30% of the previous valid fit. A missing boundary is not published as valid merely because an old curve exists; the old curve is retained only temporarily for identity association.

## 6. Boundary Message and Lane-Center Calculation

`/lane_perception/boundaries` is a 21-value `Float32MultiArray`:

| Index range | Meaning |
| --- | --- |
| 0-2 | B1, B2, B3 validity flags |
| 3-5 | B1, B2, B3 confidence |
| 6-14 | Three boundary coefficient triples `(a, b, c)` |
| 15-17 | Left lane-center coefficients |
| 18-20 | Right lane-center coefficients |

Invalid coefficient triples are encoded as zeros, but consumers must use the validity flags rather than treating those zeros as real curves.

For each adjacent valid pair, lane center coefficients are the arithmetic mean of the boundary coefficients:

```text
left_center  = (B1 + B2) / 2
right_center = (B2 + B3) / 2
```

Since each boundary is represented by the same quadratic basis, averaging coefficients gives the midpoint curve at every normalized Y value.

## 7. Image-Space Path Generation

`path_generator` evaluates each valid center curve at 50 evenly spaced normalized Y values from the top to the bottom of the ROI. It publishes two fixed slots, left and right, on `/lane_planning/image_paths`:

```text
[ left_valid, right_valid,
  50 pairs (u_pixel, y_normalized) for left,
  50 pairs (u_pixel, y_normalized) for right ]
```

The total message length is 202 floats. Invalid paths keep their slot but use a zero-filled payload, so downstream nodes can parse a fixed layout. If only one boundary pair is valid, only that corresponding centerline slot is marked valid; the path generator draws it as a green `CENTER LINE` in its debug image.

The Hough transform runs on Canny edges and its line segments are drawn for diagnostics. The final B1/B2/B3 fits come from scanline tracks, not from Hough segments.

## 8. Projection into `base_link`

`path_converter` synchronizes image-space paths with the camera image size, scaling calibrated intrinsics when the incoming resolution differs from 1920 x 1080. Intrinsics are calculated as:

```text
fx = focal_length_mm / horizontal_aperture_mm * image_width
fy = focal_length_mm / vertical_aperture_mm   * image_height
cx = (image_width - 1) / 2
cy = (image_height - 1) / 2
```

For each normalized ROI row, the converter reconstructs its pixel row `v`. Assuming a flat ground plane and a level camera, it estimates forward distance from the camera as:

```text
vertical_offset = v - cy
forward_from_camera = camera_height * fy / vertical_offset
x_base_link = camera_forward_offset + forward_from_camera
```

The image-to-vehicle lateral mapping is:

```text
y_base_link = camera_lateral_offset
              - (u_pixel - cx) * forward_from_camera / fx
```

Pixels at or above the horizon (`vertical_offset <= 0`), non-finite projections, and points outside the 0.05 m to 15 m forward range are discarded. The resulting `nav_msgs/Path` uses `frame_id: base_link` and is ordered near-to-far. Its near end is extended backward by 0.45 m along the tangent from the first two path points, using 0.05 m samples.

This is a pinhole ground-plane projection, not a homography learned from calibration points. It uses the configured camera height, offsets and downward tilt (`camera_pitch_deg`, 0 = level) and assumes no sideways lean; if the camera moves, these values must be checked. On the real car, the camera driver straightens the picture first.

## 9. Lane Selection, Obstacle Response, and Steering

The lane manager accepts paths only when they have at least three finite poses in `base_link`. At startup it classifies a lane from the path nearest the vehicle origin. With only one valid lane center, it follows that sole path; with both paths valid, it compares their distance to the origin and requires a 0.10 m separation to classify confidently. Startup classification must remain stable for five updates; the ongoing physical-lane estimate uses three stable samples.

Obstacle distances are classified at a 1.5 m threshold. The detector treats readings at or below 0.02 m as no-return/clear and publishes a Boolean only after a valid reading. The lane manager requires three consecutive obstacle samples before changing lanes. A stale obstacle signal (0.6 s timeout) is a sensor fault and triggers emergency stop.

When following a lane, the lane manager selects that lane's centerline. On an obstacle it generates a smooth path toward the alternate lane if the alternate path is valid. If there is no safe target path, it requests an emergency stop. A temporary current-lane path loss without an obstacle keeps the current follow state; Pure Pursuit holds its last steering for the configured path-hold interval (currently 9 s), then stops if no valid path returns.

Pure Pursuit transforms center-origin path points to the rear-axle origin, chooses the first lookahead-circle intersection, and calculates curvature from the target's rear-axle coordinates:

```text
curvature = 2 * target_y / (target_x^2 + target_y^2)
steering = atan(wheelbase * curvature)
```

The wheelbase is 0.23 m and rear axle offset is 0.115 m. Adaptive lookahead currently ranges from 1.0 to 2.0 m according to measured odometry speed.

## 10. Useful Diagnostics

Start the pipeline after sourcing the workspace overlay:

```bash
source /opt/ros/<ros_distro>/setup.bash
cd ros2_ws
source install/setup.bash
ros2 launch autonomous_control autonomous_lane_pipeline.launch.py
```

Inspect these topics when the vehicle does not track a lane:

```bash
ros2 topic echo /lane_perception/boundaries
ros2 topic echo /lane_planning/image_paths
ros2 topic echo /lane_planning/left_path
ros2 topic echo /lane_planning/right_path
ros2 topic echo /lane_planning/selected_path
ros2 topic echo /control/pure_pursuit_status
```

- All boundary flags are zero: check the binary mask, ROI, and fitted-track confidence/coverage.
- Exactly two boundary flags are valid: expect one centerline, in the slot selected by the detected pair's position relative to the image center.
- A boundary is visible but its center is invalid: check pair separation and whether both fits overlap vertically.
- Image paths exist but ground paths are empty or distorted: check image resolution, focal length/apertures, camera height/forward offset, camera level assumption, and the `base_link` frame.
- Paths exist but `selected_path` is empty: check lane-manager state and whether the lane manager considers the path frame and pose count valid.
- `NO_LOOKAHEAD_TARGET` or other non-`TRACKING` status: inspect the selected path points relative to the rear axle and configured lookahead distance.

The debug mask and boundary image are useful for locating errors at the perception stage; `/lane_planning/path_image` and `/lane_planning/path_distance_image` help distinguish image-space detection problems from ground-projection problems.
