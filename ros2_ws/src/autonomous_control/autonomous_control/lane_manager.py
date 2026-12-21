#!/usr/bin/env python3
"""Bidirectional ROS 2 Lane Manager for the Leatherback autonomous vehicle.

Inputs:
  /lane_planning/left_path    nav_msgs/Path
  /lane_planning/right_path   nav_msgs/Path
  /obstacle_detected          std_msgs/Bool

Outputs:
  /lane_planning/selected_path nav_msgs/Path
  /lane_planning/current_lane  std_msgs/String
      Values: LEFT, RIGHT, UNKNOWN
  /lane_planning/path_state    std_msgs/String
      Values: VALID, INVALID

Behavior states:
  INITIALIZING
  FOLLOW_LEFT
  CHANGE_TO_RIGHT
  FOLLOW_RIGHT
  CHANGE_TO_LEFT
  EMERGENCY_STOP

Assumptions:
  - Both lane paths use the same vehicle-relative frame (normally base_link).
  - +X is forward and +Y is left.
  - The adjacent lane is assumed clear during a lane change. The current
    obstacle input is not lane-specific and cannot verify that assumption.
  - No odometry is currently available. Lane-change completion is therefore
    estimated from the target lane path approaching the vehicle origin.
"""

import copy
import math
from typing import List, Optional, Tuple

import rclpy
from rclpy.node import Node

from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped, Quaternion
from std_msgs.msg import Bool, String


def quaternion_from_yaw(yaw: float) -> Quaternion:
    """Create a planar quaternion from a yaw angle."""
    q = Quaternion()
    q.z = math.sin(yaw / 2.0)
    q.w = math.cos(yaw / 2.0)
    return q


class LaneManager(Node):
    INITIALIZING = "INITIALIZING"
    FOLLOW_LEFT = "FOLLOW_LEFT"
    CHANGE_TO_RIGHT = "CHANGE_TO_RIGHT"
    FOLLOW_RIGHT = "FOLLOW_RIGHT"
    CHANGE_TO_LEFT = "CHANGE_TO_LEFT"
    EMERGENCY_STOP = "EMERGENCY_STOP"

    def __init__(self):
        super().__init__("lane_manager")

        # Topics
        self.declare_parameter("left_path_topic", "/lane_planning/left_path")
        self.declare_parameter("right_path_topic", "/lane_planning/right_path")
        self.declare_parameter("obstacle_topic", "/obstacle_detected")
        self.declare_parameter(
            "selected_path_topic", "/lane_planning/selected_path"
        )
        self.declare_parameter(
            "current_lane_topic", "/lane_planning/current_lane"
        )
        self.declare_parameter("path_state_topic", "/lane_planning/path_state")
        self.declare_parameter(
            "behavior_state_topic", "/lane_planning/behavior_state"
        )

        # Behavior parameters
        # Must be SHORT relative to the Pure Pursuit lookahead (0.8 m),
        # otherwise the blend is ~0 at the lookahead point and the car never
        # steers toward the new lane.
        self.declare_parameter("lane_change_length_m", 1.2)
        self.declare_parameter("obstacle_confirm_samples", 3)
        self.declare_parameter("lane_change_timeout_s", 8.0)
        self.declare_parameter("lane_change_cooldown_s", 3.0)
        self.declare_parameter("completion_lateral_tolerance_m", 0.25)
        self.declare_parameter("completion_max_forward_m", 2.0)
        self.declare_parameter("obstacle_timeout_s", 0.6)
        # Stop (EMERGENCY_STOP) when the followed lane's path has been missing for this long, in
        # seconds. The stop is latched: the car stays stopped until the node is restarted, so it
        # cannot drive off when it is picked up and set down on tape. 0 = off: hold the steering.
        self.declare_parameter("lost_lane_stop_s", 0.0)
        # Virtual adjacent lane: a narrow camera sees only the lane the car is
        # in. The other lane (parallel, lane_width_m away) is then built by
        # shifting the visible lane sideways. Visible lane paths are assigned
        # to the physical LEFT/RIGHT lane by continuity, starting from
        # initial_lane. False = use only the lanes perception reports.
        self.declare_parameter("virtual_adjacent_lane", False)
        self.declare_parameter("lane_width_m", 0.40)
        self.declare_parameter("initial_lane", "RIGHT")
        self.declare_parameter("virtual_lane_reference_x_m", 0.6)
        # With virtual lanes: how long a lane change may continue on its last
        # path while the target lane is hidden (car straddling the centre tape
        # beside the box). <= 0: use lost_lane_stop_s.
        self.declare_parameter("lane_change_hold_s", 0.0)
        # Lane changes allowed in one run (0 = unlimited). After the last one,
        # an obstacle stops the car (EMERGENCY_STOP, resumes when clear)
        # instead of starting another lane change. Task 2: 2.
        self.declare_parameter("max_lane_changes", 0)
        # After a lane change starts, ignore the obstacle signal until it has
        # cleared once, so the box that caused the change (still seen while
        # passing it) is not taken for a new obstacle. False = off.
        self.declare_parameter("obstacle_rearm_after_change", False)
        self.declare_parameter("publish_rate_hz", 10.0)
        self.declare_parameter("minimum_path_poses", 3)
        self.declare_parameter("expected_frame", "base_link")
        self.declare_parameter("initialization_distance_margin_m", 0.10)
        self.declare_parameter("initialization_stable_samples", 5)
        self.declare_parameter("lane_classification_stable_samples", 3)

        get = lambda name: self.get_parameter(name).value

        self.left_path_topic = str(get("left_path_topic"))
        self.right_path_topic = str(get("right_path_topic"))
        self.obstacle_topic = str(get("obstacle_topic"))

        self.selected_path_topic = str(get("selected_path_topic"))
        self.current_lane_topic = str(get("current_lane_topic"))
        self.path_state_topic = str(get("path_state_topic"))
        self.behavior_state_topic = str(get("behavior_state_topic"))

        self.lane_change_length = max(
            float(get("lane_change_length_m")), 0.1
        )
        self.completion_lateral_tolerance = float(
            get("completion_lateral_tolerance_m")
        )
        self.completion_max_forward = float(
            get("completion_max_forward_m")
        )
        self.obstacle_timeout = float(get("obstacle_timeout_s"))
        self.lost_lane_stop = float(get("lost_lane_stop_s"))
        self.lane_lost_since: Optional[float] = None
        self.lost_lane_latched = False
        self.virtual_lanes = bool(get("virtual_adjacent_lane"))
        self.lane_width = float(get("lane_width_m"))
        self.initial_lane = str(get("initial_lane")).upper()
        self.virtual_ref_x = float(get("virtual_lane_reference_x_m"))
        self.lane_change_hold = float(get("lane_change_hold_s"))
        self.max_lane_changes = int(get("max_lane_changes"))
        self.lane_changes_done = 0
        self.obstacle_rearm = bool(get("obstacle_rearm_after_change"))
        self.obstacle_needs_clear = False
        # False after a lane change until the car is really inside the new lane.
        self.follow_settled = True
        self.virtual_done = None              # inputs already used by apply_virtual_lanes
        self.raw_left_path: Optional[Path] = None
        self.raw_right_path: Optional[Path] = None
        self.lane_y = {"LEFT": None, "RIGHT": None}   # lane centre y at ref x
        # Last valid lane-change path: with virtual lanes it is held for up to
        # lost_lane_stop_s when the target lane is briefly hidden (the box
        # covers the tapes); pure_pursuit's motion compensation moves it.
        self.last_change_path: Optional[Path] = None
        self.last_change_time = 0.0
        self.obstacle_confirm_samples = max(
            1, int(get("obstacle_confirm_samples"))
        )
        self.lane_change_timeout = float(get("lane_change_timeout_s"))
        self.lane_change_cooldown = float(get("lane_change_cooldown_s"))
        self.obstacle_count = 0
        self.lane_change_start_time: Optional[float] = None
        self.last_lane_change_end_time: Optional[float] = None
        self.minimum_path_poses = max(2, int(get("minimum_path_poses")))
        self.expected_frame = str(get("expected_frame"))
        self.initialization_distance_margin = float(
            get("initialization_distance_margin_m")
        )
        self.initialization_stable_samples = max(
            1, int(get("initialization_stable_samples"))
        )
        self.lane_classification_stable_samples = max(
            1, int(get("lane_classification_stable_samples"))
        )

        # Latest input data
        self.left_path: Optional[Path] = None
        self.right_path: Optional[Path] = None
        self.obstacle_detected = False
        self.last_obstacle_time: Optional[float] = None

        # State machine data
        self.state = self.INITIALIZING
        self.current_lane = "UNKNOWN"
        self.state_before_emergency = self.INITIALIZING

        # Stable initial-lane classification
        self.initialization_candidate: Optional[str] = None
        self.initialization_candidate_count = 0

        # Continuous, path-based current-lane classification (independent
        # of the behavior state machine).
        self.lane_candidate: Optional[str] = None
        self.lane_candidate_count = 0

        # Subscribers
        self.left_sub = self.create_subscription(
            Path,
            self.left_path_topic,
            self.left_path_callback,
            10,
        )
        self.right_sub = self.create_subscription(
            Path,
            self.right_path_topic,
            self.right_path_callback,
            10,
        )
        self.obstacle_sub = self.create_subscription(
            Bool,
            self.obstacle_topic,
            self.obstacle_callback,
            10,
        )

        # Publishers
        self.selected_path_pub = self.create_publisher(
            Path, self.selected_path_topic, 10
        )
        self.current_lane_pub = self.create_publisher(
            String, self.current_lane_topic, 10
        )
        self.path_state_pub = self.create_publisher(
            String, self.path_state_topic, 10
        )
        # This publisher was missing in the previous version even though
        # update() publishes behavior_state_msg on it.
        self.behavior_state_pub = self.create_publisher(
            String, self.behavior_state_topic, 10
        )

        rate = max(float(get("publish_rate_hz")), 1.0)
        self.timer = self.create_timer(1.0 / rate, self.update)

        self.get_logger().info(
            "Bidirectional Lane Manager initialized. "
            "It will identify the initial lane from the incoming paths."
        )
        self.get_logger().info(
            f"Listening to {self.left_path_topic}, "
            f"{self.right_path_topic}, and {self.obstacle_topic}."
        )

    # ------------------------------------------------------------------
    # Input callbacks and validation
    # ------------------------------------------------------------------

    def left_path_callback(self, msg: Path):
        self.raw_left_path = msg
        if not self.virtual_lanes:
            self.left_path = msg

    def right_path_callback(self, msg: Path):
        self.raw_right_path = msg
        if not self.virtual_lanes:
            self.right_path = msg

    # ------------------------------------------------------------------
    # Virtual adjacent lane
    # ------------------------------------------------------------------

    def path_y_at(self, path: Path, x: float) -> Optional[float]:
        points = self.sorted_points(path)
        if len(points) < 2:
            return None
        return self.interpolate_yz(points, x)[0]

    def shifted_path(self, path: Path, offset: float) -> Path:
        """Copy of a path moved sideways by offset (+ = left) along its normal."""
        points = self.sorted_points(path)
        output = Path()
        output.header = copy.deepcopy(path.header)
        for i, (x, y, z) in enumerate(points):
            j0, j1 = max(i - 1, 0), min(i + 1, len(points) - 1)
            heading = math.atan2(points[j1][1] - points[j0][1],
                                 points[j1][0] - points[j0][0])
            pose = PoseStamped()
            pose.header = output.header
            pose.pose.position.x = x - offset * math.sin(heading)
            pose.pose.position.y = y + offset * math.cos(heading)
            pose.pose.position.z = z
            pose.pose.orientation = quaternion_from_yaw(heading)
            output.poses.append(pose)
        return output

    def assign_by_continuity(self, visible, lanes):
        """Match visible lanes to the nearest previous lane position; a lane
        far (> half a lane width) from both is ignored for this frame."""
        for y, path in visible:
            side = min(("LEFT", "RIGHT"),
                       key=lambda k: abs(y - self.lane_y[k]))
            if abs(y - self.lane_y[side]) > 0.5 * self.lane_width:
                continue
            if lanes[side] is None:
                lanes[side] = path

    def apply_virtual_lanes(self):
        """Set self.left_path/right_path from the visible lane(s)."""
        # Paths arrive ~10 times a second, update() runs faster: nothing new,
        # nothing to do (lane_y and both paths are still right).
        done = self.virtual_done
        if (done is not None and done[0] is self.raw_left_path
                and done[1] is self.raw_right_path and done[2] == self.state):
            return
        self.virtual_done = (self.raw_left_path, self.raw_right_path, self.state)
        visible = []
        for path in (self.raw_left_path, self.raw_right_path):
            if self.path_valid(path):
                y = self.path_y_at(path, self.virtual_ref_x)
                if y is not None:
                    visible.append((y, path))

        lanes = {"LEFT": None, "RIGHT": None}
        if visible:
            if self.lane_y["LEFT"] is None or self.state == self.INITIALIZING:
                # Start: the car is in initial_lane. If both lanes are visible,
                # that is the right-most (RIGHT) or left-most (LEFT) one, even
                # when the car does not sit centred in it. Until the start lane
                # is settled every picture is judged afresh: remembering a bad
                # first picture (camera still adapting) blocked the right lane
                # for good or started the car in the wrong one.
                pick = min if self.initial_lane == "RIGHT" else max
                y, path = pick(visible, key=lambda item: item[0])
                lanes[self.initial_lane] = path
            elif (self.state in (self.FOLLOW_LEFT, self.FOLLOW_RIGHT)
                    and self.follow_settled):
                # Following: the lane the car is in is the followed lane. A
                # second visible lane counts only on the correct side, about
                # one lane width away. This cannot put a lane off the track.
                followed = "LEFT" if self.state == self.FOLLOW_LEFT else "RIGHT"
                other = "RIGHT" if followed == "LEFT" else "LEFT"
                y0, path0 = min(visible, key=lambda item: abs(item[0]))
                # Only when clearly inside one lane (<= 15 cm of its centre for a
                # 40 cm lane); straddling the centre tape uses continuity.
                if abs(y0) <= 0.375 * self.lane_width:
                    lanes[followed] = path0
                    sign = 1.0 if other == "LEFT" else -1.0
                    for y, path in visible:
                        if path is path0:
                            continue
                        if abs((y - y0) - sign * self.lane_width) <= 0.5 * self.lane_width:
                            lanes[other] = path
                else:
                    self.assign_by_continuity(visible, lanes)
            else:
                self.assign_by_continuity(visible, lanes)
            if lanes["LEFT"] is None and lanes["RIGHT"] is not None:
                lanes["LEFT"] = self.shifted_path(lanes["RIGHT"], self.lane_width)
            elif lanes["RIGHT"] is None and lanes["LEFT"] is not None:
                lanes["RIGHT"] = self.shifted_path(lanes["LEFT"], -self.lane_width)
            # A lane change is declared finished while the car is still half-way,
            # with the OLD lane nearest to it. "The lane under the car is the
            # followed one" holds only once the car is inside the new lane.
            if self.state in (self.FOLLOW_LEFT, self.FOLLOW_RIGHT):
                target = lanes["LEFT" if self.state == self.FOLLOW_LEFT else "RIGHT"]
                here = None if target is None else self.path_y_at(target, 0.0)
                if here is not None and abs(here) <= 0.25 * self.lane_width:
                    self.follow_settled = True
            for side in ("LEFT", "RIGHT"):
                if lanes[side] is not None:
                    y = self.path_y_at(lanes[side], self.virtual_ref_x)
                    if y is not None:
                        self.lane_y[side] = y

        self.left_path = lanes["LEFT"]
        self.right_path = lanes["RIGHT"]

    def obstacle_callback(self, msg: Bool):
        self.obstacle_detected = bool(msg.data)
        self.last_obstacle_time = (
            self.get_clock().now().nanoseconds * 1e-9
        )

    def obstacle_is_fresh(self) -> bool:
        if self.last_obstacle_time is None:
            return False

        now = self.get_clock().now().nanoseconds * 1e-9
        return (now - self.last_obstacle_time) <= self.obstacle_timeout

    def finite_xy_points(
        self, path: Path
    ) -> List[Tuple[float, float]]:
        points = []
        for item in path.poses:
            x = float(item.pose.position.x)
            y = float(item.pose.position.y)
            if math.isfinite(x) and math.isfinite(y):
                points.append((x, y))
        return points

    def path_valid(self, path: Optional[Path]) -> bool:
        if path is None:
            return False
        if len(path.poses) < self.minimum_path_poses:
            return False
        if path.header.frame_id != self.expected_frame:
            return False
        return (
            len(self.finite_xy_points(path)) >= self.minimum_path_poses
        )

    # ------------------------------------------------------------------
    # Initial lane identification
    # ------------------------------------------------------------------

    @staticmethod
    def distance_to_polyline(
        points: List[Tuple[float, float]]
    ) -> float:
        """Minimum 2D distance from the vehicle origin (0, 0) to a path."""
        if not points:
            return math.inf

        if len(points) == 1:
            return math.hypot(points[0][0], points[0][1])

        min_distance_sq = math.inf

        for (x0, y0), (x1, y1) in zip(points, points[1:]):
            dx = x1 - x0
            dy = y1 - y0
            segment_length_sq = dx * dx + dy * dy

            if segment_length_sq <= 1e-12:
                t = 0.0
            else:
                t = min(
                    1.0,
                    max(
                        0.0,
                        -(x0 * dx + y0 * dy) / segment_length_sq,
                    ),
                )

            closest_x = x0 + t * dx
            closest_y = y0 + t * dy
            min_distance_sq = min(
                min_distance_sq,
                closest_x * closest_x + closest_y * closest_y,
            )

        return math.sqrt(min_distance_sq)

    def classify_initial_lane(self) -> Optional[str]:
        """Classify from both paths or follow the sole valid lane center."""
        left_valid = self.path_valid(self.left_path)
        right_valid = self.path_valid(self.right_path)

        if left_valid and not right_valid:
            return "LEFT"
        if right_valid and not left_valid:
            return "RIGHT"
        if not left_valid or not right_valid:
            return None
        if self.left_path.header.frame_id != self.right_path.header.frame_id:
            return None

        left_distance = self.distance_to_polyline(
            self.finite_xy_points(self.left_path)
        )
        right_distance = self.distance_to_polyline(
            self.finite_xy_points(self.right_path)
        )

        if abs(left_distance - right_distance) < (
            self.initialization_distance_margin
        ):
            return None

        return "LEFT" if left_distance < right_distance else "RIGHT"

    def update_initialization(self):
        candidate = self.classify_initial_lane()

        if candidate is None:
            self.initialization_candidate = None
            self.initialization_candidate_count = 0
            return

        if candidate == self.initialization_candidate:
            self.initialization_candidate_count += 1
        else:
            self.initialization_candidate = candidate
            self.initialization_candidate_count = 1

        if (
            self.initialization_candidate_count
            < self.initialization_stable_samples
        ):
            return

        if candidate == "LEFT":
            self.set_state(self.FOLLOW_LEFT)
        else:
            self.set_state(self.FOLLOW_RIGHT)

        self.get_logger().info(
            f"Initial lane identified as {candidate} after "
            f"{self.initialization_candidate_count} stable samples."
        )

    def update_current_lane_from_paths(self):
        """Continuously estimate the physical lane from the two forward paths.

        The path closest to (0, 0) in base_link is treated as the lane the
        vehicle currently occupies. This calculation does not inspect the
        behavior state (FOLLOW/CHANGE/EMERGENCY).
        """
        candidate = self.classify_initial_lane()

        if candidate is None:
            # Do not flip lanes on an ambiguous or invalid path pair.
            self.lane_candidate = None
            self.lane_candidate_count = 0
            return

        if candidate == self.lane_candidate:
            self.lane_candidate_count += 1
        else:
            self.lane_candidate = candidate
            self.lane_candidate_count = 1

        if self.lane_candidate_count >= self.lane_classification_stable_samples:
            if self.current_lane != candidate:
                previous_lane = self.current_lane
                self.current_lane = candidate
                self.get_logger().info(
                    f"Path-based current lane changed: "
                    f"{previous_lane} -> {candidate}"
                )

    # ------------------------------------------------------------------
    # Lane-change completion checks
    # ------------------------------------------------------------------

    @staticmethod
    def nearest_pose(path: Path) -> Optional[PoseStamped]:
        if not path.poses:
            return None

        return min(
            path.poses,
            key=lambda item: math.hypot(
                item.pose.position.x,
                item.pose.position.y,
            ),
        )

    def aligned_with_lane(self, path: Optional[Path]) -> bool:
        """Heuristic completion check using the target path in base_link."""
        if not self.path_valid(path):
            return False

        nearest = self.nearest_pose(path)
        if nearest is None:
            return False

        x = float(nearest.pose.position.x)
        y = float(nearest.pose.position.y)

        return (
            -0.1 <= x <= self.completion_max_forward
            and abs(y) <= self.completion_lateral_tolerance
        )

    # ------------------------------------------------------------------
    # Lane-change path generation
    # ------------------------------------------------------------------

    @staticmethod
    def sorted_points(
        path: Path,
    ) -> List[Tuple[float, float, float]]:
        points = []

        for item in path.poses:
            p = item.pose.position
            if all(math.isfinite(v) for v in (p.x, p.y, p.z)):
                points.append((float(p.x), float(p.y), float(p.z)))

        points.sort(key=lambda point: point[0])

        # Merge duplicate or almost-duplicate X coordinates.
        unique = []
        for point in points:
            if unique and abs(point[0] - unique[-1][0]) < 1e-4:
                previous = unique[-1]
                unique[-1] = (
                    previous[0],
                    0.5 * (previous[1] + point[1]),
                    0.5 * (previous[2] + point[2]),
                )
            else:
                unique.append(point)

        return unique

    @staticmethod
    def interpolate_yz(
        points: List[Tuple[float, float, float]],
        x: float,
    ) -> Tuple[float, float]:
        if x <= points[0][0]:
            return points[0][1], points[0][2]

        if x >= points[-1][0]:
            return points[-1][1], points[-1][2]

        for i in range(len(points) - 1):
            x0, y0, z0 = points[i]
            x1, y1, z1 = points[i + 1]

            if x0 <= x <= x1:
                t = (x - x0) / max(x1 - x0, 1e-9)
                y = y0 + t * (y1 - y0)
                z = z0 + t * (z1 - z0)
                return y, z

        return points[-1][1], points[-1][2]

    def make_lane_change_path(
        self,
        source_path: Optional[Path],
        target_path: Optional[Path],
    ) -> Optional[Path]:
        """Generate a smooth path from source lane to target lane.

        This function is direction-independent:
          - left -> right: source=left_path, target=right_path
          - right -> left: source=right_path, target=left_path
        """
        if not self.path_valid(source_path):
            return None
        if not self.path_valid(target_path):
            return None
        if source_path.header.frame_id != target_path.header.frame_id:
            return None

        source = self.sorted_points(source_path)
        target = self.sorted_points(target_path)

        if len(source) < 2 or len(target) < 2:
            return None

        # Anchor the blend at the vehicle (x = 0), not at the first visible
        # path point. Otherwise the lateral shift is ~0 at the Pure Pursuit
        # lookahead distance and the car never actually moves over.
        x_start = 0.0
        x_end = min(source[-1][0], target[-1][0])

        if x_end <= x_start + 0.25:
            return None

        count = min(
            200,
            max(
                30,
                self.minimum_path_poses,
                len(source_path.poses),
                len(target_path.poses),
            ),
        )

        output = Path()
        output.header = copy.deepcopy(source_path.header)

        for i in range(count):
            ratio = i / float(count - 1)
            x = x_start + ratio * (x_end - x_start)

            source_y, source_z = self.interpolate_yz(source, x)
            target_y, target_z = self.interpolate_yz(target, x)

            # Quintic smoothstep gives zero lateral slope at both ends.
            s = min(
                max(
                    (x - x_start) / self.lane_change_length,
                    0.0,
                ),
                1.0,
            )
            alpha = 6.0 * s**5 - 15.0 * s**4 + 10.0 * s**3

            y = (1.0 - alpha) * source_y + alpha * target_y
            z = (1.0 - alpha) * source_z + alpha * target_z

            pose = PoseStamped()
            pose.header = output.header
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.position.z = z

            # Set orientation from the local path tangent.
            if i < count - 1:
                next_ratio = (i + 1) / float(count - 1)
                next_x = x_start + next_ratio * (x_end - x_start)

                next_source_y, _ = self.interpolate_yz(source, next_x)
                next_target_y, _ = self.interpolate_yz(target, next_x)

                next_s = min(
                    max(
                        (next_x - x_start) / self.lane_change_length,
                        0.0,
                    ),
                    1.0,
                )
                next_alpha = (
                    6.0 * next_s**5
                    - 15.0 * next_s**4
                    + 10.0 * next_s**3
                )
                next_y = (
                    (1.0 - next_alpha) * next_source_y
                    + next_alpha * next_target_y
                )
                yaw = math.atan2(next_y - y, next_x - x)
            elif output.poses:
                previous = output.poses[-1].pose.position
                yaw = math.atan2(y - previous.y, x - previous.x)
            else:
                yaw = 0.0

            pose.pose.orientation = quaternion_from_yaw(yaw)
            output.poses.append(pose)

        return output

    # ------------------------------------------------------------------
    def make_escape_path_to_lane(
        self,
        target_path: Optional[Path],
    ) -> Optional[Path]:
        """Build a valid maneuver from the vehicle's current pose to a lane.

        Used when the current-lane centerline has disappeared from perception
        but the adjacent-lane centerline is still visible. The path starts at
        the vehicle origin (0, 0) and smoothly blends toward the target lane.
        """
        if not self.path_valid(target_path):
            return None

        target = self.sorted_points(target_path)
        if len(target) < 2:
            return None

        # Generate the maneuver in the vehicle-relative base_link frame.
        x_start = 0.0
        x_end = min(
            max(target[-1][0], 0.0),
            max(self.lane_change_length, 0.5),
        )
        if x_end <= 0.25:
            return None

        count = max(30, self.minimum_path_poses)
        output = Path()
        output.header = copy.deepcopy(target_path.header)

        previous_x = None
        previous_y = None

        for i in range(count):
            ratio = i / float(count - 1)
            x = x_start + ratio * x_end
            target_y, target_z = self.interpolate_yz(target, x)

            # Quintic blend starts at the vehicle's current lateral position
            # and smoothly approaches the visible adjacent-lane centerline.
            s = min(max(x / self.lane_change_length, 0.0), 1.0)
            alpha = 6.0 * s**5 - 15.0 * s**4 + 10.0 * s**3
            y = alpha * target_y
            z = alpha * target_z

            pose = PoseStamped()
            pose.header = output.header
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.position.z = z

            if previous_x is not None:
                yaw = math.atan2(y - previous_y, x - previous_x)
            else:
                yaw = 0.0
            pose.pose.orientation = quaternion_from_yaw(yaw)
            output.poses.append(pose)

            previous_x = x
            previous_y = y

        return output
    # State management
    # ------------------------------------------------------------------

    def set_state(self, new_state: str):
        if self.state == new_state:
            return

        old_state = self.state
        self.state = new_state

        now = self.get_clock().now().nanoseconds * 1e-9
        changing = (self.CHANGE_TO_LEFT, self.CHANGE_TO_RIGHT)
        if new_state in changing:
            self.lane_change_start_time = now
            self.last_change_path = None
            self.lane_changes_done += 1
            self.follow_settled = False
            self.obstacle_needs_clear = self.obstacle_rearm
        elif old_state in changing:
            self.lane_change_start_time = None
            if new_state in (self.FOLLOW_LEFT, self.FOLLOW_RIGHT):
                self.last_lane_change_end_time = now

        # current_lane is intentionally NOT updated here. It is estimated
        # independently from the geometry of the incoming forward lane paths.

        self.get_logger().info(
            f"State changed: {old_state} -> {new_state}; "
            f"current_lane={self.current_lane}"
        )

    def enter_emergency_stop(self):
        if self.state != self.EMERGENCY_STOP:
            self.state_before_emergency = self.state
            self.set_state(self.EMERGENCY_STOP)

    def can_resume_after_emergency(self) -> bool:
        """Check that the path(s) needed by the interrupted state are valid."""
        previous = self.state_before_emergency

        if previous == self.FOLLOW_LEFT:
            return self.path_valid(self.left_path)

        if previous == self.FOLLOW_RIGHT:
            return self.path_valid(self.right_path)

        if previous == self.CHANGE_TO_RIGHT:
            return (
                self.path_valid(self.left_path)
                and self.path_valid(self.right_path)
            )

        if previous == self.CHANGE_TO_LEFT:
            return (
                self.path_valid(self.right_path)
                and self.path_valid(self.left_path)
            )

        return False

    def resume_previous_state(self):
        previous = self.state_before_emergency

        if self.can_resume_after_emergency():
            self.set_state(previous)
            self.get_logger().info(
                f"Emergency cleared; resuming {previous}."
            )

    # ------------------------------------------------------------------
    # Main state-machine update
    # ------------------------------------------------------------------

    def update(self):
        if self.virtual_lanes:
            self.apply_virtual_lanes()
        sensor_fresh = self.obstacle_is_fresh()
        raw_obstacle = self.obstacle_detected if sensor_fresh else False

        # Debounce: a single noisy sample must not start a lane change.
        if raw_obstacle:
            self.obstacle_count += 1
        else:
            self.obstacle_count = 0
        obstacle = self.obstacle_count >= self.obstacle_confirm_samples
        if self.obstacle_needs_clear:
            if not raw_obstacle:
                self.obstacle_needs_clear = False
            obstacle = False
        changes_left = (self.max_lane_changes <= 0 or
                        self.lane_changes_done < self.max_lane_changes)

        now = self.get_clock().now().nanoseconds * 1e-9
        in_cooldown = (
            self.last_lane_change_end_time is not None
            and (now - self.last_lane_change_end_time)
            < self.lane_change_cooldown
        )
        change_timed_out = (
            self.lane_change_start_time is not None
            and (now - self.lane_change_start_time)
            > self.lane_change_timeout
        )

        left_ok = self.path_valid(self.left_path)
        right_ok = self.path_valid(self.right_path)

        # How long has the lane being followed been missing?
        followed_ok = {
            self.FOLLOW_LEFT: left_ok, self.FOLLOW_RIGHT: right_ok,
        }.get(self.state, True)
        if followed_ok:
            self.lane_lost_since = None
        elif self.lane_lost_since is None:
            self.lane_lost_since = now
        hold_limit = (self.lane_change_hold if self.lane_change_hold > 0.0
                      else self.lost_lane_stop)
        change_hold_ok = (
            self.virtual_lanes
            and hold_limit > 0.0
            and self.last_change_path is not None
            and now - self.last_change_time <= hold_limit
        )
        lane_lost_too_long = (
            self.lost_lane_stop > 0.0
            and self.lane_lost_since is not None
            and now - self.lane_lost_since > self.lost_lane_stop
        )

        # Update the physical lane estimate independently of the behavior
        # state. It is derived continuously from the forward lane paths.
        self.update_current_lane_from_paths()

        # Initialize the behavior state once the path geometry is stable.
        if self.state == self.INITIALIZING:
            self.update_initialization()

        # A stale/uninitialized obstacle signal is a sensor fault. Do not
        # interpret missing data as a clear road or initiate a lane change.
        if self.state != self.INITIALIZING and not sensor_fresh:
            self.enter_emergency_stop()

        elif self.state == self.EMERGENCY_STOP:
            # Recover only after fresh sensor data says the road is clear,
            # and never after a lost-lane stop (latched).
            if sensor_fresh and not obstacle and not self.lost_lane_latched:
                self.resume_previous_state()

        elif self.state == self.FOLLOW_LEFT:
            if obstacle and not changes_left:
                self.get_logger().error(
                    "Obstacle after the last allowed lane change "
                    f"({self.max_lane_changes}). Stopping until it clears."
                )
                self.enter_emergency_stop()
            elif obstacle and right_ok and not in_cooldown:
                self.get_logger().warn(
                    "Obstacle detected while following LEFT lane. "
                    "Starting lane change LEFT -> RIGHT."
                )
                self.set_state(self.CHANGE_TO_RIGHT)
            elif obstacle and not right_ok and not in_cooldown:
                self.get_logger().error(
                    "Obstacle in LEFT lane and RIGHT target path is invalid. "
                    "Stopping."
                )
                self.enter_emergency_stop()
            elif not left_ok and lane_lost_too_long:
                self.get_logger().error(
                    "LEFT lane path missing for more than "
                    f"{self.lost_lane_stop:.1f} s. Stopping until restart."
                )
                self.lost_lane_latched = True
                self.enter_emergency_stop()
            elif not left_ok:
                self.get_logger().warning(
                    "LEFT lane path temporarily unavailable; holding the "
                    "last steering command while perception recovers."
                )

        elif self.state == self.CHANGE_TO_RIGHT:
            # The source-lane path may disappear once the vehicle approaches
            # the obstacle. Continue if the destination path remains valid.
            if not right_ok and not change_hold_ok:
                self.get_logger().error(
                    "RIGHT destination path became invalid during "
                    "LEFT -> RIGHT change."
                )
                self.enter_emergency_stop()
            elif not right_ok:
                self.get_logger().warning(
                    "RIGHT destination path hidden; holding the last "
                    "lane-change path.",
                    throttle_duration_sec=0.5,
                )
            elif (
                self.aligned_with_lane(self.right_path)
                or self.current_lane == "RIGHT"
                or change_timed_out
            ):
                self.get_logger().info(
                    "Completing LEFT -> RIGHT change "
                    f"(timeout={change_timed_out})."
                )
                self.set_state(self.FOLLOW_RIGHT)

        elif self.state == self.FOLLOW_RIGHT:
            # Give obstacle avoidance priority over loss of the current-lane
            # path. If the left lane is visible, start moving toward it even
            # when perception has lost the right-lane centerline.
            if obstacle and not changes_left:
                self.get_logger().error(
                    "Obstacle after the last allowed lane change "
                    f"({self.max_lane_changes}). Stopping until it clears."
                )
                self.enter_emergency_stop()
            elif obstacle and left_ok and not in_cooldown:
                self.get_logger().warn(
                    "Obstacle detected in RIGHT lane. Starting "
                    "RIGHT -> LEFT using the available LEFT path."
                )
                self.set_state(self.CHANGE_TO_LEFT)
            elif obstacle and not left_ok and not in_cooldown:
                self.get_logger().error(
                    "Obstacle in RIGHT lane and LEFT target path is invalid. "
                    "Stopping."
                )
                self.enter_emergency_stop()
            elif not right_ok and lane_lost_too_long:
                self.get_logger().error(
                    "RIGHT lane path missing for more than "
                    f"{self.lost_lane_stop:.1f} s. Stopping until restart."
                )
                self.lost_lane_latched = True
                self.enter_emergency_stop()
            elif not right_ok:
                self.get_logger().warning(
                    "RIGHT lane path temporarily unavailable; holding the "
                    "last steering command while perception recovers."
                )

        elif self.state == self.CHANGE_TO_LEFT:
            # The right/source path is allowed to be missing: the visible
            # left/destination path is sufficient to construct an escape path.
            if not left_ok and not change_hold_ok:
                self.get_logger().error(
                    "LEFT destination path became invalid during "
                    "RIGHT -> LEFT change."
                )
                self.enter_emergency_stop()
            elif not left_ok:
                self.get_logger().warning(
                    "LEFT destination path hidden; holding the last "
                    "lane-change path.",
                    throttle_duration_sec=0.5,
                )
            elif (
                self.aligned_with_lane(self.left_path)
                or self.current_lane == "LEFT"
                or change_timed_out
            ):
                self.get_logger().info(
                    "Completing RIGHT -> LEFT change "
                    f"(timeout={change_timed_out})."
                )
                self.set_state(self.FOLLOW_LEFT)

        # Select the path appropriate to the current behavior state.
        selected: Optional[Path] = None

        if self.state == self.FOLLOW_LEFT and left_ok:
            selected = self.left_path

        elif self.state == self.CHANGE_TO_RIGHT:
            selected = self.make_lane_change_path(
                self.left_path,
                self.right_path,
            )
            # Never send an empty path solely because interpolation failed.
            # Fall back to the destination lane centerline so Pure Pursuit
            # still receives a valid target path.
            if not self.path_valid(selected):
                self.get_logger().warn(
                    "LEFT->RIGHT transition path unavailable; generating "
                    "a maneuver from the vehicle origin to the RIGHT path."
                )
                selected = self.make_escape_path_to_lane(
                    self.right_path if right_ok else None
                )
                if not self.path_valid(selected):
                    selected = self.right_path if right_ok else None

        elif self.state == self.FOLLOW_RIGHT and right_ok:
            selected = self.right_path

        elif self.state == self.CHANGE_TO_LEFT:
            selected = self.make_lane_change_path(
                self.right_path,
                self.left_path,
            )
            # Keep the control input populated during a lane switch.
            if not self.path_valid(selected):
                self.get_logger().warn(
                    "RIGHT->LEFT transition path unavailable; generating "
                    "a maneuver from the vehicle origin to the LEFT path."
                )
                selected = self.make_escape_path_to_lane(
                    self.left_path if left_ok else None
                )
                if not self.path_valid(selected):
                    selected = self.left_path if left_ok else None

        if self.state in (self.CHANGE_TO_LEFT, self.CHANGE_TO_RIGHT):
            if self.path_valid(selected):
                self.last_change_path = selected
                self.last_change_time = now
            elif change_hold_ok:
                selected = self.last_change_path

        # Empty path is the stop request used by the existing architecture.
        if selected is None:
            selected = Path()

            if self.left_path is not None:
                selected.header = copy.deepcopy(self.left_path.header)
            elif self.right_path is not None:
                selected.header = copy.deepcopy(self.right_path.header)

        self.selected_path_pub.publish(selected)

        lane_msg = String()
        lane_msg.data = self.current_lane
        self.current_lane_pub.publish(lane_msg)

        path_state_msg = String()
        path_state_msg.data = (
            "VALID" if self.path_valid(selected) else "INVALID"
        )
        self.path_state_pub.publish(path_state_msg)

        behavior_state_msg = String()
        behavior_state_msg.data = self.state
        self.behavior_state_pub.publish(behavior_state_msg)


def main(args=None):
    rclpy.init(args=args)
    node = LaneManager()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()