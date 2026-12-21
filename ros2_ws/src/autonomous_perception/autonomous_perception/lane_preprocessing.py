#!/usr/bin/env python3

import time

import cv2
import numpy as np

import rclpy

from rclpy.node import Node
from cv_bridge import CvBridge

from sensor_msgs.msg import Image
from std_msgs.msg import Float32MultiArray


class LanePreprocessing(Node):

    def __init__(self):
        super().__init__('lane_preprocessing')

        # =================================================
        # ROS 2 INITIALIZATION
        # =================================================

        self.bridge = CvBridge()

        self.declare_parameter('image_topic', '/camera/image_raw')
        self.declare_parameter('binary_mask_topic', '/lane_perception/binary_mask')
        self.declare_parameter('debug_image_topic', '/lane_perception/debug_image')
        self.declare_parameter('boundaries_topic', '/lane_perception/boundaries')
        self.image_topic = str(self.get_parameter('image_topic').value)
        # Pictures waiting for detection. With 10, a short overload (start-up) fills the queue and it never
        # empties again when detection just keeps up with the camera: every lane is then based on a picture
        # 10 frames old (0.6 s measured on the car, which wove more and more at 0.8 m/s). 1 = always the
        # newest picture.
        self.declare_parameter('image_queue_size', 10)
        self.image_queue_size = max(1, int(self.get_parameter('image_queue_size').value))
        # Warn when a picture is older than this before detection starts (0 = off; needs capture stamps).
        self.declare_parameter('warn_picture_age_s', 0.0)
        self.warn_picture_age = float(self.get_parameter('warn_picture_age_s').value)
        self.binary_mask_topic = str(
            self.get_parameter('binary_mask_topic').value
        )
        self.debug_image_topic = str(
            self.get_parameter('debug_image_topic').value
        )
        self.boundaries_topic = str(
            self.get_parameter('boundaries_topic').value
        )

        self.image_sub = self.create_subscription(
            Image,
            self.image_topic,
            self.image_callback,
            self.image_queue_size
        )

        self.mask_pub = self.create_publisher(
            Image,
            self.binary_mask_topic,
            10
        )

        self.debug_pub = self.create_publisher(
            Image,
            self.debug_image_topic,
            10
        )

        self.boundary_pub = self.create_publisher(
            Float32MultiArray,
            self.boundaries_topic,
            10
        )

        # =================================================
        # REGION OF INTEREST
        # =================================================

        parameter_defaults = {
            'roi_top_ratio': 0.52,
            'roi_bottom_ratio': 0.98,
            'dark_threshold': 55,
            'blur_kernel': [3, 3],
            'open_kernel': [1, 1],
            'close_kernel': [3, 3],
            'number_of_scanlines': 160,
            'min_tape_width': 1,
            'max_tape_width_ratio': 0.12,
            # Widest tape at the top of the ROI (far away); grows linearly to max_tape_width_ratio at the
            # bottom, as the width of a tape on the floor does. Rejects wide reflections far ahead.
            # Negative = off (max_tape_width_ratio everywhere).
            'max_tape_width_far_ratio': -1.0,
            'max_candidates_per_row': 80,
            'minimum_tracking_distance': 22.0,
            'max_tracking_distance_ratio': 0.045,
            'max_missed_scanlines': 85,
            'max_number_of_tracks': 120,
            'minimum_track_points': 5,
            'hough_threshold': 30,
            'hough_min_line_length': 35,
            'hough_max_line_gap': 45,
            'min_boundary_points': 5,
            'min_vertical_span': 0.05,
            'max_fit_error_ratio': 0.035,
            'minimum_confidence': 0.25,
            'min_boundary_separation_ratio': 0.008,
            'max_boundary_separation_ratio': 0.85,
            # Identity start-up: largest gap between neighbouring boundaries, as a fraction of the
            # image width, at 70 % of the ROI height. A narrow-lens camera sees a wider lane.
            'max_initial_gap_ratio': 0.70,
            # Single-tape fallback: when one boundary of a neighbouring pair (B1-B2 or B2-B3) is
            # lost, rebuild it from the visible one plus the image-space gap last measured while both
            # were seen, for at most this many seconds. 0 = off (a lost boundary stays invalid).
            'single_boundary_fallback_s': 0.0,
            # When exactly two boundaries are valid, publish them as a neighbouring pair (B1-B2),
            # ordered left to right, so path_generator always builds a lane from them. For a narrow
            # camera that sees one lane at a time; lane_manager's virtual_adjacent_lane then decides
            # which physical lane it is. False = publish the tracker's identities unchanged.
            'relabel_two_boundaries': False,
            'single_tape_max_s': 0.0,
            'initial_image_width': 640,
            'initial_image_height': 480,
            'max_identity_missed_frames': 45,
            'max_identity_match_distance_ratio': 0.20,
            'identity_reference_y_values': [0.30, 0.50, 0.70, 0.90],
            'boundary_colors_bgr': [
                255, 80, 0, 0, 200, 255, 0, 220, 0,
            ],
            'center_colors_bgr': [255, 255, 0, 255, 0, 255],
            'display_enabled': False,
            # False: skip drawing and publishing the mask / debug images (saves CPU on the
            # car's Raspberry Pi). Boundary detection and /lane_perception/boundaries are unchanged.
            'publish_debug_images': True,
            # Tape mask: 'fixed' = lightness below dark_threshold (default). 'relative' = darker than
            # the local floor by relative_dark_ratio, where the local floor is the lightness after a
            # morphological closing that erases thin dark lines. Use 'relative' on glossy or bright
            # floors, where black tape reflects light and is far brighter than dark_threshold.
            'threshold_mode': 'fixed',
            'relative_dark_ratio': 0.25,
            'relative_background_kernel': [41, 9],
            # Ratio at the top of the ROI (far away); it changes linearly to relative_dark_ratio at the
            # bottom. A thin tape fades with distance while floor speckles are strongest close to the
            # car, so one ratio cannot suit both. Negative = off (relative_dark_ratio everywhere).
            'relative_dark_ratio_far': -1.0,
            # Remove dark blobs lower than this many rows before tracking (0 = off). Tapes are long;
            # floor speckles are small, cost tracking time and can take a boundary slot.
            'min_blob_height_px': 0,
            # Parallel check (0 = off): lane lines are parallel on the floor, so they all point at one spot
            # on the horizon. Lines missing the spot most of the others share by more than this fraction of
            # the image width are dropped (reflections of lamps and doors on a glossy floor).
            # horizon_row_ratio = horizon row / image height; needs a camera with a known, fixed tilt.
            'max_vanishing_offset_ratio': 0.0,
            'horizon_row_ratio': 0.0,
        }
        for name, default in parameter_defaults.items():
            self.declare_parameter(name, default)
        get = lambda name: self.get_parameter(name).value
        self.display_enabled = bool(get('display_enabled'))
        self.publish_debug_images = bool(get('publish_debug_images'))
        self.threshold_mode = str(get('threshold_mode')).lower()
        self.relative_dark_ratio = float(get('relative_dark_ratio'))
        self.max_vanishing_offset_ratio = float(get('max_vanishing_offset_ratio'))
        self.horizon_row_ratio = float(get('horizon_row_ratio'))
        self.min_blob_height_px = int(get('min_blob_height_px'))
        self.relative_dark_ratio_far = float(get('relative_dark_ratio_far'))
        self.relative_background_kernel = tuple(int(v) for v in get('relative_background_kernel'))

        self.roi_top_ratio = float(get('roi_top_ratio'))
        self.roi_bottom_ratio = float(get('roi_bottom_ratio'))

        # =================================================
        # SEGMENTATION PARAMETERS
        # =================================================

        self.dark_threshold = int(get('dark_threshold'))

        self.blur_kernel = tuple(int(value) for value in get('blur_kernel'))

        # Do not remove thin markings.
        self.open_kernel = tuple(int(value) for value in get('open_kernel'))

        # Connect small gaps.
        self.close_kernel = tuple(int(value) for value in get('close_kernel'))

        # =================================================
        # SCANLINE PARAMETERS
        # =================================================

        self.number_of_scanlines = int(get('number_of_scanlines'))

        # Accept one-pixel-wide markings.
        self.min_tape_width = int(get('min_tape_width'))

        # Maximum candidate width.
        self.max_tape_width_ratio = float(get('max_tape_width_ratio'))
        self.max_tape_width_far_ratio = float(get('max_tape_width_far_ratio'))

        self.max_candidates_per_row = int(get('max_candidates_per_row'))

        # =================================================
        # TRACKING PARAMETERS
        # =================================================

        self.minimum_tracking_distance = float(get('minimum_tracking_distance'))

        self.max_tracking_distance_ratio = float(
            get('max_tracking_distance_ratio')
        )

        self.max_missed_scanlines = int(get('max_missed_scanlines'))

        self.max_number_of_tracks = int(get('max_number_of_tracks'))

        self.minimum_track_points = int(get('minimum_track_points'))

        # =================================================
        # HOUGH PARAMETERS
        # =================================================

        self.hough_threshold = int(get('hough_threshold'))

        self.hough_min_line_length = int(get('hough_min_line_length'))

        self.hough_max_line_gap = int(get('hough_max_line_gap'))

        # =================================================
        # FITTING PARAMETERS
        # =================================================

        self.min_boundary_points = int(get('min_boundary_points'))

        self.min_vertical_span = float(get('min_vertical_span'))

        self.max_fit_error_ratio = float(get('max_fit_error_ratio'))

        self.minimum_confidence = float(get('minimum_confidence'))

        # =================================================
        # GEOMETRIC VALIDATION
        # =================================================

        self.min_boundary_separation_ratio = float(
            get('min_boundary_separation_ratio')
        )

        self.max_initial_gap_ratio = float(get('max_initial_gap_ratio'))
        self.single_boundary_fallback_s = float(get('single_boundary_fallback_s'))
        self.relabel_two_boundaries = bool(get('relabel_two_boundaries'))
        self.single_tape_max_s = float(get('single_tape_max_s'))
        self.pair_gap = [None, None, None]    # B1-B2, B2-B3, B1-B3: smoothed coefficient difference
        self.pair_gap_time = [0.0, 0.0, 0.0]
        self.max_boundary_separation_ratio = float(
            get('max_boundary_separation_ratio')
        )

        # =================================================
        # IMAGE INFORMATION
        # =================================================

        self.current_width = int(get('initial_image_width'))
        self.current_height = int(get('initial_image_height'))

        self.frame_count = 0

        # =================================================
        # TEMPORAL STATE
        # =================================================

        self.previous_curves = [
            None,
            None,
            None
        ]

        self.previous_valid = [
            False,
            False,
            False
        ]

        # Persistent physical-boundary identity tracking.
        # These curves are retained briefly when a boundary disappears,
        # so the remaining detections do not get renumbered.
        self.identity_curves = [None, None, None]
        self.identity_missed_frames = [0, 0, 0]
        self.max_identity_missed_frames = int(
            get('max_identity_missed_frames')
        )
        self.max_identity_match_distance_ratio = float(
            get('max_identity_match_distance_ratio')
        )
        self.identity_reference_y_values = tuple(
            float(value) for value in get('identity_reference_y_values')
        )

        # =================================================
        # DISPLAY COLORS
        # =================================================

        boundary_colors = [int(value) for value in get('boundary_colors_bgr')]
        center_colors = [int(value) for value in get('center_colors_bgr')]
        if len(boundary_colors) != 9 or len(center_colors) != 6:
            raise ValueError('Color parameters must contain 9 and 6 values')
        self.colors = [
            tuple(boundary_colors[i:i + 3]) for i in range(0, 9, 3)
        ]
        self.center_colors = [
            tuple(center_colors[i:i + 3]) for i in range(0, 6, 3)
        ]

        # =================================================
        # DISPLAY WINDOWS
        # =================================================

        if self.display_enabled:
            self.create_display_windows()

        self.get_logger().info(
            'Lane perception initialized.'
        )

        self.get_logger().info(
            'Thin black tape detection enabled.'
        )

    # =====================================================
    # DISPLAY WINDOWS
    # =====================================================

    def create_display_windows(self):

        cv2.namedWindow('Original Camera', cv2.WINDOW_NORMAL)
        cv2.namedWindow('Black Tape Mask', cv2.WINDOW_NORMAL)
        cv2.namedWindow('Three Boundary Detection', cv2.WINDOW_NORMAL)
        cv2.resizeWindow('Original Camera', 800, 450)
        cv2.resizeWindow('Black Tape Mask', 640, 360)
        cv2.resizeWindow('Three Boundary Detection', 800, 450)

    # =====================================================
    # MAIN IMAGE CALLBACK
    # =====================================================

    def image_callback(self, msg):
        if self.warn_picture_age > 0.0:
            age = (
                self.get_clock().now().nanoseconds * 1e-9
                - msg.header.stamp.sec - msg.header.stamp.nanosec * 1e-9
            )
            if age > self.warn_picture_age:
                self.get_logger().warning(
                    f'Picture is {age:.2f} s old before lane detection.',
                    throttle_duration_sec=2.0
                )

        try:

            frame = self.bridge.imgmsg_to_cv2(
                msg,
                desired_encoding='bgr8'
            )

        except Exception as error:

            self.get_logger().error(
                f'Image conversion error: {error}'
            )

            return

        self.frame_count += 1

        height, width = frame.shape[:2]

        self.current_width = width
        self.current_height = height

        # -------------------------------------------------
        # 1. REGION OF INTEREST
        # -------------------------------------------------

        roi_top = int(
            height * self.roi_top_ratio
        )

        roi_bottom = int(
            height * self.roi_bottom_ratio
        )

        roi = frame[
            roi_top:roi_bottom,
            :
        ]

        # -------------------------------------------------
        # 2. BLACK TAPE SEGMENTATION
        # -------------------------------------------------

        binary, lightness = self.create_black_mask(
            roi
        )

        # -------------------------------------------------
        # 3. HOUGH LINE DETECTION
        # -------------------------------------------------

        # Hough segments are only drawn in the debug image; skip them when it is not produced.
        hough_segments = []
        if self.publish_debug_images or self.display_enabled:
            hough_segments = self.detect_hough_lines(
                binary
            )

        # -------------------------------------------------
        # 4. SCANLINE DETECTION
        # -------------------------------------------------

        scan_results = self.detect_scanline_candidates(
            binary,
            lightness
        )

        # -------------------------------------------------
        # 5. TRACK CANDIDATES
        # -------------------------------------------------

        tracks = self.track_boundaries(
            scan_results,
            binary.shape[0]
        )

        # -------------------------------------------------
        # 6. FIT BOUNDARIES
        # -------------------------------------------------

        fitted = self.fit_boundaries(
            tracks,
            binary.shape[0]
        )

        # -------------------------------------------------
        # 7. SELECT THREE BOUNDARIES
        # -------------------------------------------------

        boundaries = self.select_three_boundaries(
            fitted
        )

        # -------------------------------------------------
        # 8. GEOMETRIC VALIDATION
        # -------------------------------------------------

        boundaries = self.validate_boundaries(
            boundaries
        )

        # -------------------------------------------------
        # 9. TEMPORAL SMOOTHING
        # -------------------------------------------------

        boundaries = self.apply_temporal_smoothing(
            boundaries
        )

        # 9b. Single-tape fallback (off unless single_boundary_fallback_s > 0). relabel_pair does it
        # itself, by position; the identity-based one could add a line on top of a visible tape.
        if not self.relabel_two_boundaries:
            boundaries = self.fill_missing_boundaries(
                boundaries
            )

        # 9c. Two visible boundaries -> neighbouring pair (off by default).
        if self.relabel_two_boundaries:
            boundaries = self.relabel_pair(boundaries)

        # -------------------------------------------------
        # 10. LANE CENTERS
        # -------------------------------------------------

        lane_centers = self.calculate_lane_centers(
            boundaries
        )

        # -------------------------------------------------
        # 11. VISUALIZATION
        # -------------------------------------------------

        debug = None
        if self.publish_debug_images or self.display_enabled:
            debug = self.draw_results(
                frame,
                roi_top,
                binary,
                scan_results,
                tracks,
                hough_segments,
                boundaries,
                lane_centers
            )

        # -------------------------------------------------
        # 12. PUBLISH ROS MESSAGES
        # -------------------------------------------------

        if self.publish_debug_images:
            self.publish_mask(
                binary,
                msg
            )

            self.publish_debug_image(
                debug,
                msg
            )

        self.publish_boundary_data(
            boundaries,
            lane_centers
        )

        # -------------------------------------------------
        # 13. DISPLAY
        # -------------------------------------------------

        if self.display_enabled:
            cv2.imshow(
                'Original Camera',
                cv2.resize(frame, (800, 450))
            )
            cv2.imshow(
                'Black Tape Mask',
                cv2.resize(binary, (640, 360))
            )
            cv2.imshow(
                'Three Boundary Detection',
                cv2.resize(debug, (800, 450))
            )
            cv2.waitKey(1)

    # =====================================================
    # 1. BLACK TAPE SEGMENTATION
    # =====================================================

    def create_black_mask(self, roi):

        lab = cv2.cvtColor(
            roi,
            cv2.COLOR_BGR2LAB
        )

        lightness = lab[:, :, 0]

        blurred = cv2.GaussianBlur(
            lightness,
            self.blur_kernel,
            0
        )

        # Dark pixels become white.
        if self.threshold_mode == 'relative':
            # local floor lightness: a closing removes dark structures narrower than the kernel
            background = cv2.morphologyEx(
                blurred,
                cv2.MORPH_CLOSE,
                cv2.getStructuringElement(
                    cv2.MORPH_RECT,
                    self.relative_background_kernel
                )
            )
            near = self.relative_dark_ratio
            far = self.relative_dark_ratio_far
            keep = 1.0 - np.linspace(
                far if far >= 0.0 else near, near,
                background.shape[0], dtype=np.float32
            )[:, None]
            limit = cv2.multiply(
                background, np.repeat(keep, background.shape[1], axis=1),
                dtype=cv2.CV_32F
            )
            binary = cv2.compare(
                blurred.astype(np.float32), limit, cv2.CMP_LT
            )
        else:
            _, binary = cv2.threshold(
                blurred,
                self.dark_threshold,
                255,
                cv2.THRESH_BINARY_INV
            )

        # No morphological opening:
        # it can remove thin distant tape markings.

        # Morphological closing only.
        kernel_close = cv2.getStructuringElement(
            cv2.MORPH_RECT,
            self.close_kernel
        )

        binary = cv2.morphologyEx(
            binary,
            cv2.MORPH_CLOSE,
            kernel_close
        )

        if self.min_blob_height_px > 0:
            _, labels, stats, _ = cv2.connectedComponentsWithStats(binary)
            keep = np.where(
                stats[:, cv2.CC_STAT_HEIGHT] >= self.min_blob_height_px, 255, 0
            ).astype(np.uint8)
            keep[0] = 0                                   # label 0 is the floor
            binary = keep[labels]

        return binary, blurred

    # =====================================================
    # 2. HOUGH LINE DETECTION
    # =====================================================

    def detect_hough_lines(self, binary):

        edges = cv2.Canny(
            binary,
            50,
            150
        )

        lines = cv2.HoughLinesP(
            edges,
            rho=1,
            theta=np.pi / 180,
            threshold=self.hough_threshold,
            minLineLength=self.hough_min_line_length,
            maxLineGap=self.hough_max_line_gap
        )

        segments = []

        if lines is None:
            return segments

        for line in lines:

            x1, y1, x2, y2 = line[0]

            dy = abs(y2 - y1)

            dx = abs(x2 - x1)

            if dy < 8:
                continue

            if dx / max(dy, 1) > 5.0:
                continue

            segments.append((
                int(x1),
                int(y1),
                int(x2),
                int(y2)
            ))

        return segments

    # =====================================================
    # 3. SCANLINE CANDIDATE EXTRACTION
    # =====================================================

    # =====================================================
    # 4. GENERATE SCANLINES
    # =====================================================

    def detect_scanline_candidates(
        self,
        binary,
        lightness
    ):

        height = binary.shape[0]

        scan_y_values = np.linspace(
            height - 3,
            3,
            self.number_of_scanlines
        ).astype(int)

        rows = (binary[scan_y_values] > 0).astype(np.int8)
        edges = np.diff(rows, axis=1, prepend=0, append=0)
        run_row, start = np.nonzero(edges == 1)
        _, end = np.nonzero(edges == -1)
        width = end - start

        # Widest dark run that can still be a tape, per scanline.
        ratio = np.full(len(scan_y_values), self.max_tape_width_ratio)
        if self.max_tape_width_far_ratio >= 0.0:
            ratio = self.max_tape_width_far_ratio + (
                self.max_tape_width_ratio - self.max_tape_width_far_ratio
            ) * scan_y_values / max(height - 1, 1)
        max_width = np.maximum(
            self.min_tape_width + 1,
            (self.current_width * ratio).astype(int)
        )
        ok = (width >= self.min_tape_width) & (width <= max_width[run_row])
        run_row, start, end, width = run_row[ok], start[ok], end[ok], width[ok]

        total = np.zeros((len(scan_y_values), binary.shape[1] + 1))
        np.cumsum(lightness[scan_y_values], axis=1, out=total[:, 1:])
        light = (total[run_row, end] - total[run_row, start]) / np.maximum(width, 1)

        results = [{'y': int(y), 'candidates': []} for y in scan_y_values]
        for r, x, w, l in zip(
            run_row.tolist(), ((start + end) / 2.0).tolist(),
            width.tolist(), light.tolist()
        ):
            results[r]['candidates'].append(
                {'x': x, 'width': float(w), 'lightness': l}
            )
        # Darkest (and thinnest) first; the rest is dropped.
        for result in results:
            result['candidates'].sort(
                key=lambda item: item['lightness'] + 0.10 * item['width']
            )
            del result['candidates'][self.max_candidates_per_row:]

        return results

    # =====================================================
    # 5. PREDICT TRACK POSITION
    # =====================================================

    def predict_next_x(self, track, y):

        if len(track) == 0:
            return None

        last_y, last_x, _ = track[-1]

        if len(track) < 2:
            return last_x

        previous_y, previous_x, _ = track[-2]

        dy = last_y - previous_y

        if abs(dy) < 1:
            return last_x

        slope = (
            last_x - previous_x
        ) / dy

        slope = max(-5.0, min(5.0, float(slope)))

        return (
            last_x +
            slope * (y - last_y)
        )

    # =====================================================
    # 6. INDEPENDENT TRACKING
    # =====================================================

    def track_boundaries(
        self,
        scan_results,
        roi_height
    ):

        tracks = []
        finished_tracks = []

        for result in scan_results:

            y = result['y']

            candidates = result['candidates']

            predictions = []

            for track in tracks:

                prediction = self.predict_next_x(
                    track['points'],
                    y
                )

                predictions.append(prediction)

            possible_matches = []

            for track_index, track in enumerate(tracks):

                prediction = predictions[track_index]

                if prediction is None:
                    continue

                last_y = track['points'][-1][0]

                vertical_gap = abs(
                    last_y - y
                )

                max_distance = max(
                    self.minimum_tracking_distance,
                    self.current_width *
                    self.max_tracking_distance_ratio *
                    (
                        1.0 +
                        vertical_gap /
                        max(roi_height, 1)
                    )
                )

                for candidate_index, candidate in enumerate(candidates):

                    distance = abs(
                        candidate['x'] - prediction
                    )

                    if distance <= max_distance:

                        possible_matches.append((
                            distance,
                            track_index,
                            candidate_index
                        ))

            possible_matches.sort(
                key=lambda item: item[0]
            )

            used_tracks = set()

            used_candidates = set()

            for distance, track_index, candidate_index in possible_matches:

                if track_index in used_tracks:
                    continue

                if candidate_index in used_candidates:
                    continue

                candidate = candidates[candidate_index]

                tracks[track_index]['points'].append((
                    y,
                    candidate['x'],
                    candidate['width']
                ))

                tracks[track_index]['missed'] = 0

                used_tracks.add(track_index)

                used_candidates.add(candidate_index)

            # Update missed scanline counters.

            for track_index, track in enumerate(tracks):

                if track_index not in used_tracks:

                    track['missed'] += 1

            # Start new tracks for unmatched candidates.

            for candidate_index, candidate in enumerate(candidates):

                if candidate_index in used_candidates:
                    continue

                if len(tracks) >= self.max_number_of_tracks:
                    break

                tracks.append({

                    'points': [(
                        y,
                        candidate['x'],
                        candidate['width']
                    )],

                    'missed': 0

                })

            # Remove tracks that have been missing
            # for too many scanlines.

            # Tracks that ended are NOT discarded: a tape line that simply
            # goes out of sight (top of the ROI or the image edge) is a
            # finished, valid track. Only the active list stops growing.
            still_active = []

            for track in tracks:

                if track['missed'] <= self.max_missed_scanlines:
                    still_active.append(track)
                else:
                    finished_tracks.append(track)

            tracks = still_active

        # Return finished tracks together with those still active at the
        # last scanline. fit_boundaries() rejects short/noisy ones.
        return finished_tracks + tracks

    # =====================================================
    # 7. ROBUST POLYNOMIAL FIT
    # =====================================================

    def robust_polynomial_fit(
        self,
        ys,
        xs,
        roi_height
    ):

        if len(xs) < self.min_boundary_points:
            return None

        yn = ys / max(
            roi_height - 1,
            1
        )

        try:

            coefficients = np.polyfit(
                yn,
                xs,
                2
            )

        except (ValueError, np.linalg.LinAlgError):

            return None

        inliers = np.ones(
            len(xs),
            dtype=bool
        )

        for _ in range(4):

            predicted = np.polyval(
                coefficients,
                yn
            )

            residuals = np.abs(
                xs - predicted
            )

            median_residual = np.median(
                residuals[inliers]
            )

            mad = np.median(
                np.abs(
                    residuals[inliers] -
                    median_residual
                )
            )

            threshold = max(
                4.0,
                median_residual +
                3.0 * 1.4826 * mad
            )

            new_inliers = (
                residuals <= threshold
            )

            if np.sum(new_inliers) < self.min_boundary_points:
                break

            inliers = new_inliers

            coefficients = np.polyfit(
                yn[inliers],
                xs[inliers],
                2
            )

        predicted = np.polyval(
            coefficients,
            yn[inliers]
        )

        residual = np.sqrt(
            np.mean(
                (xs[inliers] - predicted) ** 2
            )
        )

        return {

            'coefficients': coefficients,

            'inliers': inliers,

            'residual': float(residual),

            'ys': ys[inliers],

            'xs': xs[inliers]

        }

    # =====================================================
    # 8. FIT ALL TRACKS
    # =====================================================

    def fit_boundaries(
        self,
        tracks,
        roi_height
    ):

        fitted = []

        for track in tracks:

            points = np.array(
                track['points'],
                dtype=np.float32
            )

            if len(points) < self.minimum_track_points:
                continue

            ys = points[:, 0]

            xs = points[:, 1]

            widths = points[:, 2]

            vertical_span = (
                np.max(ys) -
                np.min(ys)
            ) / max(
                roi_height - 1,
                1
            )

            if vertical_span < self.min_vertical_span:
                continue

            fit = self.robust_polynomial_fit(
                ys,
                xs,
                roi_height
            )

            if fit is None:
                continue

            coefficients = fit['coefficients']

            inlier_count = int(
                np.sum(fit['inliers'])
            )

            residual = fit['residual']

            point_score = min(
                1.0,
                inlier_count / 20.0
            )

            span_score = min(
                1.0,
                vertical_span / 0.60
            )

            fit_score = np.exp(
                -residual /
                max(
                    self.current_width * 0.01,
                    1.0
                )
            )

            confidence = (
                0.30 * point_score +
                0.35 * span_score +
                0.35 * fit_score
            )

            valid = (

                inlier_count >= self.min_boundary_points

                and residual <= (
                    self.current_width *
                    self.max_fit_error_ratio
                )

                and confidence >= self.minimum_confidence

            )

            if not valid:
                continue

            fitted.append({

                'coefficients': coefficients,

                'confidence': float(confidence),

                'valid': True,

                'points': track['points'],

                'inlier_count': inlier_count,

                'residual': float(residual),

                'vertical_span': float(vertical_span),

                'average_width': float(
                    np.mean(widths)
                ),

                'observed_y_min': float(
                    np.min(fit['ys']) /
                    max(roi_height - 1, 1)
                ),

                'observed_y_max': float(
                    np.max(fit['ys']) /
                    max(roi_height - 1, 1)
                )

            })

        return self.keep_parallel(fitted)

    def keep_parallel(self, fitted):
        """Drop lines that do not aim at the common point on the horizon."""
        if self.max_vanishing_offset_ratio <= 0.0 or len(fitted) < 2:
            return fitted
        horizon = (
            (self.horizon_row_ratio - self.roi_top_ratio) /
            (self.roi_bottom_ratio - self.roi_top_ratio)
        )
        aim = []
        for item in fitted:
            y0, y1 = item['observed_y_min'], item['observed_y_max']
            x0, x1 = np.polyval(item['coefficients'], [y0, y1])
            aim.append(x0 + (x1 - x0) * (horizon - y0) / max(y1 - y0, 1e-3))
        aim = np.array(aim)
        weight = np.array([
            item['inlier_count'] * item['vertical_span'] for item in fitted
        ])
        limit = self.max_vanishing_offset_ratio * self.current_width
        # The spot backed by the longest, best-supported lines wins, but only if at least two lines
        # share it: with no agreement there is no telling which line is the wrong one.
        near = np.abs(aim[:, None] - aim[None, :]) <= limit
        support = (near * weight).sum(axis=1) * (near.sum(axis=1) >= 2)
        if support.max() <= 0.0:
            return fitted
        best = aim[int(np.argmax(support))]
        return [
            item for item, a in zip(fitted, aim) if abs(a - best) <= limit
        ]

    # =====================================================
    # 9. SELECT THREE BOUNDARIES
    # =====================================================

    def best_separated_pair(self, candidates, y_ref, min_gap, max_gap):
        """Best-scoring pair of candidates with a plausible gap, or None.

        Returned as [B1, B2, invalid] or [invalid, B2, B3], depending on
        which half of the image the pair is centred in.
        """
        best_pair = None
        best_score = -float('inf')
        for i in range(len(candidates) - 1):
            for j in range(i + 1, len(candidates)):
                pair = sorted(
                    [candidates[i], candidates[j]],
                    key=lambda item: float(np.polyval(
                        item['coefficients'], y_ref
                    ))
                )
                xs = [float(np.polyval(item['coefficients'], y_ref))
                      for item in pair]
                if not min_gap <= xs[1] - xs[0] <= max_gap:
                    continue
                score = 0.0
                for item in pair:
                    score += (0.50 * item['confidence'] +
                              0.25 * min(item['inlier_count'] / 60.0, 1.0) +
                              0.25 * min(item['vertical_span'] / 0.60, 1.0))
                if score > best_score:
                    best_score = score
                    best_pair = (pair, xs)
        if best_pair is None:
            return None
        pair, xs = best_pair
        selected = [dict(item) for item in pair]
        if sum(xs) * 0.5 < self.current_width * 0.5:
            return [selected[0], selected[1], self.invalid_boundary()]
        return [self.invalid_boundary(), selected[0], selected[1]]

    def boundary_match_cost(self, candidate, previous_coefficients):

        """Return the mean image-space distance to a previous boundary."""

        candidate_coefficients = candidate['coefficients']

        y_min = candidate.get('observed_y_min')
        y_max = candidate.get('observed_y_max')

        if y_min is None or y_max is None or y_max <= y_min:
            y_values = np.asarray(
                self.identity_reference_y_values,
                dtype=np.float64
            )
        else:
            reference_values = np.asarray(
                self.identity_reference_y_values,
                dtype=np.float64
            )
            y_values = reference_values[
                (reference_values >= y_min) &
                (reference_values <= y_max)
            ]

            # A short visible segment may not overlap the standard
            # reference positions. Use points inside its observed span.
            if len(y_values) == 0:
                y_values = np.linspace(y_min, y_max, 4)

        current_x = np.polyval(candidate_coefficients, y_values)
        previous_x = np.polyval(previous_coefficients, y_values)

        return float(np.mean(np.abs(current_x - previous_x)))

    def select_three_boundaries(self, candidates):

        """Assign detections to persistent B1/B2/B3 identities.

        On startup, identities are initialized from image-left to
        image-right. Once initialized, detections are matched to the
        previous physical boundary curves. A missing boundary remains
        missing; the other boundaries are never shifted into its slot.
        """

        if len(candidates) == 0:
            return [
                self.invalid_boundary(),
                self.invalid_boundary(),
                self.invalid_boundary()
            ]

        # With two detections, assign the pair as one visible lane's
        # boundaries. With three or more, initialize all three identities
        # from a well-separated triple to avoid confusing an outer boundary
        # with the middle boundary.
        identities_initialized = any(
            curve is not None for curve in self.identity_curves
        )

        if not identities_initialized:
            y_ref = 0.70
            min_gap = self.current_width * 0.025
            max_gap = self.current_width * self.max_initial_gap_ratio

            if len(candidates) < 3:
                if len(candidates) == 2:
                    pair = sorted(
                        candidates,
                        key=lambda item: float(np.polyval(
                            item['coefficients'], y_ref
                        ))
                    )
                    pair_x = [
                        float(np.polyval(item['coefficients'], y_ref))
                        for item in pair
                    ]
                    gap = pair_x[1] - pair_x[0]

                    if min_gap <= gap <= max_gap:
                        selected_pair = [dict(item) for item in pair]
                        if sum(pair_x) * 0.5 < self.current_width * 0.5:
                            return [
                                selected_pair[0],
                                selected_pair[1],
                                self.invalid_boundary()
                            ]
                        return [
                            self.invalid_boundary(),
                            selected_pair[0],
                            selected_pair[1]
                        ]

                return [
                    self.invalid_boundary(),
                    self.invalid_boundary(),
                    self.invalid_boundary()
                ]

            # Score tracks using confidence, observed vertical coverage and
            # inlier count. Search all triples and prefer three separated,
            # consistently ordered markings rather than simply taking the
            # first three candidates returned by the tracker.
            best_triple = None
            best_score = -float('inf')

            for i in range(len(candidates) - 2):
                for j in range(i + 1, len(candidates) - 1):
                    for k in range(j + 1, len(candidates)):
                        triple = [candidates[i], candidates[j], candidates[k]]
                        triple.sort(key=lambda item: float(np.polyval(
                            item['coefficients'], y_ref
                        )))
                        xs = [float(np.polyval(item['coefficients'], y_ref))
                              for item in triple]
                        gaps = [xs[1] - xs[0], xs[2] - xs[1]]

                        if any(gap < min_gap or gap > max_gap for gap in gaps):
                            continue

                        # Favor comparable adjacent lane widths, but do not
                        # require perfect perspective symmetry.
                        gap_balance = abs(np.log(max(gaps[0], 1.0) /
                                                 max(gaps[1], 1.0)))
                        quality = 0.0
                        for item in triple:
                            point_quality = min(item['inlier_count'] / 60.0, 1.0)
                            span_quality = min(item['vertical_span'] / 0.60, 1.0)
                            quality += (0.50 * item['confidence'] +
                                        0.25 * point_quality +
                                        0.25 * span_quality)
                        score = quality - 0.20 * gap_balance

                        if score > best_score:
                            best_score = score
                            best_triple = triple

            if best_triple is None:
                # No well-separated triple (for example the single-lane
                # track plus a stray mark): fall back to the best pair, as
                # in the two-candidate case above.
                pair = self.best_separated_pair(
                    candidates, y_ref, min_gap, max_gap
                )
                if pair is not None:
                    return pair
                self.get_logger().warning(
                    f'Identity initialization waiting for 3 separated '
                    f'boundaries; currently {len(candidates)} fitted tracks.'
                )
                return [
                    self.invalid_boundary(),
                    self.invalid_boundary(),
                    self.invalid_boundary()
                ]

            selected = [dict(item) for item in best_triple]
            selected.sort(key=lambda item: float(np.polyval(
                item['coefficients'], y_ref
            )))
            return selected

        # Build candidate-to-identity costs. A candidate can only match
        # an identity whose previous curve is still being retained.
        valid_identity_slots = [
            index for index, curve in enumerate(self.identity_curves)
            if (
                curve is not None and
                self.identity_missed_frames[index] <=
                self.max_identity_missed_frames
            )
        ]

        max_match_distance = (
            self.current_width *
            self.max_identity_match_distance_ratio
        )

        costs = {}
        for slot in valid_identity_slots:
            for candidate_index, candidate in enumerate(candidates):
                cost = self.boundary_match_cost(
                    candidate,
                    self.identity_curves[slot]
                )
                if cost <= max_match_distance:
                    costs[(slot, candidate_index)] = cost

        # Find the assignment with the most matches, then the lowest
        # total geometric cost. There are only three identity slots, so
        # exhaustive search is small and deterministic.
        best_assignment = None
        best_match_count = -1
        best_total_cost = float('inf')

        def search_assignments(slot_position, used_candidates,
                               assignment, match_count, total_cost):
            nonlocal best_assignment
            nonlocal best_match_count
            nonlocal best_total_cost

            if slot_position >= 3:
                if (
                    match_count > best_match_count or
                    (
                        match_count == best_match_count and
                        total_cost < best_total_cost
                    )
                ):
                    best_match_count = match_count
                    best_total_cost = total_cost
                    best_assignment = assignment.copy()
                return

            slot = slot_position

            # Option 1: this physical boundary is not visible this frame.
            assignment[slot] = None
            search_assignments(
                slot_position + 1,
                used_candidates,
                assignment,
                match_count,
                total_cost
            )

            # Option 2: associate an unused detection with this identity.
            if slot in valid_identity_slots:
                for candidate_index in range(len(candidates)):
                    if candidate_index in used_candidates:
                        continue

                    key = (slot, candidate_index)
                    if key not in costs:
                        continue

                    assignment[slot] = candidate_index
                    used_candidates.add(candidate_index)

                    search_assignments(
                        slot_position + 1,
                        used_candidates,
                        assignment,
                        match_count + 1,
                        total_cost + costs[key]
                    )

                    used_candidates.remove(candidate_index)

            assignment[slot] = None

        search_assignments(0, set(), [None, None, None], 0, 0.0)

        selected = [self.invalid_boundary() for _ in range(3)]
        used_candidates = set()

        if best_assignment is not None:
            for slot, candidate_index in enumerate(best_assignment):
                if candidate_index is None:
                    continue

                selected[slot] = dict(candidates[candidate_index])
                used_candidates.add(candidate_index)

        # If an identity has expired, it may be initialized from an
        # unmatched candidate. Do not use this to fill a temporarily
        # missing boundary: that is the behavior we are preventing.
        expired_slots = [
            index for index in range(3)
            if (
                self.identity_curves[index] is None or
                self.identity_missed_frames[index] >
                self.max_identity_missed_frames
            )
        ]

        unmatched_candidates = [
            index for index in range(len(candidates))
            if index not in used_candidates
        ]

        # Only initialize expired slots. Preserve physical ordering by
        # pairing left-to-right unmatched detections with left-to-right
        # expired identities. This is mainly a recovery path after a long
        # tracking loss, not the normal lane-change path.
        if expired_slots and unmatched_candidates:
            expired_slots.sort()
            unmatched_candidates.sort(
                key=lambda index: np.polyval(
                    candidates[index]['coefficients'],
                    0.70
                )
            )

            for slot, candidate_index in zip(
                expired_slots,
                unmatched_candidates
            ):
                selected[slot] = dict(candidates[candidate_index])

        if self.relabel_two_boundaries:
            # After a stretch with one tape, a tape that comes back on the
            # right can land in a slot left of the visible one. The order
            # check would then reject it in every picture. Start the slots
            # again from left to right; relabel_pair does not need identities.
            found = [b for b in selected if b['valid']]
            order = sorted(found, key=lambda b: float(
                np.polyval(b['coefficients'], 0.70)))
            if any(x is not y for x, y in zip(found, order)):
                selected = order + [
                    self.invalid_boundary() for _ in range(3 - len(order))]
                self.identity_curves = [None, None, None]
                self.identity_missed_frames = [0, 0, 0]
                self.previous_valid = [False, False, False]

        return selected

    # =====================================================
    # 10. INVALID BOUNDARY
    # =====================================================

    def invalid_boundary(self):

        return {

            'coefficients': None,

            'confidence': 0.0,

            'valid': False,

            'points': [],

            'inlier_count': 0,

            'residual': 0.0,

            'vertical_span': 0.0,

            'average_width': 0.0,

            'observed_y_min': None,

            'observed_y_max': None

        }

    # =====================================================
    # 11. GEOMETRIC VALIDATION
    # =====================================================

    def validate_boundaries(self, boundaries):
        """Validate each curve and adjacent spacing without rejecting all 3.

        The previous implementation invalidated every boundary when one pair
        had an implausible separation. A single bad shadow fit could therefore
        erase two otherwise good tape detections.
        """
        for boundary in boundaries:
            if not boundary['valid']:
                continue

            y_min = boundary.get('observed_y_min')
            y_max = boundary.get('observed_y_max')
            if y_min is None or y_max is None or y_max <= y_min:
                boundary['valid'] = False
                continue

            sample_y = np.linspace(y_min, y_max, 15)
            x_values = np.polyval(boundary['coefficients'], sample_y)
            if (not np.all(np.isfinite(x_values)) or
                    np.any(x_values < -0.10 * self.current_width) or
                    np.any(x_values > 1.10 * self.current_width)):
                boundary['valid'] = False

        min_separation = self.current_width * self.min_boundary_separation_ratio
        max_separation = self.current_width * self.max_boundary_separation_ratio

        # Check B1-B2 and B2-B3 independently. If a pair is inconsistent,
        # reject only the weaker fit, preserving the stronger boundary.
        for left_index, right_index in ((0, 1), (1, 2)):
            left = boundaries[left_index]
            right = boundaries[right_index]
            if not left['valid'] or not right['valid']:
                continue

            common_min = max(left['observed_y_min'], right['observed_y_min'])
            common_max = min(left['observed_y_max'], right['observed_y_max'])
            if common_max <= common_min:
                continue

            sample_y = np.linspace(common_min, common_max, 15)
            separation = (np.polyval(right['coefficients'], sample_y) -
                           np.polyval(left['coefficients'], sample_y))
            bad = (np.any(separation < min_separation) or
                   np.any(separation > max_separation))
            if bad:
                weaker_index = (left_index if
                    left['confidence'] < right['confidence'] else right_index)
                boundaries[weaker_index]['valid'] = False

        return boundaries

    # =====================================================
    # 12. TEMPORAL SMOOTHING
    # =====================================================

    def apply_temporal_smoothing(self, boundaries):

        for index, boundary in enumerate(boundaries):

            if not boundary['valid']:
                # Keep the last identity curve temporarily for association,
                # but do not publish it as a currently detected boundary.
                self.previous_valid[index] = False

                if self.identity_curves[index] is not None:
                    self.identity_missed_frames[index] += 1

                    if (
                        self.identity_missed_frames[index] >
                        self.max_identity_missed_frames
                    ):
                        self.identity_curves[index] = None
                        self.identity_missed_frames[index] = 0

                continue

            coefficients = boundary['coefficients']
            previous = self.previous_curves[index]

            if (
                previous is not None and
                self.previous_valid[index]
            ):
                coefficients = (
                    0.70 * coefficients +
                    0.30 * previous
                )

            boundary['coefficients'] = coefficients.copy()

            # Update the normal temporal smoother.
            self.previous_curves[index] = coefficients.copy()
            self.previous_valid[index] = True

            # Update persistent physical-boundary identity history.
            self.identity_curves[index] = coefficients.copy()
            self.identity_missed_frames[index] = 0

        return boundaries

    # =====================================================
    # 13. CALCULATE LANE CENTERS
    # =====================================================

    def fill_missing_boundaries(self, boundaries):
        """Rebuild a briefly lost boundary from a visible one.

        While two boundaries are both detected, their coefficient difference
        (image space) is smoothed and stored for that pair of slots. When one
        of them is lost, it is rebuilt as the visible one plus/minus that gap,
        if it was measured less than single_boundary_fallback_s ago.
        Neighbouring pairs are preferred; rebuilt boundaries are never used to
        measure or rebuild others.
        """
        if self.single_boundary_fallback_s <= 0.0:
            return boundaries

        now = time.monotonic()
        pairs = ((0, 1), (1, 2), (0, 2))
        real = [b['valid'] and not b.get('synthetic') for b in boundaries]

        for pair, (i, j) in enumerate(pairs):
            if real[i] and real[j]:
                gap = (np.asarray(boundaries[j]['coefficients'], dtype=float) -
                       np.asarray(boundaries[i]['coefficients'], dtype=float))
                previous = self.pair_gap[pair]
                self.pair_gap[pair] = (
                    gap if previous is None else 0.7 * previous + 0.3 * gap
                )
                self.pair_gap_time[pair] = now

        for missing in range(3):
            if boundaries[missing]['valid']:
                continue
            for pair, (i, j) in enumerate(pairs):
                if missing not in (i, j):
                    continue
                source_index = j if missing == i else i
                if not real[source_index] or self.pair_gap[pair] is None:
                    continue
                if now - self.pair_gap_time[pair] > self.single_boundary_fallback_s:
                    continue
                source = boundaries[source_index]
                sign = 1.0 if missing == j else -1.0      # gap = slot j - slot i
                rebuilt = self.invalid_boundary()
                rebuilt.update({
                    'coefficients': (
                        np.asarray(source['coefficients'], dtype=float) +
                        sign * self.pair_gap[pair]
                    ),
                    'confidence': 0.5 * float(source['confidence']),
                    'valid': True,
                    'synthetic': True,
                    'observed_y_min': source['observed_y_min'],
                    'observed_y_max': source['observed_y_max'],
                })
                boundaries[missing] = rebuilt
                break

        return boundaries

    def relabel_pair(self, boundaries):
        """Publish the visible lane as B1, B2 (left to right).

        Two valid boundaries: published as B1, B2, and the pair is remembered.
        One valid boundary: it is matched to the nearer side of the last
        published pair and the other side is rebuilt from the last gap, for
        at most single_boundary_fallback_s. This works right after a lane
        change, unlike the per-identity fallback.
        After that, up to single_tape_max_s: the remembered positions are too
        old, but the gap (the lane width) is not. A tape left of the picture
        centre is then the lane's left tape, one right of it the right tape.

        First, lines closer together than half a lane (at one image row) are
        pieces of the same tape: only the most confident one is kept. The
        check in validate_boundaries misses a near and a far piece, because
        they share no image rows.
        """
        mid = 0.7
        last = getattr(self, 'last_pair', None)
        min_gap = 0.15 * self.current_width if last is None else 0.5 * abs(
            float(np.polyval(last[1] - last[0], mid)))
        valid = []
        for b in sorted((b for b in boundaries if b['valid']),
                        key=lambda b: -float(b['confidence'])):
            x = float(np.polyval(b['coefficients'], mid))
            if all(abs(x - float(np.polyval(k['coefficients'], mid))) >= min_gap
                   for k in valid):
                valid.append(b)
            else:
                b['valid'] = False
        now = time.monotonic()
        if len(valid) == 2:
            valid.sort(key=lambda b: float(np.polyval(b['coefficients'], mid)))
            self.last_pair = (
                np.asarray(valid[0]['coefficients'], dtype=float),
                np.asarray(valid[1]['coefficients'], dtype=float),
                now,
            )
            return [valid[0], valid[1], self.invalid_boundary()]
        if (
            len(valid) == 1
            and self.single_boundary_fallback_s > 0.0
            and last is not None
            and now - last[2] <= max(
                self.single_boundary_fallback_s, self.single_tape_max_s)
        ):
            left, right, _ = self.last_pair
            seen = valid[0]
            x = float(np.polyval(seen['coefficients'], mid))
            gap = right - left
            coefficients = np.asarray(seen['coefficients'], dtype=float)
            rebuilt = self.invalid_boundary()
            rebuilt.update({
                'confidence': 0.5 * float(seen['confidence']),
                'valid': True,
                'synthetic': True,
                'observed_y_min': seen['observed_y_min'],
                'observed_y_max': seen['observed_y_max'],
            })
            if now - last[2] <= self.single_boundary_fallback_s:
                is_left = abs(x - float(np.polyval(left, mid))) <= abs(
                    x - float(np.polyval(right, mid)))
            else:
                is_left = x < 0.5 * self.current_width
            if is_left:
                rebuilt['coefficients'] = coefficients + gap
                return [seen, rebuilt, self.invalid_boundary()]
            rebuilt['coefficients'] = coefficients - gap
            return [rebuilt, seen, self.invalid_boundary()]
        return boundaries

    def calculate_lane_centers(self, boundaries):

        centers = {

            'left': None,

            'right': None

        }

        # Left lane center.

        if (
            boundaries[0]['valid']
            and boundaries[1]['valid']
        ):

            centers['left'] = (

                boundaries[0]['coefficients'] +

                boundaries[1]['coefficients']

            ) / 2.0

        # Right lane center.

        if (
            boundaries[1]['valid']
            and boundaries[2]['valid']
        ):

            centers['right'] = (

                boundaries[1]['coefficients'] +

                boundaries[2]['coefficients']

            ) / 2.0

        return centers

    # =====================================================
    # 14. DRAW CURVE
    # =====================================================

    def draw_curve(
        self,
        image,
        coefficients,
        roi_top,
        roi_height,
        color,
        thickness=3,
        y_min=0.0,
        y_max=1.0
    ):

        y_values = np.linspace(
            y_min,
            y_max,
            100
        )

        x_values = np.polyval(
            coefficients,
            y_values
        )

        points = []

        for yn, x in zip(y_values, x_values):

            y = int(
                roi_top +
                yn * (roi_height - 1)
            )

            points.append([
                int(x),
                y
            ])

        points = np.array(
            points,
            dtype=np.int32
        )

        cv2.polylines(
            image,
            [points],
            False,
            color,
            thickness
        )

        return points

    # =====================================================
    # 15. DRAW RESULTS
    # =====================================================

    def draw_results(
        self,
        frame,
        roi_top,
        binary,
        scan_results,
        tracks,
        hough_segments,
        boundaries,
        lane_centers
    ):

        debug = frame.copy()

        height, width = frame.shape[:2]

        roi_height = binary.shape[0]

        # ROI

        cv2.rectangle(
            debug,
            (0, roi_top),
            (width - 1, height - 1),
            (0, 255, 255),
            2
        )

        # Hough segments in white.

        for x1, y1, x2, y2 in hough_segments:

            cv2.line(
                debug,
                (x1, roi_top + y1),
                (x2, roi_top + y2),
                (255, 255, 255),
                1
            )

        # Scanlines.

        for result in scan_results:

            y = roi_top + result['y']

            cv2.line(
                debug,
                (0, y),
                (width - 1, y),
                (65, 65, 65),
                1
            )

        # All candidate points in white.

        for track in tracks:

            for y, x, tape_width in track['points']:

                cv2.circle(
                    debug,
                    (
                        int(x),
                        int(roi_top + y)
                    ),
                    2,
                    (255, 255, 255),
                    -1
                )

        # Selected boundary points.

        for index, boundary in enumerate(boundaries):

            for y, x, tape_width in boundary['points']:

                cv2.circle(
                    debug,
                    (
                        int(x),
                        int(roi_top + y)
                    ),
                    3,
                    self.colors[index],
                    -1
                )

        # Fitted curves.

        for index, boundary in enumerate(boundaries):

            if not boundary['valid']:
                continue

            points = self.draw_curve(
                debug,
                boundary['coefficients'],
                roi_top,
                roi_height,
                self.colors[index],
                4,
                boundary['observed_y_min'],
                boundary['observed_y_max']
            )

            cv2.putText(
                debug,
                f'B{index + 1}',
                tuple(points[-1]),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.8,
                self.colors[index],
                2
            )

        # Lane centers.

        for index, name in enumerate([
            'left',
            'right'
        ]):

            coefficients = lane_centers[name]

            if coefficients is None:
                continue

            self.draw_curve(
                debug,
                coefficients,
                roi_top,
                roi_height,
                self.center_colors[index],
                2
            )

        # Detection status.

        valid_count = sum(
            1
            for boundary in boundaries
            if boundary['valid']
        )

        cv2.putText(
            debug,
            f'Valid boundaries: {valid_count}/3 | tracks: {len(tracks)}',
            (20, 35),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.8,
            (255, 255, 255),
            2
        )

        # Boundary diagnostics.

        for index, boundary in enumerate(boundaries):

            if boundary['valid']:

                text = (
                    f'B{index + 1}: '
                    f'{boundary["confidence"]:.2f} '
                    f'Points: {boundary["inlier_count"]} '
                    f'Error: {boundary["residual"]:.1f}'
                )

            else:

                text = (
                    f'B{index + 1}: INVALID '
                    f'Points: {len(boundary["points"])}'
                )

            cv2.putText(
                debug,
                text,
                (20, 70 + index * 30),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.58,
                self.colors[index],
                2
            )

        return debug

    # =====================================================
    # 16. PUBLISH MASK
    # =====================================================

    def publish_mask(self, binary, original_msg):

        try:

            mask_msg = self.bridge.cv2_to_imgmsg(
                binary,
                encoding='mono8'
            )

            mask_msg.header = original_msg.header

            self.mask_pub.publish(mask_msg)

        except Exception as error:

            self.get_logger().error(
                f'Mask publishing failed: {error}'
            )

    # =====================================================
    # 17. PUBLISH DEBUG IMAGE
    # =====================================================

    def publish_debug_image(self, debug, original_msg):

        try:

            debug_msg = self.bridge.cv2_to_imgmsg(
                debug,
                encoding='bgr8'
            )

            debug_msg.header = original_msg.header

            self.debug_pub.publish(debug_msg)

        except Exception as error:

            self.get_logger().error(
                f'Debug publishing failed: {error}'
            )

    # =====================================================
    # 18. PUBLISH BOUNDARY DATA
    # =====================================================

    def publish_boundary_data(
        self,
        boundaries,
        lane_centers
    ):

        msg = Float32MultiArray()

        data = []

        # 0-2: Validity flags.

        for boundary in boundaries:

            data.append(
                1.0 if boundary['valid'] else 0.0
            )

        # 3-5: Confidence.

        for boundary in boundaries:

            data.append(
                float(boundary['confidence'])
            )

        # 6-14: Boundary polynomial coefficients.

        for boundary in boundaries:

            coefficients = boundary['coefficients']

            if coefficients is None:

                data.extend([
                    0.0,
                    0.0,
                    0.0
                ])

            else:

                data.extend([
                    float(value)
                    for value in coefficients
                ])

        # 15-20: Lane center coefficients.

        for name in ['left', 'right']:

            coefficients = lane_centers[name]

            if coefficients is None:

                data.extend([
                    0.0,
                    0.0,
                    0.0
                ])

            else:

                data.extend([
                    float(value)
                    for value in coefficients
                ])

        msg.data = data

        self.boundary_pub.publish(msg)

    # =====================================================
    # CLEANUP
    # =====================================================

    def destroy_node(self):

        if self.display_enabled:
            cv2.destroyAllWindows()

        super().destroy_node()


# =========================================================
# MAIN
# =========================================================

def main(args=None):

    rclpy.init(args=args)

    node = LanePreprocessing()

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:

        pass

    finally:

        node.destroy_node()

        rclpy.shutdown()


if __name__ == '__main__':

    main()