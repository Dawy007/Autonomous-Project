#!/usr/bin/env python3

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

        self.image_sub = self.create_subscription(
            Image,
            '/camera/image_raw',
            self.image_callback,
            10
        )

        self.mask_pub = self.create_publisher(
            Image,
            '/lane_perception/binary_mask',
            10
        )

        self.debug_pub = self.create_publisher(
            Image,
            '/lane_perception/debug_image',
            10
        )

        self.boundary_pub = self.create_publisher(
            Float32MultiArray,
            '/lane_perception/boundaries',
            10
        )

        # =================================================
        # REGION OF INTEREST
        # =================================================

        self.roi_top_ratio = 0.52
        self.roi_bottom_ratio = 0.98

        # =================================================
        # SEGMENTATION PARAMETERS
        # =================================================

        self.dark_threshold = 55

        self.blur_kernel = (3, 3)

        # Do not remove thin markings.
        self.open_kernel = (1, 1)

        # Connect small gaps.
        self.close_kernel = (3, 3)

        # =================================================
        # SCANLINE PARAMETERS
        # =================================================

        self.number_of_scanlines = 100

        # Accept one-pixel-wide markings.
        self.min_tape_width = 1

        # Maximum candidate width.
        self.max_tape_width_ratio = 0.065

        self.max_candidates_per_row = 40

        # =================================================
        # TRACKING PARAMETERS
        # =================================================

        self.minimum_tracking_distance = 30.0

        self.max_tracking_distance_ratio = 0.065

        self.max_missed_scanlines = 20

        self.max_number_of_tracks = 60

        self.minimum_track_points = 5

        # =================================================
        # HOUGH PARAMETERS
        # =================================================

        self.hough_threshold = 30

        self.hough_min_line_length = 35

        self.hough_max_line_gap = 45

        # =================================================
        # FITTING PARAMETERS
        # =================================================

        self.min_boundary_points = 5

        self.min_vertical_span = 0.08

        self.max_fit_error_ratio = 0.035

        self.minimum_confidence = 0.25

        # =================================================
        # GEOMETRIC VALIDATION
        # =================================================

        self.min_boundary_separation_ratio = 0.008

        self.max_boundary_separation_ratio = 0.85

        # =================================================
        # IMAGE INFORMATION
        # =================================================

        self.current_width = 640
        self.current_height = 480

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

        # =================================================
        # DISPLAY COLORS
        # =================================================

        self.colors = [
            (255, 80, 0),       # B1: Blue
            (0, 200, 255),      # B2: Yellow
            (0, 220, 0)         # B3: Green
        ]

        self.center_colors = [
            (255, 255, 0),      # Left lane center
            (255, 0, 255)       # Right lane center
        ]

        # =================================================
        # DISPLAY WINDOWS
        # =================================================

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

        cv2.namedWindow(
            'Original Camera',
            cv2.WINDOW_NORMAL
        )

        cv2.namedWindow(
            'Black Tape Mask',
            cv2.WINDOW_NORMAL
        )

        cv2.namedWindow(
            'Three Boundary Detection',
            cv2.WINDOW_NORMAL
        )

        cv2.resizeWindow(
            'Original Camera',
            800,
            450
        )

        cv2.resizeWindow(
            'Black Tape Mask',
            640,
            360
        )

        cv2.resizeWindow(
            'Three Boundary Detection',
            800,
            450
        )

    # =====================================================
    # MAIN IMAGE CALLBACK
    # =====================================================

    def image_callback(self, msg):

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

        # -------------------------------------------------
        # 10. LANE CENTERS
        # -------------------------------------------------

        lane_centers = self.calculate_lane_centers(
            boundaries
        )

        # -------------------------------------------------
        # 11. VISUALIZATION
        # -------------------------------------------------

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

        cv2.imshow(
            'Original Camera',
            cv2.resize(
                frame,
                (800, 450)
            )
        )

        cv2.imshow(
            'Black Tape Mask',
            cv2.resize(
                binary,
                (640, 360)
            )
        )

        cv2.imshow(
            'Three Boundary Detection',
            cv2.resize(
                debug,
                (800, 450)
            )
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

    def get_scanline_candidates(
        self,
        binary_row,
        lightness_row
    ):

        mask = binary_row > 0

        transitions = np.diff(
            np.concatenate((
                [False],
                mask,
                [False]
            )).astype(np.int8)
        )

        starts = np.where(
            transitions == 1
        )[0]

        ends = np.where(
            transitions == -1
        )[0]

        candidates = []

        max_width = max(
            self.min_tape_width + 1,
            int(
                self.current_width *
                self.max_tape_width_ratio
            )
        )

        for start, end in zip(starts, ends):

            width = end - start

            if width < self.min_tape_width:
                continue

            # Reject very broad dark regions.
            if width > max_width:
                continue

            mean_lightness = float(
                np.mean(
                    lightness_row[start:end]
                )
            )

            center = (
                float(start) +
                float(end)
            ) / 2.0

            candidates.append({

                'x': center,

                'width': float(width),

                'lightness': mean_lightness

            })

        # Do not discard thin candidates just because
        # they are slightly brighter than other regions.

        candidates.sort(
            key=lambda item: (
                item['lightness'] +
                0.10 * item['width']
            )
        )

        return candidates[:self.max_candidates_per_row]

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

        results = []

        for y in scan_y_values:

            candidates = self.get_scanline_candidates(
                binary[y, :],
                lightness[y, :]
            )

            results.append({

                'y': int(y),

                'candidates': candidates

            })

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

        slope = float(
            np.clip(
                slope,
                -5.0,
                5.0
            )
        )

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

            tracks = [

                track

                for track in tracks

                if track['missed'] <= self.max_missed_scanlines

            ]

        return tracks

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

        return fitted

    # =====================================================
    # 9. SELECT THREE BOUNDARIES
    # =====================================================

    def select_three_boundaries(self, candidates):

        if len(candidates) == 0:

            return [
                self.invalid_boundary(),
                self.invalid_boundary(),
                self.invalid_boundary()
            ]

        # Rank candidates by confidence and point count.

        candidates.sort(

            key=lambda item: (

                item['confidence'] *

                min(
                    1.0,
                    item['inlier_count'] / 20.0
                )

            ),

            reverse=True

        )

        selected = []

        for candidate in candidates:

            reference_y = 0.70

            candidate_x = np.polyval(
                candidate['coefficients'],
                reference_y
            )

            duplicate = False

            for existing in selected:

                existing_x = np.polyval(
                    existing['coefficients'],
                    reference_y
                )

                if abs(
                    candidate_x - existing_x
                ) < self.current_width * 0.025:

                    duplicate = True

                    break

            if not duplicate:

                selected.append(candidate)

            if len(selected) == 3:
                break

        # Image-left to image-right ordering.

        selected.sort(

            key=lambda item: np.polyval(
                item['coefficients'],
                0.70
            )

        )

        while len(selected) < 3:

            selected.append(
                self.invalid_boundary()
            )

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

        for boundary in boundaries:

            if not boundary['valid']:
                continue

            y_min = boundary['observed_y_min']

            y_max = boundary['observed_y_max']

            if y_max <= y_min:

                boundary['valid'] = False

                continue

            sample_y = np.linspace(
                y_min,
                y_max,
                15
            )

            x_values = np.polyval(
                boundary['coefficients'],
                sample_y
            )

            if (
                np.any(
                    x_values < -0.10 * self.current_width
                )
                or np.any(
                    x_values > 1.10 * self.current_width
                )
            ):

                boundary['valid'] = False

        if not all(
            boundary['valid']
            for boundary in boundaries
        ):

            return boundaries

        common_min = max(
            boundary['observed_y_min']
            for boundary in boundaries
        )

        common_max = min(
            boundary['observed_y_max']
            for boundary in boundaries
        )

        if common_max <= common_min:
            return boundaries

        sample_y = np.linspace(
            common_min,
            common_max,
            20
        )

        curves = [

            np.polyval(
                boundary['coefficients'],
                sample_y
            )

            for boundary in boundaries

        ]

        min_separation = (
            self.current_width *
            self.min_boundary_separation_ratio
        )

        max_separation = (
            self.current_width *
            self.max_boundary_separation_ratio
        )

        for i in range(len(sample_y)):

            d1 = curves[1][i] - curves[0][i]

            d2 = curves[2][i] - curves[1][i]

            if (
                d1 < min_separation
                or d2 < min_separation
                or d1 > max_separation
                or d2 > max_separation
            ):

                for boundary in boundaries:

                    boundary['valid'] = False

                break

        return boundaries

    # =====================================================
    # 12. TEMPORAL SMOOTHING
    # =====================================================

    def apply_temporal_smoothing(self, boundaries):

        for index, boundary in enumerate(boundaries):

            if not boundary['valid']:

                self.previous_valid[index] = False

                continue

            coefficients = boundary['coefficients']

            previous = self.previous_curves[index]

            if (
                previous is not None
                and self.previous_valid[index]
            ):

                coefficients = (
                    0.70 * coefficients +
                    0.30 * previous
                )

            boundary['coefficients'] = (
                coefficients.copy()
            )

            self.previous_curves[index] = (
                coefficients.copy()
            )

            self.previous_valid[index] = True

        return boundaries

    # =====================================================
    # 13. CALCULATE LANE CENTERS
    # =====================================================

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
            f'Valid boundaries: {valid_count}/3',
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