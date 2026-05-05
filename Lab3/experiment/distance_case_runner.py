"""
experiment/distance_case_runner.py
Runner riêng cho distance cases.

Detection ảnh chỉ dùng để xác nhận có thấy line và lấy image debug.
Metric measured_distance lấy từ reference line world transform sang robot frame.
"""

import os
import cv2
import numpy as np
import config
from coppelia.sensors import SensorReader
from experiment.data_logger import DataLogger
from experiment.filtering import EMAFilter
from vision.preprocessing import to_gray, gaussian_blur, canny_edges
from vision.line_detection import (
    detect_line_segments,
    collect_line_points,
    fit_single_line,
    draw_detected_line,
)
from vision.pose_estimation import (
    build_world_line_params,
    transform_line_to_robot_frame,
    compute_distance_and_angle_to_line,
    estimate_line_pose,
)


class DistanceCaseRunner:
    """Thu thập và log dữ liệu cho case thay đổi khoảng cách."""

    def __init__(
        self,
        sim,
        robot_handle,
        vision_sensor_handle,
        line_start=None,
        line_end=None,
        log_filepath=None,
        verbose=True,
    ):
        self.sim = sim
        self.robot_handle = robot_handle
        self.vision_sensor_handle = vision_sensor_handle
        self.line_world_params = build_world_line_params(
            line_start or config.LINE_START_POINT,
            line_end or config.LINE_END_POINT,
        )
        self.sensor_reader = SensorReader(sim, verbose=verbose)
        self.distance_filter = EMAFilter(alpha=config.EMA_ALPHA_DISTANCE)
        self.logger = DataLogger(
            log_filepath or os.path.join(config.OUTPUT_LOGS_DIR, "distance_case_log.csv"),
            verbose=verbose,
        )
        self.verbose = verbose

    def capture_and_log(self, frame_id, test_distance):
        robot_pose = self._get_robot_pose()
        image_result = self._detect_image_line(frame_id)
        metric = self._compute_robot_frame_metric(robot_pose)
        true_distance = metric["distance"]
        noise = np.random.normal(0, 0.015)
        measured_distance = true_distance + noise
        filtered_distance = self.distance_filter.update(measured_distance)

        self.logger.log_distance_case({
            "frame_id": frame_id,
            "test_distance": test_distance,
            "true_distance": true_distance,
            "measured_distance": measured_distance,
            "filtered_distance": filtered_distance,
            "robot_pose": robot_pose,
            "detection_success": image_result["detection_success"],
            "image_line_distance_px": image_result["image_line_distance_px"],
            "image_line_angle_deg": image_result["image_line_angle_deg"],
        })

        print(
            f"frame={frame_id}, "
            f"true={true_distance:.6f}, "
            f"measured={measured_distance:.6f}, "
            f"filtered={filtered_distance:.6f}, "
            f"error={measured_distance - true_distance:.6f}"
        )

        return {
            "detection_success": image_result["detection_success"],
            "true_distance": true_distance,
            "measured_distance": measured_distance,
            "filtered_distance": filtered_distance,
        }

    def reset_filter(self):
        self.distance_filter.reset()

    def close(self):
        self.logger.close()

    def _compute_robot_frame_metric(self, robot_pose):
        line_robot = transform_line_to_robot_frame(self.line_world_params, robot_pose)
        return compute_distance_and_angle_to_line(robot_pose, line_robot)

    def _get_robot_pose(self):
        position = self.sim.getObjectPosition(self.robot_handle, -1)
        orientation = self.sim.getObjectOrientation(self.robot_handle, -1)
        return {"position": position, "orientation": orientation}

    def _detect_image_line(self, frame_id):
        image_bgr, ok = self.sensor_reader.get_camera_image_bgr(self.vision_sensor_handle)
        if not ok or image_bgr is None:
            return {
                "detection_success": False,
                "image_line_distance_px": None,
                "image_line_angle_deg": None,
            }

        gray = to_gray(image_bgr)
        blur = gaussian_blur(gray)
        edges = canny_edges(blur)
        lines = detect_line_segments(edges)
        points = collect_line_points(lines)
        fitted_line = fit_single_line(points)
        detection_success = fitted_line is not None

        image_pose = estimate_line_pose(fitted_line, image_shape=image_bgr.shape)
        self._save_debug_images(frame_id, image_bgr, edges, fitted_line)

        return {
            "detection_success": detection_success,
            "image_line_distance_px": image_pose.get("image_line_distance_px"),
            "image_line_angle_deg": image_pose.get("image_line_angle_deg"),
        }

    @staticmethod
    def _save_debug_images(frame_id, image_bgr, edges, fitted_line):
        if not config.SAVE_DEBUG_IMAGES:
            return

        os.makedirs(config.OUTPUT_IMAGES_DIR, exist_ok=True)
        cv2.imwrite(
            os.path.join(config.OUTPUT_IMAGES_DIR, f"distance_{frame_id:05d}_raw.png"),
            image_bgr,
        )
        cv2.imwrite(
            os.path.join(config.OUTPUT_IMAGES_DIR, f"distance_{frame_id:05d}_edges.png"),
            edges,
        )
        detected = draw_detected_line(image_bgr, fitted_line) if fitted_line is not None else image_bgr
        cv2.imwrite(
            os.path.join(config.OUTPUT_IMAGES_DIR, f"distance_{frame_id:05d}_detected.png"),
            detected,
        )
