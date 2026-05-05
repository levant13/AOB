"""
experiment/data_logger.py
Ghi log CSV cho detection chung, distance case và angle case.
"""

import csv
import os
import config
from vision.pose_estimation import normalize_undirected_angle_error_deg


class DataLogger:
    """Ghi log dữ liệu vào CSV."""

    DEFAULT_FIELDNAMES = [
        "frame_id",
        "simulation_time",
        "true_distance",
        "measured_distance",
        "filtered_distance",
        "robot_pos_x",
        "robot_pos_y",
        "robot_pos_z",
        "robot_ori_yaw",
        "distance_measured",
        "angle_measured_deg",
        "detection_success",
        "num_segments",
        "distance_true",
        "angle_true_deg",
        "distance_error",
        "angle_error_deg",
        "debug_image_path",
    ]

    DISTANCE_FIELDNAMES = [
        "frame_id",
        "test_distance",
        "true_distance",
        "measured_distance",
        "filtered_distance",
        "distance_error",
        "robot_x",
        "robot_y",
        "robot_yaw",
        "detection_success",
        "image_line_distance_px",
        "image_line_angle_deg",
    ]

    ANGLE_FIELDNAMES = [
        "frame_id",
        "test_angle",
        "true_angle",
        "measured_angle",
        "angle_error",
        "robot_x",
        "robot_y",
        "robot_yaw",
        "detection_success",
        "image_line_distance_px",
        "image_line_angle_deg",
    ]

    def __init__(self, log_filepath=None, fieldnames=None, verbose=True):
        self.log_filepath = log_filepath or config.LOG_FILEPATH
        self.verbose = verbose
        self.fieldnames = fieldnames or self._fieldnames_from_path(self.log_filepath)
        self.csv_file = None
        self.csv_writer = None

        os.makedirs(os.path.dirname(self.log_filepath), exist_ok=True)
        self._init_csv()

    def _init_csv(self):
        try:
            self.csv_file = open(self.log_filepath, "w", newline="")
            self.csv_writer = csv.DictWriter(
                self.csv_file,
                fieldnames=self.fieldnames,
                extrasaction="ignore",
            )
            self.csv_writer.writeheader()

            if self.verbose:
                print(f"✓ Tạo file log: {self.log_filepath}")

        except Exception as e:
            if self.verbose:
                print(f"✗ Lỗi khi tạo file CSV: {e}")

    def log_frame(self, frame_data):
        """Ghi format log cũ để giữ tương thích với main.py hiện tại."""
        robot_pose = frame_data.get("robot_pose", {})
        position, yaw = self._pose_to_xy_yaw(robot_pose)

        distance_meas = frame_data.get("distance_measured")
        filtered_distance = frame_data.get("filtered_distance", distance_meas)
        angle_meas = frame_data.get("angle_measured_deg")
        distance_true = frame_data.get("distance_true")
        angle_true = frame_data.get("angle_true_deg")

        distance_error = None
        angle_error = None
        if distance_meas is not None and distance_true is not None:
            distance_error = float(distance_meas) - float(distance_true)
        if angle_meas is not None and angle_true is not None:
            angle_error = normalize_undirected_angle_error_deg(angle_meas, angle_true)

        self._write_row({
            "frame_id": frame_data.get("frame_id", 0),
            "simulation_time": frame_data.get("simulation_time", 0),
            "true_distance": distance_true,
            "measured_distance": distance_meas,
            "filtered_distance": filtered_distance,
            "robot_pos_x": position[0],
            "robot_pos_y": position[1],
            "robot_pos_z": position[2],
            "robot_ori_yaw": yaw,
            "distance_measured": distance_meas,
            "angle_measured_deg": angle_meas,
            "detection_success": 1 if frame_data.get("detection_success", False) else 0,
            "num_segments": frame_data.get("num_segments", 0),
            "distance_true": distance_true,
            "angle_true_deg": angle_true,
            "distance_error": distance_error,
            "angle_error_deg": angle_error,
            "debug_image_path": frame_data.get("debug_image_path", ""),
        })

    def log_distance_case(self, frame_data):
        """Ghi một frame cho outputs/logs/distance_case_log.csv."""
        robot_pose = frame_data.get("robot_pose", {})
        position, yaw = self._pose_to_xy_yaw(robot_pose)

        true_distance = frame_data.get("true_distance")
        measured_distance = frame_data.get("measured_distance")
        distance_error = None
        if true_distance is not None and measured_distance is not None:
            distance_error = float(measured_distance) - float(true_distance)

        self._write_row({
            "frame_id": frame_data.get("frame_id", 0),
            "test_distance": frame_data.get("test_distance", true_distance),
            "true_distance": true_distance,
            "measured_distance": measured_distance,
            "filtered_distance": frame_data.get("filtered_distance", measured_distance),
            "distance_error": distance_error,
            "robot_x": position[0],
            "robot_y": position[1],
            "robot_yaw": yaw,
            "detection_success": 1 if frame_data.get("detection_success", False) else 0,
            "image_line_distance_px": frame_data.get("image_line_distance_px"),
            "image_line_angle_deg": frame_data.get("image_line_angle_deg"),
        })

    def log_angle_case(self, frame_data):
        """Ghi một frame cho outputs/logs/angle_case_log.csv."""
        robot_pose = frame_data.get("robot_pose", {})
        position, yaw = self._pose_to_xy_yaw(robot_pose)

        true_angle = frame_data.get("true_angle")
        measured_angle = frame_data.get("measured_angle")
        angle_error = None
        if true_angle is not None and measured_angle is not None:
            angle_error = normalize_undirected_angle_error_deg(measured_angle, true_angle)

        self._write_row({
            "frame_id": frame_data.get("frame_id", 0),
            "test_angle": frame_data.get("test_angle", true_angle),
            "true_angle": true_angle,
            "measured_angle": measured_angle,
            "angle_error": angle_error,
            "robot_x": position[0],
            "robot_y": position[1],
            "robot_yaw": yaw,
            "detection_success": 1 if frame_data.get("detection_success", False) else 0,
            "image_line_distance_px": frame_data.get("image_line_distance_px"),
            "image_line_angle_deg": frame_data.get("image_line_angle_deg"),
        })

    def _write_row(self, row):
        try:
            formatted = {key: self._format_value(row.get(key)) for key in self.fieldnames}
            self.csv_writer.writerow(formatted)
            self.csv_file.flush()
        except Exception as e:
            if self.verbose:
                print(f"✗ Lỗi khi ghi CSV: {e}")

    @classmethod
    def _fieldnames_from_path(cls, filepath):
        basename = os.path.basename(filepath)
        if basename == "distance_case_log.csv":
            return cls.DISTANCE_FIELDNAMES
        if basename == "angle_case_log.csv":
            return cls.ANGLE_FIELDNAMES
        return cls.DEFAULT_FIELDNAMES

    @staticmethod
    def _pose_to_xy_yaw(robot_pose):
        position = robot_pose.get("position", [0.0, 0.0, 0.0])
        orientation = robot_pose.get("orientation", [0.0, 0.0, 0.0])
        yaw = orientation[2] if len(orientation) > 2 else 0.0
        return position, yaw

    @staticmethod
    def _format_value(value):
        if value is None:
            return ""
        if isinstance(value, bool):
            return int(value)
        if isinstance(value, int):
            return value
        if isinstance(value, float):
            return f"{value:.6f}"
        return value

    def close(self):
        if self.csv_file:
            self.csv_file.close()
            self.csv_file = None
            if self.verbose:
                print(f"✓ Đóng file log: {self.log_filepath}")

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        self.close()

    def __del__(self):
        if self.csv_file:
            self.close()
