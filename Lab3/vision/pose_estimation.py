"""
vision/pose_estimation.py
Hình học line trong world frame, robot frame và image frame.

Quy ước:
- World frame: hệ tọa độ CoppeliaSim.
- Robot frame: robot ở gốc (0, 0), trục x là hướng tiến của robot.
- Image frame: pixel camera. Không dùng trực tiếp để so với metric mét/world.
"""

import numpy as np


EPS = 1e-9


def normalize_angle_rad(angle):
    """Normalize góc có hướng về [-pi, pi]."""
    return (float(angle) + np.pi) % (2.0 * np.pi) - np.pi


def normalize_line_angle_rad(angle):
    """Normalize góc line vô hướng về [-pi/2, pi/2]."""
    angle = normalize_angle_rad(angle)
    if angle > np.pi / 2.0:
        angle -= np.pi
    elif angle < -np.pi / 2.0:
        angle += np.pi
    return angle


def normalize_undirected_angle_error_rad(measured_angle, true_angle):
    """Sai số góc line vô hướng, trả về [-pi/2, pi/2]."""
    error = normalize_angle_rad(measured_angle - true_angle)
    if error > np.pi / 2.0:
        error -= np.pi
    elif error < -np.pi / 2.0:
        error += np.pi
    return error


def normalize_undirected_angle_error_deg(measured_angle, true_angle):
    """Sai số góc line vô hướng theo độ, trả về [-90, 90]."""
    error = (float(measured_angle) - float(true_angle) + 180.0) % 360.0 - 180.0
    if error > 90.0:
        error -= 180.0
    elif error < -90.0:
        error += 180.0
    return error


def build_world_line_params(line_start, line_end):
    """
    Tạo line params [vx, vy, x0, y0] trong world frame từ hai điểm.
    """
    start = np.asarray(line_start[:2], dtype=float)
    end = np.asarray(line_end[:2], dtype=float)
    direction = end - start
    norm = np.linalg.norm(direction)

    if norm < EPS:
        raise ValueError("line_start và line_end quá gần nhau")

    direction /= norm
    return np.array([direction[0], direction[1], start[0], start[1]], dtype=float)


def transform_line_to_robot_frame(line_world_params, robot_pose):
    """
    Transform line [vx, vy, x0, y0] từ world frame sang robot frame.
    """
    vx, vy, x0, y0 = map(float, line_world_params)
    robot_pos = np.asarray(robot_pose["position"][:2], dtype=float)
    robot_yaw = float(robot_pose["orientation"][2])

    cos_yaw = np.cos(robot_yaw)
    sin_yaw = np.sin(robot_yaw)

    # World -> robot: R(-yaw) * (p_world - p_robot)
    point_rel = np.array([x0, y0], dtype=float) - robot_pos
    x0_robot = point_rel[0] * cos_yaw + point_rel[1] * sin_yaw
    y0_robot = -point_rel[0] * sin_yaw + point_rel[1] * cos_yaw

    vx_robot = vx * cos_yaw + vy * sin_yaw
    vy_robot = -vx * sin_yaw + vy * cos_yaw

    norm = np.hypot(vx_robot, vy_robot)
    if norm < EPS:
        raise ValueError("Vector hướng line không hợp lệ sau transform")

    vx_robot /= norm
    vy_robot /= norm

    return np.array([vx_robot, vy_robot, x0_robot, y0_robot], dtype=float)


def line_params_to_equation(line_params):
    """
    Chuyển [vx, vy, x0, y0] thành ax + by + c = 0.

    a = -vy
    b = vx
    c = vy*x0 - vx*y0
    """
    vx, vy, x0, y0 = map(float, line_params)
    a = -vy
    b = vx
    c = vy * x0 - vx * y0
    norm = np.hypot(a, b)

    if norm < EPS:
        raise ValueError("Line params không hợp lệ")

    return a, b, c


def compute_distance_and_angle_to_line(robot_pose, line_robot_params):
    """
    Tính khoảng cách/góc từ robot tới line đã ở robot frame.

    robot_pose được giữ trong signature để API rõ nghĩa; line_robot_params đã
    chứa toàn bộ hình học trong robot frame.
    """
    vx, vy, x0, y0 = map(float, line_robot_params)
    a, b, c = line_params_to_equation([vx, vy, x0, y0])

    signed_distance = c / max(np.hypot(a, b), EPS)
    distance = abs(signed_distance)
    angle = normalize_line_angle_rad(np.arctan2(vy, vx))

    return {
        "success": True,
        "distance": distance,
        "signed_distance": signed_distance,
        "angle": angle,
        "angle_deg": float(np.degrees(angle)),
        "line_equation": (a, b, c),
        "line_robot_params": np.array([vx, vy, x0, y0], dtype=float),
    }


def get_true_distance_and_angle(robot_pose, line_start, line_end):
    """
    Ground truth từ robot_pose và reference line world.

    Returns:
        dict với distance, signed_distance, angle(rad), angle_deg.
    """
    line_world = build_world_line_params(line_start, line_end)
    line_robot = transform_line_to_robot_frame(line_world, robot_pose)
    result = compute_distance_and_angle_to_line(robot_pose, line_robot)
    result["line_world_params"] = line_world
    return result


def estimate_line_pose(line, image_shape=None, meters_per_pixel=None):
    """
    Ước lượng line trong image frame.

    Chỉ dùng các giá trị này để debug detection:
    - image_line_angle_deg
    - image_line_distance_px

    Không dùng trực tiếp làm measured_distance/measured_angle metric chính khi
    chưa có calibration image -> ground plane -> robot frame.
    """
    if line is None:
        return {
            "success": False,
            "image_line_angle_rad": None,
            "image_line_angle_deg": None,
            "image_line_distance_px": None,
            "distance_unit": "pixel",
            # Backward-compatible keys. Không nên dùng cho metric chính.
            "angle_rad": None,
            "angle_deg": None,
            "distance": None,
        }

    vx, vy, x0, y0 = map(float, np.asarray(line).reshape(4))
    angle_rad = normalize_line_angle_rad(np.arctan2(vy, vx))
    distance_px = None

    if image_shape is not None:
        height, width = image_shape[:2]
        cx = (width - 1) / 2.0
        cy = (height - 1) / 2.0
        a, b, c = line_params_to_equation([vx, vy, x0, y0])
        distance_px = abs(a * cx + b * cy + c) / max(np.hypot(a, b), EPS)

    return {
        "success": True,
        "image_line_angle_rad": angle_rad,
        "image_line_angle_deg": float(np.degrees(angle_rad)),
        "image_line_distance_px": distance_px,
        "distance_unit": "pixel",
        # Backward-compatible keys. Đây là image-frame debug, không phải metric.
        "angle_rad": angle_rad,
        "angle_deg": float(np.degrees(angle_rad)),
        "distance": distance_px,
    }


class PoseEstimator:
    """Wrapper class giữ API cũ và gọi các hàm geometry mới."""

    def __init__(self, verbose=True):
        self.verbose = verbose
        self.line_world_params = None

    @staticmethod
    def normalize_angle_rad(angle):
        return normalize_angle_rad(angle)

    @staticmethod
    def normalize_undirected_angle_rad(angle):
        return normalize_line_angle_rad(angle)

    @staticmethod
    def normalize_undirected_angle_error_rad(measured_angle, true_angle):
        return normalize_undirected_angle_error_rad(measured_angle, true_angle)

    @staticmethod
    def angle_near_reference_rad(angle, reference_angle):
        return reference_angle + normalize_undirected_angle_error_rad(angle, reference_angle)

    def set_line_world_frame(self, start_point, end_point):
        self.line_world_params = build_world_line_params(start_point, end_point)
        if self.verbose:
            print("✓ Đặt line world frame")
            print(f"  - line_world_params: {self.line_world_params}")

    def build_world_line_params(self, line_start, line_end):
        return build_world_line_params(line_start, line_end)

    def transform_line_to_robot_frame(self, line_world_params, robot_pose):
        return transform_line_to_robot_frame(line_world_params, robot_pose)

    def line_params_to_equation(self, line_params):
        return line_params_to_equation(line_params)

    def compute_distance_and_angle_to_line(self, robot_pose, line_robot_params):
        return compute_distance_and_angle_to_line(robot_pose, line_robot_params)

    def get_true_distance_and_angle(self, robot_pose, line_start, line_end):
        return get_true_distance_and_angle(robot_pose, line_start, line_end)
