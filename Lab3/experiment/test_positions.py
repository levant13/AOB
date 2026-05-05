"""
experiment/test_positions.py
Sinh danh sách các vị trí test cho robot
"""

import numpy as np
import config


class TestPositionGenerator:
    """Sinh các vị trí test cho robot"""

    def __init__(self, line_start=None, line_end=None, verbose=True):
        """
        Khởi tạo generator
        
        Args:
            line_start: [x, y, z] - điểm đầu line trong world
            line_end: [x, y, z] - điểm cuối line trong world
            verbose: In log hay không
        """
        self.line_start = np.array(line_start[:2]) if line_start else np.array(config.LINE_START_POINT[:2])
        self.line_end = np.array(line_end[:2]) if line_end else np.array(config.LINE_END_POINT[:2])
        self.verbose = verbose

        # Tính toán thông tin line
        self.line_direction = self.line_end - self.line_start
        self.line_length = np.linalg.norm(self.line_direction)
        self.line_direction_normalized = self.line_direction / self.line_length

        # Vector vuông góc với line
        self.line_perpendicular = np.array([-self.line_direction_normalized[1], self.line_direction_normalized[0]])

        if self.verbose:
            print(f"✓ Test Position Generator initialized")
            print(f"  - Line from {self.line_start} to {self.line_end}")
            print(f"  - Line length: {self.line_length:.2f} m")

    def generate_test_positions(self):
        """
        Sinh tất cả các vị trí test
        
        Returns:
            test_positions: list của dicts, mỗi dict chứa:
                - 'position': [x, y, z]
                - 'orientation': [alpha, beta, gamma]
                - 'distance_true': khoảng cách thật
                - 'angle_true': góc thật
                - 'test_type': loại test
        """
        positions = []

        # Test 1: Các khoảng cách khác nhau, robot vuông góc với line
        positions.extend(self._generate_perpendicular_tests())

        # Test 2: Các góc khác nhau, robot ở khoảng cách cố định
        positions.extend(self._generate_angle_tests())

        # Test 3: Robot di chuyển dọc theo line
        positions.extend(self._generate_along_line_tests())

        if self.verbose:
            print(f"✓ Sinh được {len(positions)} vị trí test")

        return positions

    def generate_control_cases(self, start_z=None):
        """
        Sinh 14 control cases cho robot chạy bằng bánh xe.

        Mỗi case có:
            case_name, type, target_distance, target_angle,
            left_vel, right_vel, duration,
            start_position, start_orientation
        """
        if start_z is None:
            start_z = config.START_POSITION[2]

        cases = []
        cases.extend(self._generate_distance_control_cases(start_z))
        cases.extend(self._generate_angle_control_cases(start_z))
        cases.extend(self._generate_along_line_control_cases(start_z))

        if self.verbose:
            print(f"✓ Sinh được {len(cases)} control cases")

        return cases

    def _generate_distance_control_cases(self, start_z):
        cases = []
        line_midpoint = self.line_start + 0.5 * self.line_direction
        line_angle = np.arctan2(
            self.line_direction_normalized[1],
            self.line_direction_normalized[0]
        )

        for distance in config.TEST_DISTANCES:
            robot_pos = line_midpoint + distance * self.line_perpendicular
            cases.append({
                'case_name': f'distance_{distance:.1f}',
                'type': 'distance',
                'target_distance': float(distance),
                'target_angle': 0.0,
                'true_distance': float(distance),
                'true_angle': 0.0,
                'left_vel': config.CONTROL_STRAIGHT_LEFT_VEL,
                'right_vel': config.CONTROL_STRAIGHT_RIGHT_VEL,
                'duration': config.CASE_DURATION_MAX,
                'start_position': [float(robot_pos[0]), float(robot_pos[1]), start_z],
                'start_orientation': [0.0, 0.0, float(line_angle)],
            })

        return cases

    def _generate_angle_control_cases(self, start_z):
        cases = []
        fixed_distance = config.ANGLE_TEST_DISTANCE
        line_midpoint = self.line_start + 0.5 * self.line_direction
        robot_pos = line_midpoint + fixed_distance * self.line_perpendicular
        line_angle = np.arctan2(
            self.line_direction_normalized[1],
            self.line_direction_normalized[0]
        )

        for angle_deg in config.TEST_ANGLES:
            target_angle_rad = np.radians(angle_deg)
            robot_yaw = self._normalize_angle(line_angle - target_angle_rad)
            cases.append({
                'case_name': f'angle_{angle_deg:+d}',
                'type': 'angle',
                'target_distance': float(fixed_distance),
                'target_angle': float(angle_deg),
                'true_distance': float(fixed_distance),
                'true_angle': float(angle_deg),
                'left_vel': config.CONTROL_SLOW_LEFT_VEL,
                'right_vel': config.CONTROL_SLOW_RIGHT_VEL,
                'duration': config.CASE_DURATION_MAX,
                'start_position': [float(robot_pos[0]), float(robot_pos[1]), start_z],
                'start_orientation': [0.0, 0.0, float(robot_yaw)],
            })

        return cases

    def _generate_along_line_control_cases(self, start_z):
        cases = []
        line_midpoint = self.line_start + 0.5 * self.line_direction
        line_angle = np.arctan2(
            self.line_direction_normalized[1],
            self.line_direction_normalized[0]
        )
        distance = config.ALONG_LINE_DISTANCE

        for position_along in config.POSITIONS_ALONG_LINE:
            line_point = line_midpoint + position_along * self.line_direction_normalized
            robot_pos = line_point + distance * self.line_perpendicular
            cases.append({
                'case_name': f'along_line_{position_along:+.1f}',
                'type': 'along_line',
                'target_distance': float(distance),
                'target_angle': 0.0,
                'true_distance': float(distance),
                'true_angle': 0.0,
                'position_along_line': float(position_along),
                'left_vel': config.CONTROL_STRAIGHT_LEFT_VEL,
                'right_vel': config.CONTROL_STRAIGHT_RIGHT_VEL,
                'duration': config.CASE_DURATION_MAX,
                'start_position': [float(robot_pos[0]), float(robot_pos[1]), start_z],
                'start_orientation': [0.0, 0.0, float(line_angle)],
            })

        return cases

    @staticmethod
    def _normalize_angle(angle):
        while angle > np.pi:
            angle -= 2 * np.pi
        while angle < -np.pi:
            angle += 2 * np.pi
        return angle

    def _generate_perpendicular_tests(self):
        """Robot ở các khoảng cách khác nhau, vuông góc với line"""
        positions = []

        distances = config.TEST_DISTANCES
        # Chọn một vị trí trên line làm điểm tham chiếu (middle)
        line_midpoint = self.line_start + 0.5 * self.line_direction

        for distance in distances:
            # Robot ở bên phải line
            robot_pos = line_midpoint + distance * self.line_perpendicular
            robot_ori = [0, 0, 0]  # Hướng song song với line

            positions.append({
                'position': [robot_pos[0], robot_pos[1], 0.05],
                'orientation': robot_ori,
                'distance_true': distance,
                'angle_true': 0,
                'test_type': 'perpendicular_right'
            })

            # Robot ở bên trái line
            robot_pos = line_midpoint - distance * self.line_perpendicular
            positions.append({
                'position': [robot_pos[0], robot_pos[1], 0.05],
                'orientation': robot_ori,
                'distance_true': -distance,
                'angle_true': 0,
                'test_type': 'perpendicular_left'
            })

        return positions

    def _generate_angle_tests(self):
        """Robot ở các góc khác nhau so với line"""
        positions = []

        angles = config.TEST_ANGLES  # degrees
        # Khoảng cách cố định
        fixed_distance = 0.3
        line_midpoint = self.line_start + 0.5 * self.line_direction

        for angle_deg in angles:
            angle_rad = np.radians(angle_deg)

            # Vị trí robot: ở bên phải line
            robot_pos = line_midpoint + fixed_distance * self.line_perpendicular

            # Hướng robot: angle_deg so với hướng line
            line_angle = np.arctan2(self.line_direction_normalized[1], self.line_direction_normalized[0])
            robot_yaw = line_angle + angle_rad

            # Normalize yaw to [-pi, pi]
            while robot_yaw > np.pi:
                robot_yaw -= 2 * np.pi
            while robot_yaw < -np.pi:
                robot_yaw += 2 * np.pi

            positions.append({
                'position': [robot_pos[0], robot_pos[1], 0.05],
                'orientation': [0, 0, robot_yaw],
                'distance_true': fixed_distance,
                'angle_true': angle_rad,
                'test_type': f'angle_{angle_deg}deg'
            })

        return positions

    def _generate_along_line_tests(self):
        """Robot di chuyển dọc theo line"""
        positions = []

        num_positions = config.TEST_POSITIONS_ALONG_LINE
        distance_offset = 0.1  # Robot ở cách line 0.1m

        for i in range(num_positions):
            # Vị trí trên line
            t = i / (num_positions - 1) if num_positions > 1 else 0.5
            line_point = self.line_start + t * self.line_direction

            # Vị trí robot: ở bên phải line
            robot_pos = line_point + distance_offset * self.line_perpendicular

            # Hướng robot: song song với line
            line_angle = np.arctan2(self.line_direction_normalized[1], self.line_direction_normalized[0])

            positions.append({
                'position': [robot_pos[0], robot_pos[1], 0.05],
                'orientation': [0, 0, line_angle],
                'distance_true': distance_offset,
                'angle_true': 0,
                'test_type': f'along_line_{i}'
            })

        return positions

    def estimate_line_point_in_image(self, robot_pose, camera_height=None):
        """
        Ước lượng vị trí của line trong ảnh camera
        (đơn giản: giả sử camera top-down)
        
        Args:
            robot_pose: dict với 'position' và 'orientation'
            camera_height: Chiều cao camera từ ground
            
        Returns:
            dict với thông tin line trong image
        """
        if camera_height is None:
            camera_height = config.CAMERA_HEIGHT_FROM_GROUND

        # Đơn giản: giả sử camera nhìn xuống
        # Tính vị trí line so với robot
        robot_pos = np.array(robot_pose['position'][:2])

        # Vector từ robot tới line_start
        vec_to_start = self.line_start - robot_pos
        vec_to_end = self.line_end - robot_pos

        return {
            'line_start_relative': vec_to_start,
            'line_end_relative': vec_to_end,
        }
