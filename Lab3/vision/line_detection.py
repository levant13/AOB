"""
vision/line_detection.py
Phát hiện đường thẳng bằng Hough Transform và fitting
"""

import numpy as np
import cv2
import config


def detect_line_segments(edges, rho=None, theta=None, threshold=None, min_length=None, max_gap=None):
    """Detect line segments bằng HoughLinesP."""
    if rho is None:
        rho = config.HOUGH_RHO
    if theta is None:
        theta = config.HOUGH_THETA
    if threshold is None:
        threshold = config.HOUGH_THRESHOLD
    if min_length is None:
        min_length = config.HOUGH_MIN_LINE_LENGTH
    if max_gap is None:
        max_gap = config.HOUGH_MAX_LINE_GAP

    return cv2.HoughLinesP(
        edges,
        rho,
        theta,
        threshold,
        minLineLength=min_length,
        maxLineGap=max_gap
    )


def collect_line_points(lines):
    """Gom tất cả endpoint của các segment thành points Nx2."""
    if lines is None or len(lines) == 0:
        return None

    points = []
    for x1, y1, x2, y2 in np.asarray(lines).reshape(-1, 4):
        points.append([x1, y1])
        points.append([x2, y2])

    return np.asarray(points, dtype=np.float32)


def fit_single_line(points):
    """Fit một line duy nhất bằng cv2.fitLine, trả về [vx, vy, x0, y0]."""
    if points is None or len(points) < 2:
        return None

    line = cv2.fitLine(points, cv2.DIST_L2, 0, 0.01, 0.01)
    return np.asarray(line, dtype=np.float32).reshape(4)


def draw_detected_line(img, line, color=(0, 0, 255), thickness=2):
    """Vẽ fitted line lên ảnh OpenCV BGR."""
    output = img.copy()
    endpoints = _line_endpoints(line, output.shape)
    if endpoints is not None:
        pt1, pt2 = endpoints
        cv2.line(output, pt1, pt2, color, thickness)
    return output


def _line_endpoints(line, image_shape):
    if line is None:
        return None

    vx, vy, x0, y0 = map(float, np.asarray(line).reshape(4))
    height, width = image_shape[:2]
    candidates = []

    if abs(vx) > 1e-9:
        for x in (0, width - 1):
            t = (x - x0) / vx
            y = y0 + t * vy
            if 0 <= y <= height - 1:
                candidates.append((int(round(x)), int(round(y))))

    if abs(vy) > 1e-9:
        for y in (0, height - 1):
            t = (y - y0) / vy
            x = x0 + t * vx
            if 0 <= x <= width - 1:
                candidates.append((int(round(x)), int(round(y))))

    unique = []
    for point in candidates:
        if point not in unique:
            unique.append(point)

    if len(unique) < 2:
        return None

    return unique[0], unique[-1]


class LineDetector:
    """Phát hiện đường thẳng từ ảnh"""

    def __init__(self, verbose=True):
        """
        Khởi tạo detector
        
        Args:
            verbose: In log chi tiết hay không
        """
        self.verbose = verbose
        self.detected_lines = None
        self.fitted_line = None

    def detect_line_segments_hough(self, edges, rho=None, theta=None, threshold=None,
                                   min_length=None, max_gap=None):
        """
        Phát hiện các đoạn thẳng bằng HoughLinesP
        
        Args:
            edges: Binary edge image từ Canny
            rho: Distance resolution (pixels) - default từ config
            theta: Angle resolution (radians) - default từ config
            threshold: Accumulator threshold - default từ config
            min_length: Minimum line length - default từ config
            max_gap: Maximum gap between collinear segments - default từ config
            
        Returns:
            lines: Array of lines, shape (N, 1, 4) với mỗi dòng là [x1, y1, x2, y2]
            success: bool
        """
        if rho is None:
            rho = config.HOUGH_RHO
        if theta is None:
            theta = config.HOUGH_THETA
        if threshold is None:
            threshold = config.HOUGH_THRESHOLD
        if min_length is None:
            min_length = config.HOUGH_MIN_LINE_LENGTH
        if max_gap is None:
            max_gap = config.HOUGH_MAX_LINE_GAP

        try:
            lines = detect_line_segments(edges, rho, theta, threshold, min_length, max_gap)

            if lines is not None:
                self.detected_lines = lines
                if self.verbose:
                    print(f"✓ Phát hiện được {len(lines)} đoạn thẳng")
                return lines, True
            else:
                if self.verbose:
                    print("✗ Không phát hiện được đoạn thẳng nào")
                return None, False

        except Exception as e:
            if self.verbose:
                print(f"✗ Lỗi trong detect_line_segments_hough: {e}")
            return None, False

    def group_collinear_segments(self, lines, distance_threshold=None):
        """
        Gom các đoạn thẳng cùng phương thành một nhóm
        
        Args:
            lines: Array of lines shape (N, 1, 4)
            distance_threshold: Ngưỡng khoảng cách để xem 2 đoạn là cùng đường
            
        Returns:
            grouped_lines: Dict với key là line ID, value là list các indices
        """
        if distance_threshold is None:
            distance_threshold = config.COLLINEAR_DISTANCE_THRESHOLD

        if lines is None or len(lines) == 0:
            return {}

        try:
            lines = lines.reshape(-1, 4)  # Reshape từ (N, 1, 4) -> (N, 4)
            grouped = {}
            used = set()

            for i, line in enumerate(lines):
                if i in used:
                    continue

                group_id = i
                grouped[group_id] = [i]
                used.add(i)

                # So sánh với các đoạn khác
                for j in range(i + 1, len(lines)):
                    if j in used:
                        continue

                    # Tính khoảng cách giữa hai đoạn
                    dist = self._distance_between_lines(line, lines[j])

                    if dist < distance_threshold:
                        grouped[group_id].append(j)
                        used.add(j)

            if self.verbose:
                print(f"✓ Gom {len(lines)} đoạn thẳng thành {len(grouped)} nhóm")

            return grouped

        except Exception as e:
            if self.verbose:
                print(f"✗ Lỗi trong group_collinear_segments: {e}")
            return {}

    def fit_single_line_ransac(self, lines, iterations=100):
        """
        Fit một đoạn thẳng duy nhất từ nhiều đoạn bằng RANSAC
        
        Args:
            lines: Array of lines shape (N, 1, 4) hoặc (N, 4)
            iterations: Số lần iterations RANSAC
            
        Returns:
            line_params: [vx, vy, x0, y0] - vector hướng (vx, vy) và điểm trên đoạn (x0, y0)
            success: bool
        """
        if lines is None or len(lines) == 0:
            return None, False

        try:
            points = collect_line_points(lines)
            line_params = fit_single_line(points)
            self.fitted_line = line_params

            if self.verbose:
                print(f"✓ Fit thành công một đoạn thẳng duy nhất")

            return line_params, True

        except Exception as e:
            if self.verbose:
                print(f"✗ Lỗi trong fit_single_line_ransac: {e}")
            return None, False

    def fit_single_line_least_squares(self, lines):
        """
        Fit một đoạn thẳng duy nhất bằng Least Squares (Linear Regression)
        
        Args:
            lines: Array of lines shape (N, 1, 4) hoặc (N, 4)
            
        Returns:
            line_params: [vx, vy, x0, y0]
            success: bool
        """
        if lines is None or len(lines) == 0:
            return None, False

        try:
            points = collect_line_points(lines)

            # Tính mean
            x_mean = np.mean(points[:, 0])
            y_mean = np.mean(points[:, 1])

            # Tính covariance
            u = points - np.array([x_mean, y_mean])
            cov = np.dot(u.T, u) / len(u)

            # Lấy eigenvector lớn nhất
            eigenvalues, eigenvectors = np.linalg.eig(cov)
            max_idx = np.argmax(eigenvalues)
            direction = eigenvectors[:, max_idx]

            # Normalize
            direction = direction / np.linalg.norm(direction)

            # line_params: [vx, vy, x0, y0]
            line_params = np.array([direction[0], direction[1], x_mean, y_mean], dtype=np.float32)
            self.fitted_line = line_params

            if self.verbose:
                print(f"✓ Fit bằng Least Squares thành công")

            return line_params, True

        except Exception as e:
            if self.verbose:
                print(f"✗ Lỗi trong fit_single_line_least_squares: {e}")
            return None, False

    def draw_detected_lines(self, image, lines, color=(0, 255, 0), thickness=2):
        """
        Vẽ các đoạn thẳng detect được lên ảnh
        
        Args:
            image: Input image (BGR)
            lines: Array of lines shape (N, 1, 4) hoặc (N, 4)
            color: Màu vẽ (B, G, R)
            thickness: Độ dày đường vẽ
            
        Returns:
            image_with_lines: Image có các đoạn thẳng được vẽ
        """
        try:
            image_copy = image.copy()

            if lines is not None:
                if len(lines.shape) == 3:
                    lines = lines.reshape(-1, 4)

                for line in lines:
                    x1, y1, x2, y2 = map(int, line)
                    cv2.line(image_copy, (x1, y1), (x2, y2), color, thickness)

            return image_copy

        except Exception as e:
            if self.verbose:
                print(f"✗ Lỗi trong draw_detected_lines: {e}")
            return image

    def draw_fitted_line(self, image, line_params, color=(255, 0, 0), thickness=2):
        """
        Vẽ đoạn thẳng fit được lên ảnh
        
        Args:
            image: Input image (BGR)
            line_params: [vx, vy, x0, y0]
            color: Màu vẽ
            thickness: Độ dày đường vẽ
            
        Returns:
            image_with_line: Image có đoạn thẳng fit được vẽ
        """
        try:
            return draw_detected_line(image, line_params, color=color, thickness=thickness)

        except Exception as e:
            if self.verbose:
                print(f"✗ Lỗi trong draw_fitted_line: {e}")
            return image

    def _distance_between_lines(self, line1, line2):
        """
        Tính khoảng cách giữa hai đoạn thẳng
        Sử dụng trung điểm của mỗi đoạn
        """
        x1_m = (line1[0] + line1[2]) / 2
        y1_m = (line1[1] + line1[3]) / 2

        x2_m = (line2[0] + line2[2]) / 2
        y2_m = (line2[1] + line2[3]) / 2

        distance = np.sqrt((x1_m - x2_m) ** 2 + (y1_m - y2_m) ** 2)
        return distance
