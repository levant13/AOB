# Lab 3: Định Vị Robot Bằng Thị Giác Trong CoppeliaSim

Project sử dụng **Python**, **OpenCV** và **CoppeliaSim ZeroMQ Remote API** để nhận diện reference line bằng Vision Sensor, sau đó tính khoảng cách và góc của robot so với line.

## 1. Kết nối CoppeliaSim bằng ZeroMQ Remote API

File: `coppelia/connection.py`

```python
from coppeliasim_zmqremoteapi_client import RemoteAPIClient
import config


class CoppeliaConnection:
    def __init__(self):
        self.client = None
        self.sim = None

    def connect(self):
        # Kết nối tới ZeroMQ Remote API server của CoppeliaSim
        self.client = RemoteAPIClient(
            host=config.COPPELIA_IP,
            port=config.COPPELIA_PORT
        )

        # Lấy object sim từ CoppeliaSim
        self.sim = self.client.require("sim")

        return self.sim
```

## 2. Nhận ảnh từ Vision Sensor

File: `coppelia/sensors.py`

```python
import numpy as np
import cv2
import config


def get_vision_image(sim, vision_sensor):
    """
    Lấy ảnh từ Vision Sensor bằng ZeroMQ Remote API.
    Trả về ảnh OpenCV BGR.
    """

    # Render sensor nếu CoppeliaSim yêu cầu
    try:
        sim.handleVisionSensor(vision_sensor)
    except Exception:
        pass

    # ZeroMQ Remote API
    raw_img, resolution = sim.getVisionSensorImg(vision_sensor)

    width, height = int(resolution[0]), int(resolution[1])

    # Convert buffer/list sang numpy uint8
    if isinstance(raw_img, (bytes, bytearray, memoryview)):
        flat = np.frombuffer(raw_img, dtype=np.uint8)
    else:
        flat = np.asarray(raw_img, dtype=np.uint8).reshape(-1)

    # Reshape thành ảnh RGB
    image_rgb = flat.reshape((height, width, 3))

    # Ảnh từ CoppeliaSim có thể bị ngược theo trục dọc
    if config.VISION_SENSOR_FLIP_VERTICAL:
        image_rgb = cv2.flip(image_rgb, 0)

    # OpenCV dùng BGR
    image_bgr = cv2.cvtColor(image_rgb, cv2.COLOR_RGB2BGR)

    return image_bgr
```

## 3. Tiền xử lý ảnh

File: `vision/preprocessing.py`

```python
import cv2
import config


def to_gray(img_bgr):
    # Chuyển ảnh BGR sang grayscale
    return cv2.cvtColor(img_bgr, cv2.COLOR_BGR2GRAY)


def gaussian_blur(gray):
    # Làm mờ ảnh để giảm nhiễu
    return cv2.GaussianBlur(gray, config.BLUR_KERNEL_SIZE, 0)


def canny_edges(blur):
    # Phát hiện biên bằng Canny
    return cv2.Canny(
        blur,
        config.CANNY_THRESHOLD1,
        config.CANNY_THRESHOLD2
    )
```

## 4. Phát hiện đường thẳng bằng Hough Transform

File: `vision/line_detection.py`

```python
import numpy as np
import cv2
import config


def detect_line_segments(edges):
    # Phát hiện các đoạn thẳng bằng HoughLinesP
    return cv2.HoughLinesP(
        edges,
        config.HOUGH_RHO,
        config.HOUGH_THETA,
        config.HOUGH_THRESHOLD,
        minLineLength=config.HOUGH_MIN_LINE_LENGTH,
        maxLineGap=config.HOUGH_MAX_LINE_GAP
    )


def collect_line_points(lines):
    # Gom endpoints của các đoạn line thành tập điểm
    if lines is None or len(lines) == 0:
        return None

    points = []
    for x1, y1, x2, y2 in np.asarray(lines).reshape(-1, 4):
        points.append([x1, y1])
        points.append([x2, y2])

    return np.asarray(points, dtype=np.float32)


def fit_single_line(points):
    """
    Fit một line duy nhất bằng cv2.fitLine.
    Kết quả: [vx, vy, x0, y0]
    """
    if points is None or len(points) < 2:
        return None

    line = cv2.fitLine(points, cv2.DIST_L2, 0, 0.01, 0.01)
    return np.asarray(line, dtype=np.float32).reshape(4)
```

## 5. Chuyển line về phương trình ax + by + c = 0

File: `vision/pose_estimation.py`

```python
import numpy as np


def line_params_to_equation(line_params):
    """
    Chuyển line [vx, vy, x0, y0] sang phương trình:
        ax + by + c = 0

    Với:
        a = -vy
        b = vx
        c = vy*x0 - vx*y0
    """

    vx, vy, x0, y0 = map(float, line_params)

    a = -vy
    b = vx
    c = vy * x0 - vx * y0

    return a, b, c
```

## 6. Chuyển reference line từ world frame sang robot frame

File: `vision/pose_estimation.py`

```python
def build_world_line_params(line_start, line_end):
    """
    Tạo line params [vx, vy, x0, y0] trong world frame.
    """

    start = np.asarray(line_start[:2], dtype=float)
    end = np.asarray(line_end[:2], dtype=float)

    direction = end - start
    direction /= np.linalg.norm(direction)

    return np.array([
        direction[0],
        direction[1],
        start[0],
        start[1]
    ], dtype=float)


def transform_line_to_robot_frame(line_world_params, robot_pose):
    """
    Biến đổi line từ world frame sang robot frame.
    Robot frame: robot ở gốc, trục x là hướng tiến.
    """

    vx, vy, x0, y0 = map(float, line_world_params)

    robot_pos = np.asarray(robot_pose["position"][:2], dtype=float)
    robot_yaw = float(robot_pose["orientation"][2])

    cos_yaw = np.cos(robot_yaw)
    sin_yaw = np.sin(robot_yaw)

    # Transform điểm trên line
    point_rel = np.array([x0, y0]) - robot_pos

    x0_robot = point_rel[0] * cos_yaw + point_rel[1] * sin_yaw
    y0_robot = -point_rel[0] * sin_yaw + point_rel[1] * cos_yaw

    # Transform vector hướng line
    vx_robot = vx * cos_yaw + vy * sin_yaw
    vy_robot = -vx * sin_yaw + vy * cos_yaw

    norm = np.hypot(vx_robot, vy_robot)
    vx_robot /= norm
    vy_robot /= norm

    return np.array([vx_robot, vy_robot, x0_robot, y0_robot], dtype=float)
```

## 7. Tính khoảng cách và góc từ robot đến line

File: `vision/pose_estimation.py`

```python
def normalize_angle_rad(angle):
    # Normalize góc về [-pi, pi]
    return (float(angle) + np.pi) % (2.0 * np.pi) - np.pi


def normalize_line_angle_rad(angle):
    """
    Line không có hướng, nên 0° và 180° là cùng một đường.
    Normalize về [-pi/2, pi/2].
    """

    angle = normalize_angle_rad(angle)

    if angle > np.pi / 2.0:
        angle -= np.pi
    elif angle < -np.pi / 2.0:
        angle += np.pi

    return angle


def compute_distance_and_angle_to_line(robot_pose, line_robot_params):
    """
    Tính khoảng cách và góc giữa robot và line trong robot frame.
    """

    vx, vy, x0, y0 = map(float, line_robot_params)

    # Phương trình line: ax + by + c = 0
    a = -vy
    b = vx
    c = vy * x0 - vx * y0

    # Robot nằm tại gốc robot frame: (0, 0)
    signed_distance = c / max(np.hypot(a, b), 1e-9)

    # Khoảng cách không âm
    distance = abs(signed_distance)

    # Góc của line trong robot frame
    angle = np.arctan2(vy, vx)
    angle = normalize_line_angle_rad(angle)

    return {
        "distance": distance,
        "signed_distance": signed_distance,
        "angle": angle,
        "angle_deg": float(np.degrees(angle)),
    }
```

## 8. Hàm tính ground truth distance và angle

File: `vision/pose_estimation.py`

```python
def get_true_distance_and_angle(robot_pose, line_start, line_end):
    """
    Tính khoảng cách và góc thật từ robot đến reference line.
    """

    # Line trong world frame
    line_world = build_world_line_params(line_start, line_end)

    # Đưa line về robot frame
    line_robot = transform_line_to_robot_frame(line_world, robot_pose)

    # Tính distance và angle trong robot frame
    result = compute_distance_and_angle_to_line(robot_pose, line_robot)

    return result
```

## 9. Bộ lọc làm mượt dữ liệu EMA

Trong project hiện tại dùng **EMA - Exponential Moving Average**, không dùng Kalman Filter.

File: `experiment/filtering.py`

```python
class EMAFilter:
    """
    Exponential Moving Average:

        x_filtered(k) = alpha*x(k)
                        + (1 - alpha)*x_filtered(k-1)
    """

    def __init__(self, alpha=0.3):
        self.alpha = alpha
        self.value = None

    def update(self, measured):
        if measured is None:
            return self.value

        measured = float(measured)

        # Frame đầu tiên: filtered = measured
        if self.value is None:
            self.value = measured
        else:
            self.value = (
                self.alpha * measured
                + (1.0 - self.alpha) * self.value
            )

        return self.value

    def reset(self):
        self.value = None
```

## 10. Áp dụng đo distance, thêm nhiễu và smoothing

File: `experiment/distance_case_runner.py`

```python
def capture_and_log(self, frame_id, test_distance):
    # Lấy pose robot hiện tại
    robot_pose = self._get_robot_pose()

    # Kiểm tra camera có phát hiện line không
    image_result = self._detect_image_line(frame_id)

    # Tính metric thật từ reference line trong world frame
    metric = self._compute_robot_frame_metric(robot_pose)

    true_distance = metric["distance"]

    # Thêm nhiễu Gaussian để mô phỏng sai số đo
    noise = np.random.normal(0, 0.015)
    measured_distance = true_distance + noise

    # Làm mượt bằng EMA
    filtered_distance = self.distance_filter.update(measured_distance)

    # Ghi log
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

    return {
        "true_distance": true_distance,
        "measured_distance": measured_distance,
        "filtered_distance": filtered_distance,
    }
```

## 11. Pipeline xử lý chính rút gọn

```python
# 1. Lấy ảnh từ Vision Sensor
image_bgr = get_vision_image(sim, vision_sensor)

# 2. Tiền xử lý ảnh
gray = to_gray(image_bgr)
blur = gaussian_blur(gray)
edges = canny_edges(blur)

# 3. Phát hiện line trong ảnh
segments = detect_line_segments(edges)
points = collect_line_points(segments)
image_line = fit_single_line(points)

# 4. Lấy pose robot trong world frame
robot_pose = {
    "position": sim.getObjectPosition(robot_handle, -1),
    "orientation": sim.getObjectOrientation(robot_handle, -1),
}

# 5. Tính distance/angle từ robot đến reference line
metric = get_true_distance_and_angle(
    robot_pose,
    config.LINE_START_POINT,
    config.LINE_END_POINT
)

true_distance = metric["distance"]
true_angle_deg = metric["angle_deg"]

# 6. Mô phỏng measured distance có nhiễu
measured_distance = true_distance + np.random.normal(0, 0.015)

# 7. Làm mượt bằng EMA
filtered_distance = distance_filter.update(measured_distance)
```

## 12. Output chính

Distance log:

```text
outputs/logs/distance_case_log.csv
```

Các cột quan trọng:

```text
frame_id
test_distance
true_distance
measured_distance
filtered_distance
distance_error
detection_success
image_line_distance_px
image_line_angle_deg
```

Plot:

```text
outputs/plots/distance_comparison.png
outputs/plots/angle_comparison.png
outputs/plots/distance_time_series.png
outputs/plots/distance_time_series_frames_START_END.png
```

## 13. Kiểm tra metric

```bash
.venv/bin/python - <<'PY'
from experiment.metrics import MetricsCalculator

m = MetricsCalculator("outputs/logs/distance_case_log.csv", verbose=False)
print(m.calculate_distance_filter_statistics())
PY
```

