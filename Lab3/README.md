# Hệ Thống Phát Hiện Đường Chuẩn Bằng CoppeliaSim và Python

Dự án này xây dựng một hệ thống mô phỏng đầy đủ để nhận diện đường chuẩn trên sàn, ước lượng khoảng cách và góc của robot so với đường, dùng dữ liệu đó để đánh giá và localization correction.

## Yêu Cầu Hệ Thống

- **Python 3.6+**
- **CoppeliaSim** (bất kỳ phiên bản gần đây nào)
- **Python Remote API** từ CoppeliaSim
- **Linux/Windows/macOS**

## Cài Đặt

### 1. Cài đặt Python packages

```bash
cd /home/ryan-le-ai/AOB/Lab3
pip install -r requirements.txt
```

### 2. Cài đặt Python Remote API từ CoppeliaSim

- Mở CoppeliaSim
- Đi tới: **Programming → Remote API → Python**
- Sao chép thư mục `python` và `sim.py` vào project hoặc đặt trong PYTHONPATH

Hoặc nếu CoppeliaSim được cài ở `/path/to/CoppeliaSim`:

```bash
export PYTHONPATH=$PYTHONPATH:/path/to/CoppeliaSim/programming/remoteApiBindings/python/python
```

### 3. Tạo Scene trong CoppeliaSim

**Các object cần tạo trong scene:**

1. **Floor** (Cuboid)
   - Kích thước: 4m x 4m x 0.01m
   - Màu: Xám hoặc Xanh nhạt
   - Tên: `Floor`

2. **LineReference** (Cuboid - đường chuẩn)
   - Kích thước: 3-6m dài × 0.02-0.05m rộng × 0.001-0.01m cao
   - Màu: Trắng hoặc Đỏ (tương phản với floor)
   - Vị trí: Nằm trên floor, ví dụ từ (0, -3, 0.01) đến (0, 3, 0.01)
   - Tên: `LineReference`

3. **Robot** (chọn một trong các loại)
   - Chọn: **Pioneer P3DX** hoặc **TurtleBot** hoặc một robot tùy chỉnh
   - Tên: `PioneerP3DX` (hoặc theo config)
   - Đặt ở một vị trí tùy ý ban đầu

4. **Vision Sensor** (Camera)
   - Gắn vào **phía trước robot** hoặc **trên robot nhìn xuống**
   - Độ phân giải: 640×480
   - FOV: 60°
   - Tên: `Vision_Sensor`

**Bước chi tiết để tạo scene:**

1. Mở CoppeliaSim
2. Tạo một scene mới
3. **Tạo Floor:**
   - Menu: **Add → Primitive shape → Cuboid**
   - Size: (4, 4, 0.01)
   - Color: Xám
   - Name: `Floor`

4. **Tạo LineReference:**
   - Menu: **Add → Primitive shape → Cuboid**
   - Size: (0.02, 3, 0.01)
   - Position: (0, 0, 0.01)
   - Color: Trắng
   - Name: `LineReference`

5. **Thêm Robot:**
   - Nếu muốn dùng Pioneer: **Add → Reference Models → Robots → Mobile Robots → Pioneer P3DX**
   - Hoặc tạo một robot tùy chỉnh bằng cách ghép các cuboid

6. **Thêm Vision Sensor (Camera):**
   - Menu: **Add → Non-model objects → Vision Sensor**
   - Properties:
     - Resolution: 640 × 480
     - Field of view angle: 60°
     - Far clipping plane: 10m
   - Gắn vào robot: Drag-drop Vision Sensor lên robot hoặc thiết lập parent
   - Name: `Vision_Sensor`

7. **Lưu scene** với tên ví dụ: `line_detection_scene.ttt`

## Cấu Hình (config.py)

Mở file `config.py` và cập nhật các tham số:

```python
# Object names
ROBOT_NAME = "PioneerP3DX"          # Tên robot trong scene
VISION_SENSOR_NAME = "Vision_Sensor"  # Tên camera
LINE_OBJECT_NAME = "LineReference"    # Tên line object

# Line reference coordinates
LINE_START_POINT = [0.0, -3.0, 0.01]  # [x, y, z]
LINE_END_POINT = [0.0, 3.0, 0.01]      # [x, y, z]

# Camera parameters
CAMERA_WIDTH = 640
CAMERA_HEIGHT = 480
CAMERA_FOV = 60.0  # degrees
CAMERA_HEIGHT_FROM_GROUND = 0.15  # meters

# Image processing
CANNY_THRESHOLD1 = 50
CANNY_THRESHOLD2 = 150
HOUGH_THRESHOLD = 30

# Test parameters
TEST_DISTANCES = [0.1, 0.3, 0.6, 1.0]
TEST_ANGLES = [-30, -15, 0, 15, 30]
TEST_POSITIONS_ALONG_LINE = 5
```

## Chạy Hệ Thống

### Bước 1: Mở CoppeliaSim và Scene

```bash
# CoppeliaSim phải chạy và scene phải được mở sẵn
# VD: coppeliaSimHeadless /path/to/line_detection_scene.ttt
```

### Bước 2: Chạy Python Script

```bash
cd /home/ryan-le-ai/AOB/Lab3
python main.py
```

Script sẽ:
1. Kết nối tới CoppeliaSim
2. Lấy các handles của objects
3. Bắt đầu simulation
4. Chạy toàn bộ các test positions
5. Xử lý ảnh và phát hiện đường
6. Tính toán distance/angle
7. Ghi log dữ liệu
8. Tạo các biểu đồ
9. Đóng simulation

## Cấu Trúc Dự Án

```
project/
├── main.py                  # File chạy chính
├── config.py               # Cấu hình tất cả tham số
├── requirements.txt        # Python dependencies

├── coppelia/               # Module kết nối CoppeliaSim
│   ├── __init__.py
│   ├── connection.py       # Kết nối Remote API
│   ├── sensors.py          # Đọc sensor (camera, pose)
│   └── robot_control.py    # Điều khiển robot

├── vision/                 # Module xử lý ảnh & phát hiện
│   ├── __init__.py
│   ├── preprocessing.py    # Làm mờ, Canny, v.v.
│   ├── line_detection.py   # HoughLines, fitting
│   ├── calibration.py      # Chuyển pixel↔meter
│   └── pose_estimation.py  # Tính distance/angle

├── experiment/             # Module thí nghiệm
│   ├── __init__.py
│   ├── test_positions.py   # Sinh test positions
│   ├── data_logger.py      # Ghi CSV log
│   └── metrics.py          # Tính metrics (error, rate)

├── plotting/               # Module vẽ biểu đồ
│   ├── __init__.py
│   └── plot_results.py     # Vẽ plots từ CSV

└── outputs/                # Thư mục output
    ├── images/             # Ảnh debug & detection
    ├── logs/               # CSV log files
    └── plots/              # Biểu đồ PNG
```

## Kết Quả Đầu Ra

Sau khi chạy, bạn sẽ nhận được:

### 1. File CSV Log
- **outputs/logs/detection_log.csv**
- Chứa: frame_id, robot_pose, distance_true/measured, angle_true/measured, detection_success, ...

### 2. Ảnh Debug
- **outputs/images/debug_frame_*.png** - Ảnh gốc + edge detection
- **outputs/images/detection_frame_*.png** - Ảnh có line detect được vẽ lên

### 3. Biểu Đồ
- **distance_error_over_time.png** - Sai số khoảng cách theo thời gian
- **angle_error_over_time.png** - Sai số góc theo thời gian
- **detection_success_status.png** - Trạng thái phát hiện (success/fail)
- **distance_error_histogram.png** - Phân bố sai số khoảng cách
- **angle_error_histogram.png** - Phân bố sai số góc
- **measured_vs_true.png** - So sánh measured vs true values

### 4. Report trong Console
- Detection success rate
- Mean, std, min, max, RMSE của errors
- Summary statistics

## Lab 3: Pipeline Chính Hiện Tại

Project hiện dùng **CoppeliaSim ZeroMQ Remote API**, không dùng legacy `sim.py`.
Distance case được ghi vào:

```text
outputs/logs/distance_case_log.csv
```

Angle case được ghi vào:

```text
outputs/logs/angle_case_log.csv
```

`detection_log.csv` là pipeline cũ và không còn dùng cho distance plot.

### 1. Lấy ảnh từ Vision Sensor bằng ZeroMQ

File: `coppelia/sensors.py`

```python
def get_vision_image(sim, vision_sensor):
    # Render sensor nếu CoppeliaSim yêu cầu
    try:
        sim.handleVisionSensor(vision_sensor)
    except Exception:
        pass

    # ZeroMQ Remote API
    raw_img, resolution = sim.getVisionSensorImg(vision_sensor)

    width, height = int(resolution[0]), int(resolution[1])
    flat = np.asarray(raw_img, dtype=np.uint8).reshape(-1)

    # Convert buffer sang RGB image
    image_rgb = flat.reshape((height, width, 3))

    if config.VISION_SENSOR_FLIP_VERTICAL:
        image_rgb = cv2.flip(image_rgb, 0)

    # OpenCV dùng BGR
    return cv2.cvtColor(image_rgb, cv2.COLOR_RGB2BGR)
```

### 2. Tiền xử lý ảnh

File: `vision/preprocessing.py`

```python
def to_gray(img_bgr):
    return cv2.cvtColor(img_bgr, cv2.COLOR_BGR2GRAY)


def gaussian_blur(gray):
    return cv2.GaussianBlur(gray, config.BLUR_KERNEL_SIZE, 0)


def canny_edges(blur):
    return cv2.Canny(
        blur,
        config.CANNY_THRESHOLD1,
        config.CANNY_THRESHOLD2
    )
```

### 3. Phát hiện line bằng Hough Transform và fitLine

File: `vision/line_detection.py`

```python
def detect_line_segments(edges):
    return cv2.HoughLinesP(
        edges,
        config.HOUGH_RHO,
        config.HOUGH_THETA,
        config.HOUGH_THRESHOLD,
        minLineLength=config.HOUGH_MIN_LINE_LENGTH,
        maxLineGap=config.HOUGH_MAX_LINE_GAP
    )


def collect_line_points(lines):
    if lines is None or len(lines) == 0:
        return None

    points = []
    for x1, y1, x2, y2 in np.asarray(lines).reshape(-1, 4):
        points.append([x1, y1])
        points.append([x2, y2])

    return np.asarray(points, dtype=np.float32)


def fit_single_line(points):
    if points is None or len(points) < 2:
        return None

    line = cv2.fitLine(points, cv2.DIST_L2, 0, 0.01, 0.01)
    return np.asarray(line, dtype=np.float32).reshape(4)
```

### 4. Phương trình line `ax + by + c = 0`

File: `vision/pose_estimation.py`

```python
def line_params_to_equation(line_params):
    # line_params = [vx, vy, x0, y0]
    vx, vy, x0, y0 = map(float, line_params)

    a = -vy
    b = vx
    c = vy * x0 - vx * y0

    return a, b, c
```

### 5. Transform reference line từ world frame sang robot frame

File: `vision/pose_estimation.py`

```python
def transform_line_to_robot_frame(line_world_params, robot_pose):
    vx, vy, x0, y0 = map(float, line_world_params)
    robot_pos = np.asarray(robot_pose["position"][:2], dtype=float)
    robot_yaw = float(robot_pose["orientation"][2])

    cos_yaw = np.cos(robot_yaw)
    sin_yaw = np.sin(robot_yaw)

    # World -> robot
    point_rel = np.array([x0, y0]) - robot_pos
    x0_robot = point_rel[0] * cos_yaw + point_rel[1] * sin_yaw
    y0_robot = -point_rel[0] * sin_yaw + point_rel[1] * cos_yaw

    vx_robot = vx * cos_yaw + vy * sin_yaw
    vy_robot = -vx * sin_yaw + vy * cos_yaw

    norm = np.hypot(vx_robot, vy_robot)
    return np.array([
        vx_robot / norm,
        vy_robot / norm,
        x0_robot,
        y0_robot
    ])
```

### 6. Tính distance và angle trong robot frame

File: `vision/pose_estimation.py`

```python
def compute_distance_and_angle_to_line(robot_pose, line_robot_params):
    vx, vy, x0, y0 = map(float, line_robot_params)

    # ax + by + c = 0
    a = -vy
    b = vx
    c = vy * x0 - vx * y0

    # Robot ở gốc robot frame: (0, 0)
    signed_distance = c / max(np.hypot(a, b), 1e-9)
    distance = abs(signed_distance)

    # Góc line trong robot frame
    angle = np.arctan2(vy, vx)
    angle = normalize_line_angle_rad(angle)

    return {
        "distance": distance,
        "signed_distance": signed_distance,
        "angle": angle,
        "angle_deg": float(np.degrees(angle)),
    }
```

### 7. EMA smoothing cho measured distance

Project hiện dùng **EMA - Exponential Moving Average**, không dùng Kalman Filter.

File: `experiment/filtering.py`

```python
class EMAFilter:
    """
    x_filtered(k) = alpha*x(k) + (1-alpha)*x_filtered(k-1)
    """

    def __init__(self, alpha=0.3):
        self.alpha = alpha
        self.value = None

    def update(self, measured):
        if measured is None:
            return self.value

        measured = float(measured)
        if self.value is None:
            self.value = measured
        else:
            self.value = self.alpha * measured + (1.0 - self.alpha) * self.value

        return self.value

    def reset(self):
        self.value = None
```

### 8. Distance case: true, measured, filtered

File: `experiment/distance_case_runner.py`

```python
def capture_and_log(self, frame_id, test_distance):
    robot_pose = self._get_robot_pose()
    image_result = self._detect_image_line(frame_id)

    # Ground truth trong robot frame
    metric = self._compute_robot_frame_metric(robot_pose)
    true_distance = metric["distance"]

    # Mô phỏng nhiễu đo
    noise = np.random.normal(0, 0.015)
    measured_distance = true_distance + noise

    # Làm mượt bằng EMA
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
```

### 9. File log và biểu đồ

Distance log:

```text
outputs/logs/distance_case_log.csv
```

Các cột chính:

```text
frame_id,true_distance,measured_distance,filtered_distance,distance_error
```

Plots:

```text
outputs/plots/distance_comparison.png
outputs/plots/angle_comparison.png
outputs/plots/distance_time_series.png
outputs/plots/distance_time_series_frames_START_END.png
```

Lệnh kiểm tra nhanh metric:

```bash
.venv/bin/python - <<'PY'
from experiment.metrics import MetricsCalculator
m = MetricsCalculator("outputs/logs/distance_case_log.csv", verbose=False)
print(m.calculate_distance_filter_statistics())
PY
```

## Xử Lý Lỗi

### Lỗi: "Không thể kết nối tới CoppeliaSim"
- Kiểm tra CoppeliaSim đang chạy
- Kiểm tra port 19999 không bị block
- Đảm bảo Python API được import đúng cách

### Lỗi: "Không tìm thấy object"
- Kiểm tra tên object trong scene khớp với `config.py`
- Cú pháp: tên phải chính xác, có/không space, case-sensitive
- Mở scene trong CoppeliaSim, chuột phải vào object → Rename

### Lỗi: "Không lấy được ảnh từ camera"
- Kiểm tra Vision Sensor đã được thêm vào scene
- Kiểm tra camera không bị che chắn
- Kiểm tra tên Vision Sensor trong config

### Không phát hiện được line
- Tăng độ tương phản: thay đổi màu line/floor
- Điều chỉnh Canny thresholds: `CANNY_THRESHOLD1`, `CANNY_THRESHOLD2`
- Điều chỉnh HoughLines parameters

## Mở Rộng

### Thêm Laser Scanner
1. Tạo một "Ray-based laser" trong CoppeliaSim
2. Thêm `sensor/laser.py` để đọc laser data
3. Sửa `main.py` để xử lý laser points thay vì ảnh

### Thêm IMU/Compass
1. Thêm object IMU trong scene
2. Đọc IMU data qua Remote API
3. Kết hợp với vision để cải thiện localization

### Huấn luyện Neural Network
1. Lưu dữ liệu training (ảnh + ground truth distance/angle)
2. Huấn luyện CNN để dự đoán distance/angle trực tiếp từ ảnh
3. So sánh CNN vs classical CV approach

## Tài Liệu Tham Khảo

- **CoppeliaSim**: http://www.coppeliarobotics.com/
- **OpenCV**: https://docs.opencv.org/
- **NumPy**: https://numpy.org/
- **Matplotlib**: https://matplotlib.org/

## Giấy Phép

MIT License - Tự do sử dụng và sửa đổi

## Tác Giả

Phát triển cho Lab 3 - Robot Perception & Localization

---

## Cheat Sheet - Lệnh Nhanh

```bash
# Cài đặt dependencies
pip install -r requirements.txt

# Chạy chính thức
python main.py

# Chỉ sinh dữ liệu (không vẽ plot)
python main.py  # Sửa main.py, comment hàm generate_plots()

# Vẽ lại plot từ log cũ
python -c "from plotting.plot_results import ResultsPlotter; ResultsPlotter('outputs/logs/detection_log.csv').generate_all_plots()"

# Xem CSV log
cat outputs/logs/detection_log.csv | head -20

# Đếm số frame thành công
grep ",1$" outputs/logs/detection_log.csv | wc -l
```

---

**Version: 1.0**  
**Last Updated: 2026-05-02**
