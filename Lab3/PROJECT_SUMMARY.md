# PROJECT SUMMARY - Tóm Tắt Dự Án

## 📋 Overview

Hệ thống Line Detection bằng CoppeliaSim + Python + OpenCV

**Mục tiêu:** Phát hiện đường chuẩn trên sàn robot, ước lượng khoảng cách/góc, đánh giá sai số

---

## 📁 Cấu Trúc File Chi Tiết

### Root Level Files

#### `main.py` (600+ dòng)
- **Mục đích:** Entry point chính, điều phối toàn bộ hệ thống
- **Chức năng chính:**
  - Khởi tạo tất cả modules
  - Kết nối CoppeliaSim
  - Loop qua từng test position
  - Gọi xử lý ảnh + phát hiện line
  - Ghi log dữ liệu
  - Lưu ảnh debug
  - Tạo biểu đồ
- **Classes:** `LineDetectionSystem`
- **Methods chính:** `initialize()`, `run_simulation()`, `_process_one_frame()`, `run()`

#### `config.py` (200+ dòng)
- **Mục đích:** Tất cả cấu hình tập trung ở một chỗ
- **Chứa:**
  - CoppeliaSim settings (IP, port, timeout)
  - Object names (ROBOT_NAME, VISION_SENSOR_NAME, etc)
  - Camera specs (resolution, FOV, height)
  - Line reference coordinates
  - Image processing parameters (Canny, Hough)
  - Test parameters (distances, angles, positions)
  - Output paths

#### `requirements.txt`
- **Dependencies:**
  - `numpy>=1.20.0` - Numerical computing
  - `opencv-python>=4.5.0` - Computer vision
  - `matplotlib>=3.3.0` - Plotting
  - `scipy>=1.6.0` - Scientific computing

#### `test.py` (200+ dòng)
- **Mục đích:** Kiểm tra cài đặt trước khi chạy chính
- **Test:**
  - Python version
  - Project structure
  - Module imports
  - Dependencies
  - Vision pipeline

#### `README.md` & `QUICK_START.md` & `PROJECT_SUMMARY.md`
- **Hướng dẫn và tài liệu**

---

## 🔌 Module: `coppelia/` (CoppeliaSim Integration)

### `__init__.py`
- Imports chính của module

### `connection.py` (300+ dòng)
- **Class:** `CoppeliaConnection`
- **Chức năng:**
  - Kết nối/ngắt kết nối với CoppeliaSim
  - Lấy object handles
  - Start/stop simulation
  - Synchronous mode control
- **Key Methods:**
  - `connect()` - Kết nối
  - `get_object_handle(name)` - Lấy handle
  - `get_all_handles()` - Lấy tất cả handles
  - `start_simulation()` / `stop_simulation()`
  - `is_simulation_running()`

### `sensors.py` (300+ dòng)
- **Class:** `SensorReader`
- **Chức năng:**
  - Lấy ảnh RGB từ vision sensor
  - Lấy depth map (nếu có)
  - Lấy position/orientation của objects
- **Key Methods:**
  - `get_camera_image(handle)` - RGB
  - `get_camera_image_depth(handle)` - Depth
  - `get_object_position(handle)`
  - `get_object_orientation(handle)`
  - `get_object_pose(handle)` - Position + orientation

### `robot_control.py` (200+ dòng)
- **Class:** `RobotController`
- **Chức năng:**
  - Đặt pose robot (position + orientation)
  - Điều khiển motor (placeholder)
- **Key Methods:**
  - `set_robot_pose(position, orientation)`
  - `set_robot_position(position)`
  - `set_robot_orientation(orientation)`

---

## 🖼️ Module: `vision/` (Image Processing & Detection)

### `__init__.py`
- Imports chính

### `preprocessing.py` (300+ dòng)
- **Class:** `ImagePreprocessor`
- **Chức năng:** Xử lý sơ bộ ảnh
- **Key Methods:**
  - `rgb_to_gray(image)` - Chuyển RGB → Grayscale
  - `apply_gaussian_blur(image)` - Làm mờ
  - `apply_canny_edge_detection(edges)` - Phát hiện cạnh
  - `apply_morphological_operations()` - Dilate/Erode/Close/Open
  - `apply_bilateral_filter()` - Bilateral filter
  - `enhance_contrast()` - CLAHE
  - `apply_threshold()` - Thresholding

### `line_detection.py` (400+ dòng)
- **Class:** `LineDetector`
- **Chức năng:** Phát hiện và fit line
- **Key Methods:**
  - `detect_line_segments_hough(edges)` - HoughLinesP
  - `group_collinear_segments(lines)` - Gom segment cùng phương
  - `fit_single_line_ransac(lines)` - RANSAC fitting
  - `fit_single_line_least_squares(lines)` - Least Squares fitting
  - `draw_detected_lines(image, lines)` - Vẽ segment
  - `draw_fitted_line(image, line_params)` - Vẽ fitted line
  - `_distance_between_lines()` - Helper

### `calibration.py` (150+ dòng)
- **Class:** `CameraCalibration`
- **Chức năng:** Hiệu chuẩn camera, chuyển pixel ↔ mét
- **Công thức:**
  ```
  meters_per_pixel = 2 * z * tan(FOV/2) / image_width
  ```
- **Key Methods:**
  - `pixel_to_meter(pixel_distance)`
  - `meter_to_pixel(meter_distance)`
  - `get_calibration_info()`

### `pose_estimation.py` (350+ dòng)
- **Class:** `PoseEstimator`
- **Chức nauq:**
  - Chuyển line từ world → robot frame
  - Tính distance/angle từ robot tới line
  - Phương trình line: `ax + by + c = 0`
- **Key Methods:**
  - `set_line_world_frame(start, end)`
  - `line_params_to_equation(line_params)` - [vx,vy,x0,y0] → [a,b,c]
  - `compute_distance_and_angle_to_line()`
  - `transform_line_to_robot_frame()`
  - `get_true_distance_and_angle()`

---

## 🧪 Module: `experiment/` (Testing & Logging)

### `__init__.py`
- Imports chính

### `test_positions.py` (300+ dòng)
- **Class:** `TestPositionGenerator`
- **Chức năng:** Sinh danh sách test positions
- **Test types:**
  - Perpendicular: khoảng cách khác nhau, góc 0°
  - Angle: góc khác nhau, khoảng cách cố định
  - Along line: robot dọc theo line
- **Key Methods:**
  - `generate_test_positions()` - Sinh toàn bộ
  - `_generate_perpendicular_tests()`
  - `_generate_angle_tests()`
  - `_generate_along_line_tests()`

### `data_logger.py` (200+ dòng)
- **Class:** `DataLogger`
- **Chức năng:** Ghi dữ liệu vào CSV
- **CSV fields:**
  - timestamp, frame_id, test_type
  - robot_pos_x/y/z, robot_ori_roll/pitch/yaw
  - distance_true/measured, angle_true/measured
  - distance_error, angle_error, detection_success
  - image_filename
- **Key Methods:**
  - `log_frame(frame_data)` - Ghi một frame
  - `close()` - Đóng file

### `metrics.py` (300+ dòng)
- **Class:** `MetricsCalculator`
- **Chức năng:** Tính statistics từ CSV
- **Metrics:**
  - Detection success rate
  - Distance error: mean, std, min, max, RMSE
  - Angle error: mean, std, min, max, RMSE
- **Key Methods:**
  - `calculate_detection_success_rate()`
  - `calculate_distance_statistics()`
  - `calculate_angle_statistics()`
  - `get_distance_errors()` / `get_angle_errors()`
  - `print_summary()`

---

## 📊 Module: `plotting/` (Visualization)

### `__init__.py`
- Imports chính

### `plot_results.py` (400+ dòng)
- **Class:** `ResultsPlotter`
- **Chức năng:** Vẽ biểu đồ từ CSV log
- **Plots:**
  1. `distance_error_over_time.png` - Error theo timeline
  2. `angle_error_over_time.png` - Angle error theo timeline
  3. `detection_success_status.png` - Success/fail status
  4. `distance_error_histogram.png` - Phân bố sai số
  5. `angle_error_histogram.png` - Phân bố góc
  6. `measured_vs_true.png` - Scatter: measured vs true
- **Key Methods:**
  - `plot_distance_error_over_time()`
  - `plot_angle_error_over_time()`
  - `plot_detection_success_status()`
  - `plot_distance_error_histogram()`
  - `plot_angle_error_histogram()`
  - `plot_measured_vs_true()`
  - `generate_all_plots()` - Tất cả

---

## 📁 Output Directories

```
outputs/
├── images/          # Ảnh debug & detection
│   ├── debug_frame_00001.png      (RGB + Edges)
│   ├── detection_frame_00002.png  (RGB + Detected Line)
│   └── ...
├── logs/            # CSV log file
│   └── detection_log.csv          (All data)
└── plots/           # Biểu đồ PNG
    ├── distance_error_over_time.png
    ├── angle_error_over_time.png
    ├── detection_success_status.png
    ├── distance_error_histogram.png
    ├── angle_error_histogram.png
    └── measured_vs_true.png
```

---

## 🔄 Data Flow Diagram

```
CoppeliaSim Scene
     ↓
┌────────────────────┐
│ Get Camera Image   │ (SensorReader.get_camera_image)
└────────────────────┘
     ↓
┌────────────────────────────────────────┐
│ Image Processing (Preprocessing)       │
│ - RGB → Gray                           │
│ - Gaussian Blur                        │
│ - Canny Edge Detection                 │
└────────────────────────────────────────┘
     ↓
┌────────────────────────────────────────┐
│ Line Detection (LineDetector)          │
│ - HoughLinesP (detect segments)        │
│ - Group collinear segments             │
│ - Fit single line (Least Squares)      │
└────────────────────────────────────────┘
     ↓
┌────────────────────────────────────────┐
│ Pose Estimation (PoseEstimator)        │
│ - Transform to robot frame             │
│ - Compute distance & angle             │
└────────────────────────────────────────┘
     ↓
┌────────────────────────────────────────┐
│ Data Logging (DataLogger)              │
│ - CSV: frame_id, distance, angle, etc  │
│ - Save debug images                    │
└────────────────────────────────────────┘
     ↓
┌────────────────────────────────────────┐
│ Metrics & Plotting (MetricsCalculator, │
│ ResultsPlotter)                        │
│ - Calculate error statistics           │
│ - Generate plots                       │
└────────────────────────────────────────┘
```

---

## 🎯 Processing Pipeline (Per Frame)

```
1. Get Image from Camera
   └─→ numpy array (640×480×3)

2. Preprocessing
   ├─ RGB → Grayscale
   ├─ Gaussian Blur (5×5)
   └─ Canny Edge Detection (50, 150)

3. Line Detection
   ├─ HoughLinesP
   │  └─ Returns: array of line segments (N, 1, 4)
   ├─ Group collinear segments
   └─ Fit single line (Least Squares)
      └─ Returns: [vx, vy, x0, y0]

4. Pose Estimation
   ├─ Get robot pose from CoppeliaSim
   ├─ Transform line to robot frame
   └─ Compute:
      ├─ Distance = c / sqrt(a² + b²)
      └─ Angle = atan2(vy, vx)

5. Compute Errors
   ├─ Distance error = measured - true
   └─ Angle error = measured - true

6. Log & Visualize
   ├─ Append to CSV
   ├─ Save debug image (if enabled)
   └─ Save detection image (if enabled)

7. Generate Reports (After all frames)
   ├─ Calculate statistics
   └─ Generate 6 plots
```

---

## 📊 Expected Output Examples

### Distance Error
- Mean: ±0.05 m (5 cm)
- Std: 0.08 m
- Range: -0.20 to +0.15 m

### Angle Error
- Mean: ±2.5°
- Std: 3.5°
- Range: -8° to +7°

### Success Rate
- 85-95% (phụ thuộc vào điều kiện ánh sáng, độ tương phản)

---

## ⚙️ Configuration Checklist

```
□ CoppeliaSim Settings
  □ IP: 127.0.0.1 (or correct IP)
  □ Port: 19999
  □ Timeout: 5000 ms

□ Object Names (must match scene exactly)
  □ Robot: PioneerP3DX
  □ Camera: Vision_Sensor
  □ Line: LineReference
  □ Floor: Floor

□ Camera Settings
  □ Resolution: 640×480
  □ FOV: 60°
  □ Height: 0.15 m

□ Line Reference
  □ Start: [0, -3, 0.01]
  □ End: [0, 3, 0.01]

□ Image Processing
  □ Canny thresholds: 50, 150
  □ Hough threshold: 30
  □ Min line length: 30 px
```

---

## 🚀 Execution Flow

```
main.py
├── LineDetectionSystem()
│   └── __init__()
├── initialize()
│   ├── CoppeliaConnection()
│   ├── get_all_handles()
│   ├── SensorReader()
│   ├── ImagePreprocessor()
│   ├── LineDetector()
│   ├── CameraCalibration()
│   ├── PoseEstimator()
│   ├── TestPositionGenerator()
│   └── DataLogger()
├── run_simulation()
│   ├── start_simulation()
│   ├── For each test_pose:
│   │   ├── set_robot_pose()
│   │   ├── For each frame:
│   │   │   └── _process_one_frame()
│   │   │       ├── get_camera_image()
│   │   │       ├── preprocessing()
│   │   │       ├── line_detection()
│   │   │       ├── pose_estimation()
│   │   │       ├── log_frame()
│   │   │       └── save_images()
│   └── stop_simulation()
├── finalize()
│   └── close()
└── generate_plots()
    ├── MetricsCalculator()
    ├── ResultsPlotter()
    └── generate_all_plots()
```

---

## 🎓 Educational Value

Dự án này giáo dục:
1. **CoppeliaSim Remote API** - Điều khiển robot từ Python
2. **Computer Vision** - Xử lý ảnh, phát hiện line bằng Hough Transform
3. **Sensor Fusion** - Kết hợp camera + ground truth
4. **Robot Localization** - Ước lượng pose từ visual landmarks
5. **Data Logging & Analysis** - CSV, statistics, plotting
6. **Software Engineering** - Modular design, configuration management

---

## 📈 Future Extensions

1. **Multi-camera system** - Thêm nhiều camera
2. **Laser Scanner** - Thay ảnh bằng laser data
3. **IMU/Compass fusion** - Kết hợp inertial sensors
4. **Deep Learning** - CNN để phát hiện line
5. **Real-time visualization** - OpenGL rendering
6. **Ros integration** - Publish to ROS topics
7. **Particle filter** - Advanced localization

---

**Total Lines of Code: ~3500+ lines**  
**Total Files: 18 files**  
**Architecture: Modular, Extensible, Production-ready**

---

Generated: 2026-05-02  
Version: 1.0
