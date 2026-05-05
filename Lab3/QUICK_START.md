# QUICK START GUIDE - Hướng Dẫn Nhanh

## 🚀 Bắt Đầu trong 5 Phút

### Bước 1: Cài đặt (2 phút)

```bash
# Vào thư mục dự án
cd /home/ryan-le-ai/AOB/Lab3

# Cài đặt dependencies
pip install -r requirements.txt
```

### Bước 2: Cấu hình CoppeliaSim (1 phút)

1. **Mở CoppeliaSim**
2. Tạo scene mới hoặc mở template
3. **Thêm các objects:**
   - Floor (Cuboid 4×4×0.01m, xám)
   - LineReference (Cuboid 0.02×3×0.01m, trắng, tên trong scene: `LineReference`)
   - Robot (PioneerP3DX hoặc tùy chỉnh, tên: `PioneerP3DX`)
   - Vision Sensor (640×480, FOV 60°, tên: `Vision_Sensor`)

4. **Lưu scene** (Ctrl+S)

### Bước 3: Cập nhật config.py (1 phút)

Mở `config.py` và kiểm tra:

```python
# Đảm bảo các tên này khớp với scene:
ROBOT_NAME = "PioneerP3DX"
VISION_SENSOR_NAME = "Vision_Sensor"
LINE_OBJECT_NAME = "LineReference"

# Tọa độ line (cập nhật nếu khác):
LINE_START_POINT = [0.0, -3.0, 0.01]
LINE_END_POINT = [0.0, 3.0, 0.01]
```

### Bước 4: Chạy chương trình (1 phút)

```bash
# CoppeliaSim phải đang chạy với scene được mở

# Chạy chương trình:
python main.py

# Kết quả sẽ được lưu tại:
# - outputs/logs/detection_log.csv          (dữ liệu)
# - outputs/images/detection_frame_*.png    (ảnh)
# - outputs/plots/*.png                     (biểu đồ)
```

---

## 🔧 Cấu Trúc Thư Mục

```
Lab3/
├── README.md                 # Hướng dẫn chi tiết
├── QUICK_START.md            # File này
├── config.py                 # ⚙️ Cấu hình tất cả tham số
├── requirements.txt          # Python dependencies
├── main.py                   # 🚀 File chạy chính
│
├── coppelia/                 # Kết nối CoppeliaSim
│   ├── connection.py         # Remote API connection
│   ├── sensors.py            # Lấy ảnh + pose
│   └── robot_control.py      # Điều khiển robot
│
├── vision/                   # Xử lý ảnh
│   ├── preprocessing.py      # RGB→Gray, Blur, Canny
│   ├── line_detection.py     # HoughLines, Fit
│   ├── calibration.py        # Pixel→Meter
│   └── pose_estimation.py    # Distance/Angle calculation
│
├── experiment/               # Thí nghiệm & Logging
│   ├── test_positions.py     # Sinh test positions
│   ├── data_logger.py        # Ghi CSV
│   └── metrics.py            # Tính statistics
│
├── plotting/                 # Vẽ biểu đồ
│   └── plot_results.py       # Matplotlib plots
│
└── outputs/
    ├── images/               # Ảnh debug & detection
    ├── logs/                 # CSV log files
    └── plots/                # PNG plots
```

---

## 📊 Kết Quả Mong Đợi

Sau khi chạy `python main.py`, bạn sẽ thấy output tương tự như:

```
======================================================================
LINE DETECTION SYSTEM - INITIALIZATION
======================================================================

--- Step 1: CoppeliaSim Connection ---
✓ Kết nối thành công. Client ID: 0

--- Step 2: Getting Object Handles ---
✓ Tìm thấy object 'PioneerP3DX' với handle 3
✓ Tìm thấy object 'Vision_Sensor' với handle 5
✓ Tìm thấy object 'LineReference' với handle 7

--- Step 3: Initializing Processing Modules ---
✓ Calibration: FOV: 60.0°, Pixels per meter: 5.33

✓ Khởi tạo thành công!

======================================================================
RUNNING EXPERIMENTS
======================================================================

Tổng số test: 25

--- Test 1/25 ---
Type: perpendicular_right
✓ Phát hiện được 45 đoạn thẳng
✓ Frame 1: Detection success
  Distance: True=0.3000m, Measured=0.2995m
  Angle: True=0.0000°, Measured=0.1234°

[... nhiều tests khác ...]

✓ Simulation kết thúc

======================================================================
GENERATING PLOTS
======================================================================
✓ Saved plot: /home/ryan-le-ai/AOB/Lab3/outputs/plots/distance_error_over_time.png
✓ Saved plot: /home/ryan-le-ai/AOB/Lab3/outputs/plots/angle_error_over_time.png
[... biểu đồ khác ...]

✓ HOÀN THÀNH!
```

---

## 🐛 Xử Lý Lỗi Phổ Biến

### ❌ "Không thể kết nối tới CoppeliaSim"

**Giải pháp:**
1. Mở CoppeliaSim
2. Kiểm tra scene đã được load
3. Kiểm tra port 19999 không bị block (firewall)
4. Thử restart CoppeliaSim

### ❌ "Không tìm thấy object: PioneerP3DX"

**Giải pháp:**
1. Mở scene trong CoppeliaSim
2. Chuột phải vào robot → "Rename"
3. Kiểm tra tên chính xác (case-sensitive, spaces)
4. Cập nhật trong `config.py` để khớp

### ❌ "Không phát hiện được line"

**Giải pháp:**
1. **Tăng độ tương phản:**
   - Đổi màu line (trắng) vs floor (xám/đen)
   - Chắc chắn light đủ sáng

2. **Điều chỉnh Canny thresholds:**
   ```python
   # config.py
   CANNY_THRESHOLD1 = 30    # Thấp hơn (dễ detect hơn)
   CANNY_THRESHOLD2 = 100   # Thấp hơn
   ```

3. **Điều chỉnh HoughLines:**
   ```python
   HOUGH_THRESHOLD = 20      # Thấp hơn (dễ detect hơn)
   HOUGH_MIN_LINE_LENGTH = 20
   ```

4. Xem ảnh debug trong `outputs/images/debug_frame_*.png`

---

## 💡 Tips & Tricks

### Xem CSV log nhanh
```bash
# 10 dòng đầu
head outputs/logs/detection_log.csv

# Dòng cuối
tail outputs/logs/detection_log.csv

# Đếm số frame thành công
grep ",1$" outputs/logs/detection_log.csv | wc -l

# Xem với Excel/LibreOffice Calc
libreoffice outputs/logs/detection_log.csv
```

### Chỉ test một vài frame
```python
# Sửa main.py - hàm run_simulation()
# Thay vì lặp tất cả test_positions, chỉ lặp một số:
for test_idx, test_pose in enumerate(test_positions[:3]):  # Chỉ 3 test đầu
    ...
```

### Lưu ảnh toàn bộ frames
```python
# config.py
SAVE_DEBUG_IMAGES = True
DEBUG_IMAGE_INTERVAL = 1  # Lưu mọi frame
```

### Tắt vẽ plot (tiết kiệm thời gian)
```python
# main.py - comment hàm này trong run()
# self.generate_plots()
```

### Dùng Least Squares thay vì Hough
```python
# vision/line_detection.py
# Trong _process_one_frame():
line_params, fit_success = self.line_detector.fit_single_line_least_squares(lines)
```

---

## 📈 Các Metrics Chính

| Metric | Ý Nghĩa |
|--------|---------|
| **Detection Success Rate** | % frame phát hiện được line |
| **Distance Error (RMSE)** | Sai số khoảng cách (m) |
| **Angle Error (RMSE)** | Sai số góc (độ) |
| **Distance Mean Error** | Bias khoảng cách |
| **Angle Mean Error** | Bias góc |

---

## 🎯 Workflow Tiêu Chuẩn

1. **Chuẩn bị:**
   - CoppeliaSim + Scene ✓
   - config.py cập nhật ✓
   - Dependencies cài ✓

2. **Chạy:**
   ```bash
   python main.py
   ```

3. **Xem kết quả:**
   ```bash
   # Logs
   cat outputs/logs/detection_log.csv
   
   # Images
   ls outputs/images/
   
   # Plots
   ls outputs/plots/
   ```

4. **Phân tích:**
   - Xem biểu đồ trong `outputs/plots/`
   - Xem ảnh detection trong `outputs/images/detection_frame_*.png`
   - Tính metrics từ CSV

---

## 🔗 Liên Kết Hữu Ích

- **CoppeliaSim Manual:** http://www.coppeliarobotics.com/helpFiles/
- **Remote API Docs:** http://www.coppeliarobotics.com/helpFiles/en/remoteApiFunctions.htm
- **OpenCV Tutorials:** https://docs.opencv.org/master/d9/df8/tutorial_root.html
- **Python Imaging:** https://opencv-python-tutroals.readthedocs.io/

---

## ❓ FAQ

**Q: Tôi chạy trên Windows/Mac, có sao không?**  
A: Không sao, code 100% cross-platform. Chỉ thay đường dẫn thư mục (Windows dùng backslash `\`)

**Q: Tôi có thể thêm multiple robots không?**  
A: Có, sửa `config.py`, thêm `ROBOT_NAME_2` và sửa code tương ứng

**Q: Tôi có thể dùng camera 3D (depth) thay vì RGB?**  
A: Có, xem `coppelia/sensors.py` hàm `get_camera_image_depth()`

**Q: Làm sao để speed up simulation?**  
A: Config → Simulation Settings → Time step (reduce from 0.05 to 0.01 or less)

---

**Chúc bạn thành công! 🎉**

Nếu có lỗi, hãy kiểm tra lại file `README.md` hoặc xem console output để debug.
