# RUN STEPS - Hướng Dẫn Chạy Chi Tiết

## 📋 Bước 1: Chuẩn Bị Môi Trường

### 1.1 Clone hoặc vào thư mục dự án

```bash
cd /home/ryan-le-ai/AOB/Lab3
```

### 1.2 Cài đặt Python packages

```bash
pip install -r requirements.txt
```

**Đợi cho đến khi tất cả package được cài xong:**
- numpy
- opencv-python
- matplotlib
- pyzmq (✅ mới)
- cbor2 (✅ mới)
- coppeliasim-zmqremoteapi-client (✅ mới)

### 1.3 Kiểm tra cài đặt

```bash
python test.py
```

**Output mong đợi:**
```
[1/8] Checking Python version...
✓ OK
[2/8] Checking project structure...
✓ coppelia/
✓ vision/
... (tất cả green)
[7/8] Checking Python dependencies...
✓ numpy
✓ cv2
✓ matplotlib
✓ zmq
✓ cbor2
✓ coppeliasim_zmqremoteapi_client
✓ ALL TESTS PASSED!
```

---

## 🎬 Bước 2: Tạo Scene trong CoppeliaSim

### 2.1 Mở CoppeliaSim

Nhấp đúp hoặc chạy:
```bash
# Linux
/path/to/CoppeliaSim_Edu_V4.x.x/coppeliaSim.sh

# Windows
C:\Program Files\CoppeliaSim_Edu_V4.x.x\coppeliaSim.exe
```

### 2.2 Tạo hoặc mở scene

**Option A: Tạo scene mới**
1. File → New Scene
2. File → Save As → `line_detection.ttt`

**Option B: Mở scene cũ**
1. File → Recent Scenes
2. Hoặc File → Open

### 2.3 Thêm các objects cần thiết

#### Object 1: Floor
1. Add → Primitive shape → Cuboid
2. Size: (4, 4, 0.01) m
3. Color: Xám (RGB: 128, 128, 128)
4. F2 hoặc chuột phải → Rename → Tên: `Floor`
5. OK

#### Object 2: LineReference (đường chuẩn)
1. Add → Primitive shape → Cuboid
2. Size: (0.02, 3, 0.01) m
3. Position: (0, 0, 0.01)
4. Color: Trắng (RGB: 255, 255, 255)
5. F2 → Rename → Tên: `LineReference`
6. OK

#### Object 3: Robot (PioneerP3DX)
1. Add → Reference Models → Robots → Mobile Robots → Pioneer P3DX
2. Hoặc: Add → Reference Models → Robots → ... (chọn robot khác nếu muốn)
3. F2 → Rename → Tên: `PioneerP3DX`
4. Position: (1, 0, 0.1)
5. OK

#### Object 4: Vision Sensor (Camera)
1. Add → Non-model objects → Vision Sensor
2. Properties:
   - **Resolution:** 640 × 480
   - **Field of view angle:** 60°
   - **Far clipping plane:** 10
   - **Near clipping plane:** 0.01
3. F2 → Rename → Tên: `Vision_Sensor`
4. Gắn vào robot: Drag `Vision_Sensor` lên `PioneerP3DX` trong Scene Hierarchy
5. OK

### 2.4 Lưu scene

```
Ctrl+S hoặc File → Save
```

**Output log mong đợi (Console CoppeliaSim):**
```
ZeroMQ Remote API server starting (rpcPort=23000)
```

✅ Nếu thấy dòng trên, ZeroMQ server đã chạy!

---

## ✅ Bước 3: Cập Nhật config.py

### 3.1 Mở config.py

```bash
nano config.py
# hoặc mở với editor
```

### 3.2 Kiểm tra tên objects

```python
# config.py

COPPELIA_IP = "127.0.0.1"
COPPELIA_PORT = 23000  # ✅ ZeroMQ port

# Tên objects (phải khớp với Scene)
ROBOT_NAME = "/PioneerP3DX"        # ✅ Có dấu /
VISION_SENSOR_NAME = "/Vision_Sensor"  # ✅ Có dấu /
LINE_OBJECT_NAME = "/LineReference"    # ✅ Có dấu /
FLOOR_NAME = "/Floor"                  # ✅ Có dấu /
```

### 3.3 Nếu đổi tên objects

Ví dụ nếu robot tên là `MyRobot` trong scene:
```python
ROBOT_NAME = "/MyRobot"  # Cập nhật tên
```

---

## 📸 Bước 4: Test Camera

### 4.1 Chạy test_camera.py

```bash
python test_camera.py
```

### 4.2 Đợi output

**Output OK:**
```
[1/4] Kết nối CoppeliaSim ZeroMQ...
✓ Kết nối thành công

[2/4] Lấy object handles...
✓ Tìm thấy object '/Vision_Sensor' với handle 5

[3/4] Khởi tạo SensorReader...
✓ SensorReader initialized

[4/4] Lấy ảnh từ camera...
✓ Lấy được ảnh: shape=(480, 640, 3), dtype=uint8
✓ Lưu ảnh: outputs/images/test_camera.png

✓ TEST THÀNH CÔNG!
```

**Xem ảnh lưu được:**
```bash
ls outputs/images/test_camera.png
```

❌ **Nếu lỗi:**
1. Kiểm tra CoppeliaSim còn chạy không
2. Kiểm tra scene vẫn mở không
3. Kiểm tra tên object trong config.py

---

## 🚀 Bước 5: Chạy Chương Trình Chính

### 5.1 Chạy main.py

```bash
python main.py
```

### 5.2 Đợi quá trình

**Giai đoạn 1: Initialization (1-2 phút)**
```
======================================================================
LINE DETECTION SYSTEM - INITIALIZATION
======================================================================

--- Step 1: CoppeliaSim Connection ---
✓ Kết nối thành công

--- Step 2: Getting Object Handles ---
✓ Tìm thấy object '/PioneerP3DX' với handle 3
✓ Tìm thấy object '/Vision_Sensor' với handle 5
✓ Tìm thấy object '/LineReference' với handle 7

--- Step 3: Initializing Processing Modules ---
✓ Calibration: FOV: 60.0°
✓ Khởi tạo thành công!
```

**Giai đoạn 2: Running Experiments (5-10 phút)**
```
======================================================================
RUNNING EXPERIMENTS
======================================================================

Tổng số test: 25

--- Test 1/25 ---
Type: perpendicular_right
Position: [0.3, 0.0, 0.05]
✓ Phát hiện được 45 đoạn thẳng
✓ Frame 1: Detection success
  Distance: True=0.3000m, Measured=0.2995m
  Angle: True=0.0000°, Measured=0.1234°

[... more tests ...]
```

**Giai đoạn 3: Plotting & Report (1-2 phút)**
```
======================================================================
GENERATING PLOTS
======================================================================

--- Distance Error Statistics ---
mean: 0.0045
std: 0.0234
...

✓ HOÀN THÀNH!
```

### 5.3 Kiểm tra kết quả

```bash
# CSV log
cat outputs/logs/detection_log.csv | head

# Ảnh
ls outputs/images/

# Biểu đồ
ls outputs/plots/
```

---

## 📊 Bước 6: Xem Kết Quả

### 6.1 CSV Log

```bash
cd outputs/logs/
cat detection_log.csv

# Hoặc mở với LibreOffice Calc
libreoffice detection_log.csv
```

**Columns:**
- `frame_id` - ID frame
- `test_type` - Loại test (perpendicular, angle, etc)
- `distance_true` - Khoảng cách thực tế (m)
- `distance_measured` - Khoảng cách đo được (m)
- `distance_error` - Sai số (m)
- `angle_true_deg` - Góc thực tế (độ)
- `angle_measured_deg` - Góc đo được (độ)
- `angle_error_deg` - Sai số góc (độ)
- `detection_success` - 1=thành công, 0=thất bại

### 6.2 Ảnh

```bash
cd outputs/images/
ls -la

# Xem ảnh (Linux)
feh *.png

# Hoặc (Windows/Mac)
open *.png
```

### 6.3 Biểu Đồ

```bash
cd outputs/plots/
ls -la

# Xem plots (Linux)
feh *.png

# Hoặc (Windows)
start *.png
```

**6 loại plots:**
1. `distance_error_over_time.png` - Error timeline
2. `angle_error_over_time.png` - Angle error timeline
3. `detection_success_status.png` - Success/fail status
4. `distance_error_histogram.png` - Distance error distribution
5. `angle_error_histogram.png` - Angle error distribution
6. `measured_vs_true.png` - Scatter plot

---

## 🐛 Xử Lý Lỗi Phổ Biến

### Lỗi 1: "Cannot connect to CoppeliaSim"

**Kiểm tra:**
```bash
# 1. CoppeliaSim có chạy?
ps aux | grep coppelia

# 2. Scene có mở?
# Mở CoppeliaSim → File → Open → chọn scene

# 3. Log phải có
# "ZeroMQ Remote API server starting (rpcPort=23000)"
```

### Lỗi 2: "Object not found: /Vision_Sensor"

**Kiểm tra:**
```bash
# 1. Scene Hierarchy trong CoppeliaSim - có Vision_Sensor không?
# 2. Tên chính xác (case-sensitive, spaces, dấu /)?
# 3. Cập nhật config.py
VISION_SENSOR_NAME = "/Vision_Sensor"  # chính xác tên
```

### Lỗi 3: "Cannot import zmq"

**Giải pháp:**
```bash
pip install pyzmq cbor2 coppeliasim-zmqremoteapi-client --upgrade
python test.py  # test lại
```

### Lỗi 4: Ảnh lấy được nhưng không phát hiện được line

**Nguyên nhân:**
- Độ tương phản line/floor không đủ
- Image processing parameters cần điều chỉnh

**Giải pháp:**
```python
# config.py
CANNY_THRESHOLD1 = 30      # Giảm từ 50
CANNY_THRESHOLD2 = 100     # Giảm từ 150
HOUGH_THRESHOLD = 20       # Giảm từ 30

# Thay đổi màu line hoặc floor trong scene
```

---

## ✅ Final Checklist

- [ ] Dependencies cài xong (`pip install -r requirements.txt`)
- [ ] `python test.py` chạy OK
- [ ] Scene trong CoppeliaSim có 4 objects (`Floor`, `LineReference`, `PioneerP3DX`, `Vision_Sensor`)
- [ ] Tên objects trong config.py khớp tên trong scene (với `/` prefix)
- [ ] `python test_camera.py` lấy được ảnh → `outputs/images/test_camera.png` tồn tại
- [ ] CoppeliaSim log hiển thị `ZeroMQ Remote API server starting (rpcPort=23000)`
- [ ] `python main.py` chạy xong
- [ ] Kết quả trong `outputs/logs/`, `outputs/images/`, `outputs/plots/`

---

## 📞 Support

Nếu có lỗi:
1. Đọc lại các bước phía trên
2. Kiểm tra console output
3. Xem ZMQAPI_SETUP.md
4. Xem README.md
