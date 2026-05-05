# Hướng Dẫn Sử Dụng ZeroMQ Remote API

## ⚡ Quick Setup (5 phút)

### 1. Cài đặt Dependencies

```bash
cd /home/ryan-le-ai/AOB/Lab3
pip install -r requirements.txt
```

Packages cần cài:
- `numpy` - Numerical computing
- `opencv-python` - Computer vision
- `matplotlib` - Plotting
- `pyzmq` - ZeroMQ for Python
- `cbor2` - CBOR serialization
- `coppeliasim-zmqremoteapi-client` - CoppeliaSim ZeroMQ API

### 2. Kiểm tra Cài Đặt

```bash
python test.py
```

Kết quả OK nếu không có lỗi import.

### 3. Mở CoppeliaSim & Scene

1. Mở CoppeliaSim
2. File → Open Recent Scene hoặc tạo scene mới
3. Scene phải có các objects:
   - `/Floor` - Sàn
   - `/PioneerP3DX` - Robot (hoặc tên khác nhưng cập nhật config.py)
   - `/Vision_Sensor` - Camera gắn trên robot
   - `/LineReference` - Đường chuẩn
4. Lưu scene

### 4. Kiểm tra Tên Object

Trong CoppeliaSim:
- Chuột phải trên object → Rename (hoặc F2)
- Xem tên hiển thị ở Scene Hierarchy
- Cập nhật config.py nếu tên khác

Ví dụ config.py:
```python
ROBOT_NAME = "/PioneerP3DX"
VISION_SENSOR_NAME = "/Vision_Sensor"
LINE_OBJECT_NAME = "/LineReference"
```

### 5. Test Camera

```bash
python test_camera.py
```

Output:
```
✓ Kết nối thành công
✓ Tìm thấy object '/Vision_Sensor' với handle 5
✓ Lấy được ảnh: shape=(480, 640, 3), dtype=uint8
✓ Lưu ảnh: outputs/images/test_camera.png
```

Nếu OK → chuyển sang bước 6.

### 6. Chạy Chương Trình Chính

```bash
python main.py
```

---

## 🔧 Xử Lý Lỗi

### Lỗi: "Could not connect to CoppeliaSim"

**Nguyên nhân:**
- CoppeliaSim không chạy
- Scene không được mở
- ZeroMQ server không chạy
- Port 23000 bị block

**Giải pháp:**
1. Mở CoppeliaSim
2. Open scene (File → Open)
3. Chờ console log: `ZeroMQ Remote API server starting (rpcPort=23000)`
4. Chạy lại `python test_camera.py`

### Lỗi: "Không tìm thấy object: /Vision_Sensor"

**Nguyên nhân:**
- Tên object trong scene không khớp config.py
- Object không tồn tại trong scene
- Tên không có dấu `/` ở đầu

**Giải pháp:**
1. Mở Scene Hierarchy trong CoppeliaSim
2. Tìm camera object, chuột phải → Rename
3. Copy tên chính xác (có dấu `/`)
4. Update config.py:
   ```python
   VISION_SENSOR_NAME = "/TênCamera"  # Với dấu /
   ```
5. Chạy `python test_camera.py` lại

### Lỗi: "Cannot import cbor2" hoặc "Cannot import zmq"

**Giải pháp:**
```bash
# Cài lại tất cả dependencies
pip install --upgrade -r requirements.txt

# Hoặc cài riêng lẻ
pip install pyzmq cbor2 coppeliasim-zmqremoteapi-client
```

### Lỗi: "No module named 'coppeliasim_zmqremoteapi_client'"

**Giải pháp:**
```bash
pip install coppeliasim-zmqremoteapi-client --upgrade
```

### Lỗi: Lấy được ảnh nhưng màu sai (đỏ thành xanh)

**Giải pháp:**
Sửa coppelia/sensors.py, hàm `get_camera_image()`:

```python
# Nếu ảnh bị lộn xộn, thử flip
image_bgr = cv2.cvtColor(image_rgb, cv2.COLOR_RGB2BGR)
# Hoặc
image_rgb = np.flip(image_rgb, axis=2)
```

---

## 📊 Kết Quả Output

Sau khi chạy `python main.py`, bạn sẽ nhận được:

### CSV Log
```
outputs/logs/detection_log.csv
```
Chứa:
- frame_id, timestamp
- robot_pos_x, robot_pos_y, robot_pos_z
- robot_ori_roll, robot_ori_pitch, robot_ori_yaw
- distance_true, angle_true_deg
- distance_measured, angle_measured_deg
- distance_error, angle_error_deg
- detection_success (0/1)

### Ảnh
```
outputs/images/
├── test_camera.png              (từ test_camera.py)
├── debug_frame_00001.png        (RGB + Canny edges)
├── detection_frame_00002.png    (RGB + detected line)
└── ...
```

### Biểu Đồ
```
outputs/plots/
├── distance_error_over_time.png
├── angle_error_over_time.png
├── detection_success_status.png
├── distance_error_histogram.png
├── angle_error_histogram.png
└── measured_vs_true.png
```

---

## 🔄 Workflow Tiêu Chuẩn

```bash
# 1. Cài package
pip install -r requirements.txt

# 2. Test setup
python test.py

# 3. Mở CoppeliaSim + scene (làm tay)

# 4. Test camera
python test_camera.py

# 5. Chạy chính
python main.py

# 6. Xem kết quả
cat outputs/logs/detection_log.csv
ls outputs/plots/
```

---

## 💡 Tips

### Chỉ test camera (không chạy detection)
```python
# test_camera.py
# Lấy ảnh duy nhất, không lặp
```

### Debug: In tên tất cả objects
```python
# Trong CoppeliaSim, bật Developer Console
# Chạy:
# all = simGetObjects(sim.handle_all)
# for h in all: print(simGetObjectName(h))
```

### Tắt verbose output
```python
# config.py
VERBOSITY = 0  # 0=silent, 1=normal, 2=detailed
```

---

## 📚 Tài Liệu Thêm

- **CoppeliaSim Docs:** https://www.coppeliarobotics.com/helpFiles/
- **ZeroMQ API:** https://www.coppeliarobotics.com/helpFiles/en/zmqRemoteApi.htm
- **PyZMQ:** https://pyzmq.readthedocs.io/

---

## ✅ Checklist

- [ ] Dependencies cài xong
- [ ] CoppeliaSim mở + scene load
- [ ] config.py cập nhật tên object
- [ ] `python test.py` chạy OK
- [ ] `python test_camera.py` lấy được ảnh
- [ ] `python main.py` chạy xong
- [ ] Kết quả trong outputs/
