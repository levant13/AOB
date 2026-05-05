# ZeroMQ API Migration - Summary

## ✅ Hoàn Thành

Toàn bộ project đã được migrate từ **Legacy Remote API (port 19999)** sang **ZeroMQ Remote API (port 23000)**.

### Files Đã Cập Nhật

#### 1. `requirements.txt`
- ✅ Thêm 3 ZeroMQ packages:
  - `pyzmq>=20.0.0`
  - `cbor2>=5.2.0`
  - `coppeliasim-zmqremoteapi-client>=0.5.0`

#### 2. `config.py`
- ✅ Port: 19999 → **23000**
- ✅ Tên objects thêm dấu `/` prefix:
  - `"PioneerP3DX"` → `"/PioneerP3DX"`
  - `"Vision_Sensor"` → `"/Vision_Sensor"`
  - `"LineReference"` → `"/LineReference"`
  - `"Floor"` → `"/Floor"`

#### 3. `coppelia/connection.py`
- ✅ Hoàn toàn viết lại để dùng `RemoteAPIClient`
- ✅ Đổi từ `sim.simxGetObjectHandle()` → `sim.getObject()`
- ✅ Đổi từ return codes → exception handling
- ✅ Attribute: `self.sim` (ZeroMQ sim object)

#### 4. `coppelia/sensors.py`
- ✅ Đổi constructor: `client_id` → `sim` object
- ✅ `get_camera_image()`: Dùng `sim.getVisionSensorImg()`
- ✅ `get_object_position()`: Dùng `sim.getObjectPosition()`
- ✅ `get_object_orientation()`: Dùng `sim.getObjectOrientation()`

#### 5. `coppelia/robot_control.py`
- ✅ Đổi constructor: `client_id` → `sim` object
- ✅ `set_robot_pose()`: Dùng `sim.setObjectPosition()` + `sim.setObjectOrientation()`
- ✅ All methods support ZeroMQ API

#### 6. `main.py`
- ✅ Initialize(): `self.client_id = self.conn.client` → `self.sim = self.conn.sim`
- ✅ `SensorReader(self.conn.sim, ...)` thay vì `SensorReader(self.client_id, ...)`
- ✅ `RobotController(self.conn.sim, ...)` thay vì `RobotController(self.client_id, ...)`

#### 7. `test_camera.py` (NEW)
- ✅ Standalone script để test camera
- ✅ Kết nối ZeroMQ
- ✅ Lấy ảnh từ vision sensor
- ✅ Lưu `outputs/images/test_camera.png`

#### 8. `test.py`
- ✅ Cập nhật dependency check để include `zmq`, `cbor2`, `coppeliasim_zmqremoteapi_client`

#### 9. `ZMQAPI_SETUP.md` (NEW)
- ✅ Quick setup guide (5 phút)
- ✅ Xử lý lỗi phổ biến
- ✅ Troubleshooting

#### 10. `RUN_STEPS.md` (NEW)
- ✅ Hướng dẫn chi tiết từng bước
- ✅ Tạo scene trong CoppeliaSim
- ✅ Cập nhật config.py
- ✅ Test camera
- ✅ Chạy main.py

---

## 🚀 Cách Chạy

### Quick Start (5 phút)

```bash
# 1. Cài packages
cd /home/ryan-le-ai/AOB/Lab3
pip install -r requirements.txt

# 2. Test setup
python test.py

# 3. Mở CoppeliaSim + scene (làm tay)
# - Mở CoppeliaSim
# - File → Open → chọn scene
# - Xem console: "ZeroMQ Remote API server starting (rpcPort=23000)"

# 4. Test camera
python test_camera.py
# Output: outputs/images/test_camera.png

# 5. Chạy chính
python main.py
# Output: outputs/logs/, outputs/images/, outputs/plots/
```

### Detailed Steps

Xem **RUN_STEPS.md** để hướng dẫn chi tiết (bao gồm:)
- Step 1: Chuẩn bị môi trường
- Step 2: Tạo scene trong CoppeliaSim
- Step 3: Cập nhật config.py
- Step 4: Test camera
- Step 5: Chạy main.py
- Step 6: Xem kết quả

---

## ⚙️ API Changes Summary

### Old (Legacy API - Port 19999)
```python
from coppeliasim_zmqremoteapi_client import sim

client_id = sim.simxStart('127.0.0.1', 19999, True, True, 5000, 5)
handle = sim.simxGetObjectHandle(client_id, 'Robot', sim.simx_opmode_blocking)[1]
img = sim.simxGetVisionSensorImage(client_id, handle, False, sim.simx_opmode_blocking)[2]
```

### New (ZeroMQ API - Port 23000)
```python
from coppeliasim_zmqremoteapi_client import RemoteAPIClient

client = RemoteAPIClient('127.0.0.1', 23000)
sim = client.require('sim')

handle = sim.getObject('/Robot')  # Note: / prefix
img = sim.getVisionSensorImg(handle)  # Returns numpy array directly
```

### Key Differences

| Aspect | Legacy | ZeroMQ |
|--------|--------|--------|
| **Port** | 19999 | 23000 |
| **Client** | sim.py module | RemoteAPIClient class |
| **Error Handling** | Return codes | Exceptions |
| **Object Names** | No prefix: `'Robot'` | With prefix: `'/Robot'` |
| **Return Values** | Tuples: `(code, handle, data)` | Direct: `handle`, `data`, `image` |
| **Image Format** | List → convert to numpy | Numpy array directly |

---

## 📋 Checklist

**Before Running:**
- [ ] `pip install -r requirements.txt` ✅
- [ ] `python test.py` passes ✅
- [ ] CoppeliaSim opens and scene loads ✅
- [ ] config.py has correct object names with `/` prefix ✅
- [ ] `python test_camera.py` captures image ✅

**After Running:**
- [ ] `outputs/logs/detection_log.csv` exists
- [ ] `outputs/images/` has debug frames
- [ ] `outputs/plots/` has 6 plots

---

## 🔗 Related Docs

- **ZMQAPI_SETUP.md** - Quick setup & common errors
- **RUN_STEPS.md** - Detailed step-by-step guide
- **README.md** - Project overview
- **config.py** - Configuration reference

---

## ❓ Common Issues

### "Cannot connect to CoppeliaSim"
→ CoppeliaSim not running, scene not open, or port 23000 blocked

### "Object not found: /Vision_Sensor"
→ Object name mismatch or missing `/` prefix in config.py

### "Cannot import zmq"
→ Run: `pip install pyzmq cbor2 coppeliasim-zmqremoteapi-client`

### "Image not captured"
→ Vision sensor not properly attached to robot, or wrong handle

**See ZMQAPI_SETUP.md for more troubleshooting.**

---

**Status: ✅ READY TO RUN**

Follow RUN_STEPS.md to execute the project.
