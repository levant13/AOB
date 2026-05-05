# Lab2 — EKF Localization với PioneerP3DX trong CoppeliaSim

## Cấu trúc dự án

```
Lab2/
├── config.py        # Hằng số, tọa độ beacon thật, kích thước Floor
├── robot.py         # Giao tiếp CoppeliaSim (ground truth, motor, beacon)
├── ekf.py           # Extended Kalman Filter (predict + update)
├── logger.py        # Ghi log từng timestep, xuất CSV
├── controller.py    # Chuỗi di chuyển 8 giai đoạn + EKF tích hợp
├── plotter.py       # Vẽ 3 đồ thị PNG từ CSV
├── main.py          # Entry point
└── Lab2/
    ├── log_ekf.csv
    └── plots/
        ├── 14_trajectory.png
        ├── 15_error.png
        └── 16_covariance_ellipse.png
```

---

## Thông số thực tế từ CoppeliaSim

### Beacon (tọa độ world frame)

| Beacon | Handle | x (m)   | y (m)   |
|--------|--------|---------|---------|
| BC1    | 57     | +1.0750 | -0.4250 |
| BC2    | 58     | -1.0000 | -0.0500 |
| BC3    | 59     | +0.6750 | +1.3250 |
| BC4    | 60     | -0.5500 | +1.1500 |

### Floor

| Thuộc tính | Giá trị |
|---|---|
| Tên object | `/Floor` (handle=13) |
| Kích thước bbox | 5.0 x 5.0 x 0.2 m |
| Tâm | (0, 0, -0.1) m |
| Biên vật lý | ±2.5 m theo X và Y |
| `FLOOR_LIMIT` (an toàn) | ±2.0 m (margin 0.5 m) |

---

## Mô tả bài toán và mô hình

### Bài toán đặt ra

Robot PioneerP3DX di chuyển trong môi trường phẳng 2D (floor 5m x 5m), với:

- **Trạng thái cần ước lượng**: `x = [x, y, theta]^T` trong world frame.
- **Điều khiển đầu vào**: tốc độ góc hai bánh `wl, wr` (rad/s).
- **Quan sát**: đo tới các beacon cố định BC1-BC4 dưới dạng `range` và `bearing`.
- **Nhiễu**: cả điều khiển và đo lường đều nhiễu Gaussian.

Mục tiêu là ước lượng quỹ đạo robot theo thời gian bằng **Extended Kalman Filter (EKF)**, sau đó so sánh với ground truth và odometry.

---

### Mô hình chuyển động (Differential-drive Motion Model)

#### 1) Từ vận tốc bánh xe sang `(v, omega)`

Với bán kính bánh `r` và khoảng cách hai bánh `L`:

\[
v = \frac{r}{2}(w_l + w_r), \qquad
\omega = \frac{r}{L}(w_r - w_l)
\]

Trong code: `r = 0.0975 m`, `L = 0.381 m`.

#### 2) Mô hình trạng thái rời rạc theo bước thời gian `dt`

Trạng thái tại bước `k`: `x_k = [x_k, y_k, theta_k]^T`.

- Trường hợp robot quay (`|omega| > eps`):

\[
x_{k+1} = x_k + \frac{v}{\omega}\left[-\sin(\theta_k) + \sin(\theta_k + \omega dt)\right]
\]
\[
y_{k+1} = y_k + \frac{v}{\omega}\left[\cos(\theta_k) - \cos(\theta_k + \omega dt)\right]
\]
\[
\theta_{k+1} = \theta_k + \omega dt
\]

- Trường hợp gần đi thẳng (`|omega| \approx 0`):

\[
x_{k+1} = x_k + v dt \cos(\theta_k), \qquad
y_{k+1} = y_k + v dt \sin(\theta_k), \qquad
\theta_{k+1} = \theta_k
\]

Trong EKF, bước predict dùng Jacobian `Fx = df/dx` và `Fu = df/du` để lan truyền hiệp phương sai:

\[
P_{k+1}^- = F_x P_k F_x^T + F_u Q F_u^T
\]

Với `Q = diag(sigma_wl^2, sigma_wr^2)`, và hiện tại `sigma_wl = sigma_wr = 0.05 rad/s`.

---

### Mô hình đo lường (Range-Bearing Measurement Model)

Giả sử beacon thứ `i` có tọa độ cố định `(b_x, b_y)`.

Từ trạng thái robot `x = [x, y, theta]^T`, đo lý tưởng được mô tả bởi:

\[
\Delta x = b_x - x, \qquad \Delta y = b_y - y
\]
\[
\hat{d} = \sqrt{\Delta x^2 + \Delta y^2}
\]
\[
\hat{\phi} = \operatorname{atan2}(\Delta y, \Delta x) - \theta
\]

Trong đó `phi` được chuẩn hóa về `[-pi, pi]`.

Vector đo:

\[
z = \begin{bmatrix} d \\ \phi \end{bmatrix}
=
\begin{bmatrix} \hat{d} \\ \hat{\phi} \end{bmatrix}
+ v_k,
\qquad v_k \sim \mathcal{N}(0, R)
\]

Với `R = diag(sigma_d^2, sigma_phi^2)`, hiện tại:

- `sigma_d = 0.2 m`
- `sigma_phi = 0.05 rad`

Ma trận Jacobian đo lường `H = dh/dx` được dùng trong bước update EKF để tính innovation, Kalman gain và cập nhật `(mu, P)`.

---

### Chu trình EKF trong mỗi timestep

1. Đọc `wl, wr` (có nhiễu điều khiển) -> **Predict** `(mu^-, P^-)`.
2. Với từng beacon, lấy đo `z = [range, bearing]` -> **Update** tuần tự.
3. Lưu `ground truth`, `odometry`, `EKF estimate`, `covariance` ra log CSV.

Nhờ đó, hệ thống có thể đánh giá rõ:

- sai số tích lũy của odometry,
- khả năng hiệu chỉnh của EKF khi có beacon,
- mức độ tin cậy qua covariance ellipse.

---

## Luồng xử lý chính

### 1. Đọc tư thế thật của robot — Ground Truth

**File:** `robot.py`, dòng 110–117

```python
def get_ground_truth(self) -> tuple[float, float, float]:
    pos = self.sim.getObjectPosition(self.robot_handle, -1)
    ori = self.sim.getObjectOrientation(self.robot_handle, -1)
    return pos[0], pos[1], ori[2]   # x (m), y (m), theta yaw (rad)
```

- `getObjectPosition(..., -1)` — lấy tọa độ trong **world frame**.
- `getObjectOrientation(..., -1)` — trả về Euler ZYX; `ori[2]` là **yaw theta**.
- Giá trị này được ghi vào CSV cột `gt_x, gt_y, gt_theta` mỗi timestep.

Nơi ghi log (`controller.py:106–107`):
```python
gx, gy, gth = self._robot.get_ground_truth()
self._logger.log_ground_truth(gx, gy, gth)
```

---

### 2. Tính tốc độ bánh xe thực → v, ω

**Đọc encoder:** `robot.py`, dòng 119–126

```python
def get_wheel_velocities(self) -> tuple[float, float]:
    wl = self.sim.getJointVelocity(self.left_handle)   # rad/s
    wr = self.sim.getJointVelocity(self.right_handle)  # rad/s
    return wl, wr
```

`getJointVelocity` trả về tốc độ góc thực tế của khớp bánh xe (tương đương encoder).

**Tính v, ω từ wl, wr:** `ekf.py`, dòng 18–28

```python
def compute_vw(wl, wr, r=WHEEL_RADIUS, L=WHEEL_BASE):
    v = r * (wl + wr) / 2.0   # vận tốc tịnh tiến (m/s)
    w = r * (wr - wl) / L     # vận tốc góc quay  (rad/s)
    return v, w
```

| Tham số | Giá trị | Ý nghĩa |
|---|---|---|
| `r = WHEEL_RADIUS` | 0.0975 m | Bán kính bánh |
| `L = WHEEL_BASE`   | 0.381 m  | Khoảng cách 2 bánh |

---

### 3. Thêm nhiễu vào điều khiển — u_measured

**File:** `robot.py`, dòng 148–162

```python
def set_motors(self, wl_cmd, wr_cmd, add_noise=True):
    if add_noise:
        wl = wl_cmd + random.gauss(0.0, NOISE_STD_WL)  # sigma = 0.05 rad/s
        wr = wr_cmd + random.gauss(0.0, NOISE_STD_WR)  # sigma = 0.05 rad/s
    else:
        wl, wr = wl_cmd, wr_cmd
    self.sim.setJointTargetVelocity(self.left_handle,  wl)
    self.sim.setJointTargetVelocity(self.right_handle, wr)
    return wl, wr   # u_measured: giá trị noisy gửi vào EKF
```

- Nhiễu Gaussian độc lập cho từng bánh, sigma = 0.05 rad/s.
- `(wl, wr)` trả về chính là **u_measured** — đầu vào cho `ekf.predict()`.
- Ma trận hiệp phương sai nhiễu điều khiển: `Q = diag([0.05^2, 0.05^2])` (`config.py`).

---

### 4. Mô phỏng đo beacon (range, bearing) có nhiễu

**File:** `robot.py`, dòng 128–143

```python
def get_noisy_measurement(self, beacon: dict) -> np.ndarray:
    x, y, theta = self.get_ground_truth()           # lấy pose thật

    dx  = beacon["x"] - x
    dy  = beacon["y"] - y
    d   = math.sqrt(dx**2 + dy**2)                  # khoảng cách thật
    phi = math.atan2(dy, dx) - theta                # bearing thật (relative)
    phi = math.atan2(math.sin(phi), math.cos(phi))  # chuẩn hóa [-pi, pi]

    d_noisy   = d   + random.gauss(0.0, MEAS_STD_RANGE)    # sigma_range   = 0.2 m
    phi_noisy = phi + random.gauss(0.0, MEAS_STD_BEARING)  # sigma_bearing = 0.05 rad
    phi_noisy = math.atan2(math.sin(phi_noisy), math.cos(phi_noisy))

    return np.array([d_noisy, phi_noisy])   # z = [range, bearing]
```

- **z[0]** = khoảng cách tới beacon (m) + nhiễu Gaussian sigma=0.2 m.
- **z[1]** = góc bearing tương đối với hướng robot (rad) + nhiễu sigma=0.05 rad.
- Ma trận nhiễu đo lường: `R = diag([0.2^2, 0.05^2])` (`config.py`).

---

### 5. EKF predict / update — lưu quỹ đạo & covariance

#### 5a. Predict

**File:** `ekf.py`, dòng 48–129

```python
def predict(self, wl, wr, dt):
    x, y, theta = self.mu
    v, w = compute_vw(wl, wr)

    # Motion model bánh xe vi sai
    if abs(w) > 1e-6:                      # đang quay
        rt        = v / w
        dth       = w * dt
        x_new     = x + rt * (-sin(theta) + sin(theta + dth))
        y_new     = y + rt * ( cos(theta) - cos(theta + dth))
        theta_new = theta + dth
    else:                                  # đi thẳng
        x_new     = x + v * dt * cos(theta)
        y_new     = y + v * dt * sin(theta)
        theta_new = theta

    # Cập nhật covariance:  P = Fx·P·Fx^T + Fu·Q·Fu^T
    self.mu = [x_new, y_new, theta_new]
    self.P  = Fx @ self.P @ Fx.T + Fu @ Q_CTRL @ Fu.T
```

| Ma trận  | Ý nghĩa                  | Kích thước |
|----------|--------------------------|------------|
| `Fx`     | Jacobian df/d[x,y,theta] | 3×3        |
| `Fu`     | Jacobian df/d[wl,wr]     | 3×2        |
| `Q_CTRL` | Noise điều khiển         | 2×2        |

#### 5b. Update (mỗi beacon)

**File:** `ekf.py`, dòng 197–208

```python
def update(self, z_real, beacon):
    z_hat = compute_measurement_prediction(beacon)  # dự đoán đo  (2,)
    H     = compute_jacobian_H(beacon)              # dh/d[x,y,theta], 2x3
    S     = H @ P @ H.T + R                         # innovation covariance 2x2
    K     = P @ H.T @ inv(S)                        # Kalman gain 3x2
    y     = z_real - z_hat                          # innovation
    mu   += K @ y                                   # cập nhật mean
    P     = (I - K@H) @ P @ (I - K@H).T + K@R@K.T  # Joseph form
```

#### 5c. Ghi quỹ đạo & covariance vào mảng

**File:** `controller.py`, dòng 108–112

```python
self._logger.log_odometry(wl, wr, dt=self._dt)   # dead-reckoning
self._logger.log_ekf(self._ekf.mu)               # [ekf_x, ekf_y, ekf_theta]
self._logger.log_covariance(self._ekf.P)         # P[0,0], P[1,1], P[2,2]
self._logger.log_consistency(...)                # NIS/NEES
self._logger.commit(time.time())                  # đẩy vào buffer
```

---

### 6. Lưu CSV và vẽ đồ thị

#### Lưu CSV

**File:** `logger.py`, dòng 155–164

```python
def save_csv(self, filepath: str) -> None:
    df = pd.DataFrame([asdict(e) for e in self._buffer])
    df.to_csv(filepath, index=False)
    # Output: Lab2/log_ekf.csv
```

Cấu trúc CSV (23 cột):

| Cột | Nội dung |
|---|---|
| `t`, `step` | Thời gian (s), chỉ số bước |
| `gt_x`, `gt_y`, `gt_theta` | Ground truth pose |
| `odom_x`, `odom_y`, `odom_theta` | Odometry (dead-reckoning) |
| `wl_noisy`, `wr_noisy`, `v`, `omega` | Control input + vận tốc |
| `ekf_x`, `ekf_y`, `ekf_theta` | EKF estimate |
| `p_xx`, `p_yy`, `p_xy`, `p_tt` | Covariance EKF |
| `nis_mean`, `nis_max`, `nis_count` | Chỉ số consistency innovation (NIS) |
| `nees`, `nees_pos` | Chỉ số consistency sai số trạng thái (NEES) |

#### Vẽ đồ thị

**File:** `main.py`, dòng 83–85 gọi `plotter.py`

```python
plot_results(CSV_PATH, out_dir=PLOT_DIR, beacons=beacons)
```

| File output | Nội dung |
|---|---|
| `14_trajectory.png` | Quỹ đạo GT / Odometry / EKF + Floor + Beacon |
| `15_error.png` | Sai số vị trí & góc theo thời gian |
| `16_covariance_ellipse.png` | Ellipse 2sigma dọc quỹ đạo EKF |
| `17_nis_nees.png` | Diễn tiến NIS/NEES và ngưỡng chi-square 95% |

---

## Cách chạy

```bash
# Mở CoppeliaSim, load scene có PioneerP3DX + BC1-BC4 + Floor
cd Lab2
source venv/bin/activate
python main.py
```

Kết quả lưu tại `Lab2/log_ekf.csv` và `Lab2/plots/`.
