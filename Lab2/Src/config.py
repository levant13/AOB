"""
config.py — Hằng số vật lý, noise và beacon map cho Lab2.
Import module này từ bất kỳ file nào cần dùng tham số.
"""

import numpy as np

# ---------------------------------------------------------------------------
# Thông số vật lý PioneerP3DX
# ---------------------------------------------------------------------------
WHEEL_RADIUS: float = 0.0975   # r (m) — bán kính bánh
WHEEL_BASE:   float = 0.381    # L (m) — khoảng cách 2 bánh

# ---------------------------------------------------------------------------
# Noise điều khiển (Gaussian, rad/s)
# ---------------------------------------------------------------------------
NOISE_STD_WL: float = 0.02     # giảm từ 0.05 → 0.02 rad/s
NOISE_STD_WR: float = 0.02     # giảm từ 0.05 → 0.02 rad/s

# Ma trận hiệp phương sai noise điều khiển  Q (2×2)
Q_CTRL = np.diag([NOISE_STD_WL**2, NOISE_STD_WR**2])

# ---------------------------------------------------------------------------
# Noise cảm biến (measurement)
# ---------------------------------------------------------------------------
MEAS_STD_RANGE:   float = 0.1    # giảm từ 0.2 → 0.1 m  (sensor khá tốt)
MEAS_STD_BEARING: float = 0.03   # giảm từ 0.05 → 0.03 rad

# Ma trận hiệp phương sai noise đo lường  R (2×2)
R_MEAS = np.diag([MEAS_STD_RANGE**2, MEAS_STD_BEARING**2])

# ---------------------------------------------------------------------------
# Floor — kích thước thực tế đọc từ CoppeliaSim
#   /Floor/box bbox = [5.0, 5.0, 0.2] m, tâm (0, 0, -0.1)
#   → sàn trải dài từ -2.5 đến +2.5 m theo cả X lẫn Y
# ---------------------------------------------------------------------------
FLOOR_SIZE:   float = 5.0    # cạnh sàn (m)
FLOOR_HALF:   float = 2.5    # bán cạnh = FLOOR_SIZE / 2  (m)

# ---------------------------------------------------------------------------
# Beacon map — tọa độ thực tế đọc từ CoppeliaSim (getObjectPosition, frame world)
#   BC1 handle=57  x=+1.0750  y=-0.4250  z=+0.0500
#   BC2 handle=58  x=-1.0000  y=-0.0500  z=+0.0500
#   BC3 handle=59  x=+0.6750  y=+1.3250  z=+0.1000
#   BC4 handle=60  x=-0.5500  y=+1.1500  z=+0.1000
# ---------------------------------------------------------------------------
BEACONS: list = [
    {"id": 1, "name": "BC1", "x":  0.225, "y": -0.675},
    {"id": 2, "name": "BC2", "x":  1.150, "y":  0.125},
    {"id": 3, "name": "BC3", "x":  0.400, "y":  1.225},
    {"id": 4, "name": "BC4", "x": -0.500, "y":  0.325},
]
