"""
ekf.py — Extended Kalman Filter cho robot bánh xe vi sai (PioneerP3DX).

State:    mu = [x, y, θ]   (3,)
Control:  u  = [wl, wr]    (rad/s — tốc độ bánh)
Measurement: z = [range, bearing] cho mỗi beacon
"""

import math
import numpy as np

from Src.config import (
    WHEEL_RADIUS, WHEEL_BASE,
    Q_CTRL, R_MEAS,
)


def wrap_angle(a: float) -> float:
    """Đưa góc về khoảng [-π, π]."""
    return (a + math.pi) % (2 * math.pi) - math.pi


def compute_nis(innovation: np.ndarray, S: np.ndarray) -> float:
    """
    Normalized Innovation Squared (NIS): y^T S^-1 y.
    Trả về NaN nếu S không khả nghịch.
    """
    try:
        return float(innovation.T @ np.linalg.solve(S, innovation))
    except np.linalg.LinAlgError:
        return float("nan")


def compute_nees(mu: np.ndarray, P: np.ndarray,
                 x_true: np.ndarray) -> float:
    """
    Normalized Estimation Error Squared (NEES): e^T P^-1 e.
    e = x_true - mu, trong đó sai số góc được wrap về [-π, π].
    Trả về NaN nếu P không khả nghịch.
    """
    e = np.array(x_true, dtype=float) - np.array(mu, dtype=float)
    e[2] = wrap_angle(e[2])
    try:
        return float(e.T @ np.linalg.solve(P, e))
    except np.linalg.LinAlgError:
        return float("nan")


def compute_vw(wl: float, wr: float,
               r: float = WHEEL_RADIUS,
               L: float = WHEEL_BASE) -> tuple[float, float]:
    """
    Chuyển đổi tốc độ bánh (rad/s) → vận tốc robot.
      v = r*(wl+wr)/2    — tịnh tiến (m/s)
      ω = r*(wr-wl)/L    — quay (rad/s)
    """
    v = r * (wl + wr) / 2.0
    w = r * (wr - wl) / L
    return v, w


class EKF:
    """
    Extended Kalman Filter cho robot bánh xe vi sai.

    Sử dụng:
        ekf = EKF(x0, y0, theta0)
        ekf.predict(wl_noisy, wr_noisy, dt)
        ekf.update(z_real, beacon)        # lặp cho mỗi beacon
    """

    def __init__(self, x0: float, y0: float, theta0: float,
                 Q: np.ndarray | None = None,
                 R: np.ndarray | None = None):
        self.mu = np.array([x0, y0, theta0], dtype=float)  # mean state (3,)
        # P0 nhỏ: biết khá chắc pose ban đầu vì lấy trực tiếp từ GT
        self.P  = np.diag([0.01, 0.01, 0.01])
        # Cho phép truyền Q/R tùy chỉnh (dùng cho experiment); fallback về config
        self._Q = Q if Q is not None else Q_CTRL
        self._R = R if R is not None else R_MEAS

    # -------------------------------------------------------------------------
    # PREDICT STEP
    # -------------------------------------------------------------------------
    def predict(self, wl: float, wr: float, dt: float,
                r: float = WHEEL_RADIUS, L: float = WHEEL_BASE):
        """
        Dự đoán trạng thái mới theo motion model bánh xe vi sai.

        Case ω ≠ 0 (quay vòng):
          x' = x - (v/ω)·sin(θ) + (v/ω)·sin(θ + ω·dt)
          y' = y + (v/ω)·cos(θ) - (v/ω)·cos(θ + ω·dt)
          θ' = θ + ω·dt

        Case ω ≈ 0 (đi thẳng):
          x' = x + v·dt·cos(θ)
          y' = y + v·dt·sin(θ)
          θ' = θ

        Cập nhật covariance:  P = Fx·P·Fx^T + Fu·Q·Fu^T
        Trả về (mu, P, Fx, Fu).
        """
        x, y, theta = self.mu
        v, w = compute_vw(wl, wr, r, L)
        eps = 1e-6

        # --- A) Cập nhật state ---
        if abs(w) > eps:
            rt    = v / w
            dth   = w * dt
            x_new     = x + rt * (-math.sin(theta) + math.sin(theta + dth))
            y_new     = y + rt * ( math.cos(theta) - math.cos(theta + dth))
            theta_new = theta + dth
        else:
            x_new     = x + v * dt * math.cos(theta)
            y_new     = y + v * dt * math.sin(theta)
            theta_new = theta

        theta_new = wrap_angle(theta_new)

        # --- B) Jacobian Fx = ∂f/∂[x,y,θ]  (3×3) ---
        if abs(w) > eps:
            rt  = v / w
            dth = w * dt
            Fx = np.array([
                [1, 0, rt * (-math.cos(theta) + math.cos(theta + dth))],
                [0, 1, rt * (-math.sin(theta) + math.sin(theta + dth))],
                [0, 0, 1],
            ])
        else:
            Fx = np.array([
                [1, 0, -v * dt * math.sin(theta)],
                [0, 1,  v * dt * math.cos(theta)],
                [0, 0,  1],
            ])

        # --- C) Jacobian Fu = ∂f/∂[wl,wr]  (3×2) ---
        if abs(w) > eps:
            dth = w * dt
            df_dv = np.array([
                (-math.sin(theta) + math.sin(theta + dth)) / w,
                ( math.cos(theta) - math.cos(theta + dth)) / w,
                0.0,
            ])
            df_dw = np.array([
                v * (math.sin(theta) - math.sin(theta + dth)) / (w**2)
                    + v * math.cos(theta + dth) * dt / w,
                v * (-math.cos(theta) + math.cos(theta + dth)) / (w**2)
                    + v * math.sin(theta + dth) * dt / w,
                dt,
            ])
        else:
            df_dv = np.array([dt * math.cos(theta), dt * math.sin(theta), 0.0])
            df_dw = np.array([0.0, 0.0, dt])

        dvu_dwl_wr = np.array([
            [ r / 2,  r / 2],
            [-r / L,  r / L],
        ])
        Fu = np.column_stack([df_dv, df_dw]) @ dvu_dwl_wr  # (3×2)

        # --- D) Cập nhật covariance ---
        self.P  = Fx @ self.P @ Fx.T + Fu @ self._Q @ Fu.T
        self.mu = np.array([x_new, y_new, theta_new])

        return self.mu.copy(), self.P.copy(), Fx, Fu

    # -------------------------------------------------------------------------
    # UPDATE STEP
    # -------------------------------------------------------------------------
    def compute_measurement_prediction(self, beacon: dict) -> np.ndarray:
        """
        Dự đoán measurement từ state hiện tại → beacon.
        Trả về z_hat = [range, bearing]  (2,).
        bearing = atan2(dy, dx) - theta, wrap về [-π, π].
        """
        x, y, theta = self.mu
        dx = beacon["x"] - x
        dy = beacon["y"] - y
        d   = math.sqrt(dx**2 + dy**2)
        phi = wrap_angle(math.atan2(dy, dx) - theta)
        return np.array([d, phi])

    def compute_jacobian_H(self, beacon: dict) -> np.ndarray:
        """
        Jacobian H = ∂h/∂[x,y,θ]  (2×3).
        """
        x, y, _ = self.mu
        dx = beacon["x"] - x
        dy = beacon["y"] - y
        d2 = dx**2 + dy**2
        d  = math.sqrt(d2)

        return np.array([
            [-dx / d,   -dy / d,   0.0],
            [ dy / d2,  -dx / d2, -1.0],
        ])

    def compute_kalman_gain(self, H: np.ndarray,
                            R: np.ndarray | None = None) -> tuple:
        """
        K = P·H^T·(H·P·H^T + R)^{-1}
        Trả về (K, S).
        """
        if R is None:
            R = self._R
        S = H @ self.P @ H.T + R
        K = self.P @ H.T @ np.linalg.inv(S)
        return K, S

    def update_state(self, z_real: np.ndarray,
                     z_hat: np.ndarray,
                     K: np.ndarray) -> np.ndarray:
        """
        μ' = μ + K·(z_real − z_hat).
        Innovation bearing (z[1]) phải được wrap trước khi nhân K.
        Trả về innovation y.
        """
        y    = z_real - z_hat
        y[1] = wrap_angle(y[1])          # wrap innovation bearing [-π, π]
        self.mu    = self.mu + K @ y
        self.mu[2] = wrap_angle(self.mu[2])   # wrap heading sau update
        return y

    def update_covariance(self, K: np.ndarray, H: np.ndarray,
                          R: np.ndarray | None = None) -> np.ndarray:
        """
        Joseph form:  P' = (I−KH)·P·(I−KH)^T + K·R·K^T
        Đảm bảo P đối xứng dương xác định.
        R phải là ma trận R được dùng để tính K (không hardcode).
        """
        if R is None:
            R = self._R
        I   = np.eye(len(self.mu))
        IKH = I - K @ H
        self.P = IKH @ self.P @ IKH.T + K @ R @ K.T
        # Đảm bảo P đối xứng (tránh drift số)
        self.P = (self.P + self.P.T) / 2.0
        return self.P

    def update(self, z_real: np.ndarray, beacon: dict,
               R: np.ndarray | None = None) -> tuple:
        """
        Wrapper: chạy đủ 4 bước update cho 1 beacon.
        R phải nhất quán xuyên suốt: dùng cùng R cho gain và Joseph form.
        Trả về (innovation y, K, S).
        """
        if R is None:
            R = self._R
        z_hat    = self.compute_measurement_prediction(beacon)
        H        = self.compute_jacobian_H(beacon)
        K, S     = self.compute_kalman_gain(H, R)
        y        = self.update_state(z_real, z_hat, K)
        self.update_covariance(K, H, R)          # truyền R tường minh
        return y, K, S

    # -------------------------------------------------------------------------
    # Helpers
    # -------------------------------------------------------------------------
    def state_str(self) -> str:
        x, y, theta = self.mu
        return (
            f"x={x:+.4f} m  y={y:+.4f} m  θ={math.degrees(theta):+.2f}°  "
            f"| σx={math.sqrt(self.P[0, 0]):.4f}  "
            f"σy={math.sqrt(self.P[1, 1]):.4f}  "
            f"σθ={math.degrees(math.sqrt(self.P[2, 2])):.2f}°"
        )
