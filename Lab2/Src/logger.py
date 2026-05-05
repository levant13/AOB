"""
logger.py — Ghi nhận dữ liệu mỗi timestep và xuất CSV bằng pandas.

Lớp:
  LogEntry   — dataclass chứa tất cả trường của một timestep
  DataLogger — tích lũy LogEntry, tính odometry nội bộ, lưu CSV
"""

import math
import os
from dataclasses import dataclass, asdict
from typing import List

import numpy as np
import pandas as pd

from Src.config import WHEEL_RADIUS, WHEEL_BASE
from Src.ekf import compute_vw, wrap_angle


@dataclass
class LogEntry:
    """Một dòng log tại mỗi timestep."""
    # Thời gian
    t:            float = 0.0   # giây (tính từ t0)
    step:         int   = 0     # chỉ số bước

    # Ground truth (từ CoppeliaSim)
    gt_x:         float = 0.0
    gt_y:         float = 0.0
    gt_theta:     float = 0.0   # rad

    # Odometry — dead-reckoning tích phân
    odom_x:       float = 0.0
    odom_y:       float = 0.0
    odom_theta:   float = 0.0   # rad

    # Control input (có noise)
    wl_noisy:     float = 0.0   # rad/s
    wr_noisy:     float = 0.0   # rad/s
    v:            float = 0.0   # m/s
    omega:        float = 0.0   # rad/s

    # EKF estimate
    ekf_x:        float = 0.0
    ekf_y:        float = 0.0
    ekf_theta:    float = 0.0   # rad

    # Covariance (diagonal + cross-term for accurate ellipses)
    p_xx:         float = 0.0
    p_yy:         float = 0.0
    p_xy:         float = 0.0   # P[0,1] — x-y cross term
    p_tt:         float = 0.0   # P[2,2] — θ variance

    # Consistency metrics
    nis_mean:     float = float("nan")
    nis_max:      float = float("nan")
    nis_count:    int   = 0
    nees:         float = float("nan")
    nees_pos:     float = float("nan")


class DataLogger:
    """
    Logger ghi dữ liệu từng timestep, tích phân odometry nội bộ,
    và lưu ra CSV bằng pandas.to_csv() khi kết thúc.

    Workflow điển hình mỗi bước:
        logger.log_ground_truth(x, y, th)
        logger.log_control(wl, wr)
        logger.log_odometry(wl, wr, dt)
        logger.log_ekf(ekf.mu)
        logger.log_covariance(ekf.P)
        logger.commit(time.time())
    """

    def __init__(self, t0: float = 0.0):
        self._t0:      float           = t0
        self._step:    int             = 0
        self._current: LogEntry        = LogEntry()
        self._buffer:  List[LogEntry]  = []

        # Trạng thái odometry tích phân nội bộ
        self._odom_x:     float = 0.0
        self._odom_y:     float = 0.0
        self._odom_theta: float = 0.0

    # ------------------------------------------------------------------
    def init_odometry(self, x: float, y: float, theta: float) -> None:
        """Đặt pose ban đầu cho bộ tích phân odometry."""
        self._odom_x     = x
        self._odom_y     = y
        self._odom_theta = theta

    # ------------------------------------------------------------------
    def log_ground_truth(self, x: float, y: float, theta: float) -> None:
        """Ghi GT pose."""
        self._current.gt_x     = x
        self._current.gt_y     = y
        self._current.gt_theta = theta

    # ------------------------------------------------------------------
    def log_control(self, wl: float, wr: float,
                    r: float = WHEEL_RADIUS,
                    L: float = WHEEL_BASE) -> None:
        """Ghi control input (wl/wr noisy) và tính v, ω."""
        v, omega = compute_vw(wl, wr, r, L)
        self._current.wl_noisy = wl
        self._current.wr_noisy = wr
        self._current.v        = v
        self._current.omega    = omega

    # ------------------------------------------------------------------
    def log_odometry(self, wl: float, wr: float, dt: float,
                     r: float = WHEEL_RADIUS,
                     L: float = WHEEL_BASE) -> None:
        """
        Tích phân dead-reckoning từ wl/wr noisy (cùng motion model với EKF).
        """
        v, w = compute_vw(wl, wr, r, L)
        eps  = 1e-6
        th   = self._odom_theta

        if abs(w) > eps:
            rt  = v / w
            dth = w * dt
            self._odom_x     += rt * (-math.sin(th) + math.sin(th + dth))
            self._odom_y     += rt * ( math.cos(th) - math.cos(th + dth))
            self._odom_theta  = math.atan2(math.sin(th + dth),
                                           math.cos(th + dth))
        else:
            self._odom_x     += v * dt * math.cos(th)
            self._odom_y     += v * dt * math.sin(th)

        self._current.odom_x     = self._odom_x
        self._current.odom_y     = self._odom_y
        self._current.odom_theta = self._odom_theta

    # ------------------------------------------------------------------
    def log_ekf(self, mu: np.ndarray) -> None:
        """Ghi EKF mean state [x, y, θ]."""
        self._current.ekf_x     = float(mu[0])
        self._current.ekf_y     = float(mu[1])
        self._current.ekf_theta = float(mu[2])

    # ------------------------------------------------------------------
    def log_covariance(self, P: np.ndarray) -> None:
        """Ghi diagonal P[0,0], P[1,1], P[0,1], P[2,2]."""
        self._current.p_xx = float(P[0, 0])
        self._current.p_yy = float(P[1, 1])
        self._current.p_xy = float(P[0, 1])
        self._current.p_tt = float(P[2, 2])

    # ------------------------------------------------------------------
    def log_consistency(self,
                        nis_values: list[float],
                        mu: np.ndarray,
                        P: np.ndarray,
                        gt_x: float,
                        gt_y: float,
                        gt_theta: float) -> None:
        """Ghi NIS (mean/max) và NEES (full state + position-only)."""
        if nis_values:
            arr = np.asarray(nis_values, dtype=float)
            self._current.nis_mean = float(np.nanmean(arr))
            self._current.nis_max  = float(np.nanmax(arr))
            self._current.nis_count = int(arr.size)
        else:
            self._current.nis_mean = float("nan")
            self._current.nis_max  = float("nan")
            self._current.nis_count = 0

        # Full-state NEES (x, y, theta)
        err = np.array([
            gt_x - float(mu[0]),
            gt_y - float(mu[1]),
            wrap_angle(gt_theta - float(mu[2])),
        ])
        try:
            self._current.nees = float(err.T @ np.linalg.solve(P, err))
        except np.linalg.LinAlgError:
            self._current.nees = float("nan")

        # Position-only NEES (x, y)
        err_xy = err[:2]
        P_xy = P[:2, :2]
        try:
            self._current.nees_pos = float(err_xy.T @ np.linalg.solve(P_xy, err_xy))
        except np.linalg.LinAlgError:
            self._current.nees_pos = float("nan")

    # ------------------------------------------------------------------
    def commit(self, t: float) -> None:
        """Đóng entry hiện tại: gán timestamp + bước, đẩy vào buffer."""
        self._current.t    = t - self._t0
        self._current.step = self._step
        self._buffer.append(self._current)
        self._current = LogEntry()
        self._step   += 1

    # ------------------------------------------------------------------
    def save_csv(self, filepath: str) -> None:
        """Lưu toàn bộ buffer ra file CSV bằng pandas.to_csv()."""
        if not self._buffer:
            print("[Logger] Không có dữ liệu để lưu.")
            return

        os.makedirs(os.path.dirname(filepath) or ".", exist_ok=True)
        df = pd.DataFrame([asdict(e) for e in self._buffer])
        df.to_csv(filepath, index=False)
        print(f"[Logger] Đã lưu {len(self._buffer)} dòng → {filepath}")

    # ------------------------------------------------------------------
    @property
    def count(self) -> int:
        """Số bước đã commit."""
        return len(self._buffer)
