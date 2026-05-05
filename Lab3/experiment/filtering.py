"""
experiment/filtering.py
Bộ lọc сглаживание измерений cho distance/angle.
"""

from collections import deque
import numpy as np
from vision.pose_estimation import normalize_undirected_angle_error_deg


class EMAFilter:
    """
    Exponential Moving Average:
        x_filtered(k) = alpha*x(k) + (1-alpha)*x_filtered(k-1)
    """

    def __init__(self, alpha=0.3):
        if not 0.0 < alpha <= 1.0:
            raise ValueError("alpha phải nằm trong (0, 1]")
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


class AngleEMAFilter:
    """EMA cho line angle vô hướng, tránh nhảy ±180°."""

    def __init__(self, alpha=0.3):
        if not 0.0 < alpha <= 1.0:
            raise ValueError("alpha phải nằm trong (0, 1]")
        self.alpha = alpha
        self.value = None

    def update(self, measured_angle_deg):
        if measured_angle_deg is None:
            return self.value

        measured_angle_deg = float(measured_angle_deg)
        if self.value is None:
            self.value = measured_angle_deg
        else:
            error = normalize_undirected_angle_error_deg(measured_angle_deg, self.value)
            self.value = self.value + self.alpha * error

        return self.value

    def reset(self):
        self.value = None


class MovingAverageFilter:
    """Moving Average đơn giản, dùng nếu cần so sánh với EMA."""

    def __init__(self, window_size=5):
        self.values = deque(maxlen=window_size)

    def update(self, measured):
        if measured is None:
            return None if not self.values else float(np.mean(self.values))

        self.values.append(float(measured))
        return float(np.mean(self.values))

    def reset(self):
        self.values.clear()
