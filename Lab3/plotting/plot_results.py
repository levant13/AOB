"""
plotting/plot_results.py
Vẽ biểu đồ kết quả từ file CSV log.
"""

import os

os.environ.setdefault(
    "MPLCONFIGDIR",
    os.path.join(os.path.dirname(os.path.dirname(__file__)), "outputs", "matplotlib")
)
os.makedirs(os.environ["MPLCONFIGDIR"], exist_ok=True)

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

from experiment.metrics import MetricsCalculator
import config


class ResultsPlotter:
    """Vẽ các biểu đồ so sánh kết quả đo."""

    COLUMN_ALIASES = {
        "true_distance": ("true_distance", "distance_true"),
        "measured_distance": ("measured_distance", "distance_measured"),
        "true_angle": ("true_angle", "angle_true", "angle_true_deg"),
        "measured_angle": ("measured_angle", "angle_measured", "angle_measured_deg"),
        "filtered_distance": ("filtered_distance",),
        "frame_id": ("frame_id", "frame_index"),
    }

    def __init__(self, log_filepath, output_dir=None, verbose=True):
        self.log_filepath = log_filepath
        self.output_dir = output_dir or config.OUTPUT_PLOTS_DIR
        self.verbose = verbose

        os.makedirs(self.output_dir, exist_ok=True)

        self.metrics = MetricsCalculator(log_filepath, verbose=verbose)
        self.data = self.metrics.data

        if self.verbose:
            print("✓ ResultsPlotter initialized")
            print(f"  - Input log: {self.log_filepath}")
            print(f"  - Output dir: {self.output_dir}")

    def plot_distance_comparison(self):
        """Distance: mean measured vs true."""
        true_distance, measured_distance = self._group_mean(
            "true_distance",
            "measured_distance",
            use_abs=True
        )

        if not true_distance:
            self._warn_missing("true_distance / measured_distance")
            return

        fig, ax = plt.subplots(figsize=(6, 4))
        self._apply_style(ax)

        min_val, max_val = self._axis_limits(true_distance, measured_distance)

        ax.plot(
            [min_val, max_val],
            [min_val, max_val],
            "k--",
            linewidth=2,
            label="идеальное совпадение"
        )

        ax.plot(
            true_distance,
            measured_distance,
            color="tab:blue",
            marker="o",
            linestyle="-",
            linewidth=1.5,
            markersize=7,
            label="средние измеренные значения"
        )

        ax.set_xlabel("Истинное расстояние, м", fontsize=13)
        ax.set_ylabel("Среднее измеренное расстояние, м", fontsize=13)
        ax.set_title("Расстояние: среднее измеренное и истинное", fontsize=14)
        ax.legend(fontsize=10)

        self._save(fig, "distance_comparison.png")

    def plot_angle_comparison(self):
        """Angle: lấy trung bình measured_angle tại mỗi mốc true_angle."""
        true_angle, measured_angle_mean = self._group_angle_mean(
            "true_angle",
            "measured_angle",
            use_abs=True
        )

        if not true_angle:
            self._warn_missing("true_angle / measured_angle")
            return

        fig, ax = plt.subplots(figsize=(6, 4))
        self._apply_style(ax)

        min_val, max_val = self._axis_limits(true_angle, measured_angle_mean)

        ax.plot(
            [min_val, max_val],
            [min_val, max_val],
            "k--",
            linewidth=2,
            label="идеальное совпадение"
        )

        ax.plot(
            true_angle,
            measured_angle_mean,
            color="tab:red",
            marker="s",
            linestyle="-",
            linewidth=1.5,
            markersize=7,
            label="среднее измеренное значение"
        )

        ax.set_xlabel("Истинный угол |φ|, град", fontsize=13)
        ax.set_ylabel("Средний измеренный угол |φ|, град", fontsize=13)
        ax.set_title("Угол: среднее измеренное значение на каждом моке", fontsize=14)
        ax.legend(fontsize=10)

        self._save(fig, "angle_comparison.png")

    def plot_time_series(self):
        """Distance over time: raw vs filtered."""
        frame_ids = self._series("frame_id")
        raw_distance = self._series("measured_distance")
        filtered_distance = self._series("filtered_distance")
        true_distance = self._series("true_distance")

        if not raw_distance:
            self._warn_missing("measured_distance")
            return

        if not frame_ids:
            frame_ids = list(range(len(raw_distance)))

        frame_ids, raw_distance = self._align_lengths(frame_ids, raw_distance)

        fig, ax = plt.subplots(figsize=(6, 4))
        self._apply_style(ax)

        ax.plot(
            frame_ids,
            raw_distance,
            color="tab:blue",
            marker="o",
            linewidth=1.5,
            markersize=4,
            label="сырые измерения"
        )

        if filtered_distance:
            frame_filtered, filtered_distance = self._align_lengths(frame_ids, filtered_distance)
            ax.plot(
                frame_filtered,
                filtered_distance,
                color="tab:red",
                marker="s",
                linewidth=1.5,
                markersize=4,
                label="оценка после фильтрации"
            )

        if true_distance:
            frame_true, true_distance = self._align_lengths(frame_ids, true_distance)
            ax.plot(
                frame_true,
                true_distance,
                color="tab:green",
                linestyle="--",
                linewidth=2,
                label="истинное значение"
            )

        ax.set_xlabel("Номер кадра", fontsize=13)
        ax.set_ylabel("Расстояние, м", fontsize=13)
        ax.set_title("Расстояние во времени", fontsize=14)
        ax.legend(fontsize=10)

        self._save(fig, "distance_time_series.png")

    def generate_all_plots(self):
        """Tạo tất cả biểu đồ yêu cầu."""
        if self.verbose:
            print("\n--- Generating Plots ---")

        self.plot_distance_comparison()
        self.plot_angle_comparison()
        self.plot_time_series()

        if self.verbose:
            print("✓ Đã tạo tất cả các biểu đồ")

    def _group_mean(self, x_key, y_key, use_abs=False):
        """
        Gom dữ liệu theo giá trị true rồi lấy trung bình measured.

        Args:
            x_key: true_distance hoặc true_angle
            y_key: measured_distance hoặc measured_angle
            use_abs: dùng abs cho cả true và measured

        Returns:
            x_sorted: list giá trị true đã group
            y_mean: list giá trị measured trung bình
        """
        groups = {}

        for row in self.metrics.iter_valid_detections():
            normalized = self.metrics.normalized_frame_values(row)

            x_value = normalized.get(x_key)
            y_value = normalized.get(y_key)

            if x_value is None or y_value is None:
                continue

            if use_abs:
                x_value = abs(x_value)
                y_value = abs(y_value)

            # Làm tròn để tránh lỗi group do float 0.30000000004
            x_value = round(x_value, 4)

            if x_value not in groups:
                groups[x_value] = []

            groups[x_value].append(y_value)

        x_sorted = sorted(groups.keys())
        y_mean = [
            sum(groups[x]) / len(groups[x])
            for x in x_sorted
        ]

        return x_sorted, y_mean

    def _series(self, column_key):
        values = []

        for row in self.metrics.iter_valid_detections():
            normalized = self.metrics.normalized_frame_values(row)

            if column_key in normalized:
                value = normalized[column_key]
            else:
                value = self.metrics.get_float(row, column_key)
                if column_key == "filtered_distance" and value is not None:
                    value = abs(value)

            if value is not None:
                values.append(value)

        return values

    def _paired_values(self, x_key, y_key):
        x_values = []
        y_values = []

        for row in self.metrics.iter_valid_detections():
            normalized = self.metrics.normalized_frame_values(row)

            x_value = normalized.get(x_key)
            y_value = normalized.get(y_key)

            if x_value is not None and y_value is not None:
                x_values.append(x_value)
                y_values.append(y_value)

        return x_values, y_values

    def _get_float(self, row, column_key):
        for column_name in self.COLUMN_ALIASES[column_key]:
            raw_value = row.get(column_name)

            if raw_value in (None, ""):
                continue

            try:
                return float(raw_value)
            except ValueError:
                continue

        return None

    @staticmethod
    def _align_lengths(x_values, y_values):
        count = min(len(x_values), len(y_values))
        return x_values[:count], y_values[:count]

    @staticmethod
    def _axis_limits(x_values, y_values):
        min_val = min(min(x_values), min(y_values))
        max_val = max(max(x_values), max(y_values))

        if abs(max_val - min_val) < 1e-9:
            padding = 1.0 if abs(max_val) < 1e-9 else abs(max_val) * 0.1
            return min_val - padding, max_val + padding

        padding = (max_val - min_val) * 0.05
        return min_val - padding, max_val + padding

    @staticmethod
    def _apply_style(ax):
        ax.grid(True, linestyle="--", linewidth=0.7, alpha=0.6)
        ax.tick_params(axis="both", labelsize=11)

    def _save(self, fig, filename):
        filepath = os.path.join(self.output_dir, filename)
        fig.tight_layout()
        fig.savefig(filepath, dpi=200, bbox_inches="tight")
        plt.close(fig)

        if self.verbose:
            print(f"✓ Saved plot: {filepath}")

    def _warn_missing(self, columns):
        if self.verbose:
            print(f"✗ Không đủ dữ liệu để vẽ: {columns}")