"""
plotting/distance_plotter.py
Vẽ biểu đồ true_distance vs mean_measured_distance.
"""

import os
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt


class DistancePlotter:
    """Plotter riêng cho case khoảng cách."""

    def __init__(self, output_dir, verbose=True):
        self.output_dir = output_dir
        self.verbose = verbose

    def plot_distance_comparison(self, distance_data):
        true_distance = distance_data.get("true_distance", [])
        mean_measured = distance_data.get("mean_measured_distance", [])

        if not true_distance or not mean_measured:
            self._warn("Không đủ dữ liệu khoảng cách để vẽ")
            return None

        fig, ax = plt.subplots(figsize=(6, 4))
        self._apply_style(ax)

        min_val, max_val = self._axis_limits(true_distance, mean_measured)
        ax.plot(
            [min_val, max_val],
            [min_val, max_val],
            "k--",
            linewidth=2,
            label="идеальное совпадение",
        )
        ax.plot(
            true_distance,
            mean_measured,
            color="tab:blue",
            marker="o",
            linewidth=1.8,
            markersize=7,
            label="измеренные значения",
        )

        ax.set_xlabel("Истинное расстояние, м", fontsize=13)
        ax.set_ylabel("Среднее измеренное расстояние, м", fontsize=13)
        ax.set_title("Расстояние", fontsize=14)
        ax.legend(fontsize=11)

        return self._save(fig, "distance_comparison.png")

    @staticmethod
    def _apply_style(ax):
        ax.grid(True, linestyle="--", linewidth=0.7, alpha=0.6)
        ax.tick_params(axis="both", labelsize=11)

    @staticmethod
    def _axis_limits(x_values, y_values):
        min_val = min(min(x_values), min(y_values))
        max_val = max(max(x_values), max(y_values))
        if abs(max_val - min_val) < 1e-9:
            padding = 1.0 if abs(max_val) < 1e-9 else abs(max_val) * 0.1
        else:
            padding = (max_val - min_val) * 0.08
        return min_val - padding, max_val + padding

    def _save(self, fig, filename):
        filepath = os.path.join(self.output_dir, filename)
        fig.tight_layout()
        fig.savefig(filepath, dpi=200, bbox_inches="tight")
        plt.close(fig)

        if self.verbose:
            print(f"✓ Saved plot: {filepath}")
        return filepath

    def _warn(self, message):
        if self.verbose:
            print(f"✗ {message}")
