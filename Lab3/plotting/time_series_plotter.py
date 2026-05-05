"""
plotting/time_series_plotter.py
Vẽ chuỗi thời gian measured/filtered/true distance.
"""

import os
import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt


class TimeSeriesPlotter:
    """Plotter riêng cho biểu đồ distance theo frame/time."""

    def __init__(self, output_dir, verbose=True):
        self.output_dir = output_dir
        self.verbose = verbose

    def plot_distance_time_series(self, series_data, start_frame=None, end_frame=None):
        frame_id = series_data.get("frame_id", [])
        measured_distance = series_data.get("measured_distance", [])
        filtered_distance = series_data.get("filtered_distance", [])
        true_distance = series_data.get("true_distance", [])

        if not frame_id or not measured_distance:
            self._warn("Không đủ dữ liệu time series để vẽ")
            return None

        frame_id, measured_distance, filtered_distance, true_distance = self._filter_frame_range(
            frame_id,
            measured_distance,
            filtered_distance,
            true_distance,
            start_frame,
            end_frame,
        )

        if not frame_id:
            self._warn("Không có dữ liệu trong khoảng frame đã chọn")
            return None

        fig, ax = plt.subplots(figsize=(7, 4))
        self._apply_style(ax)

        ax.plot(
            frame_id,
            measured_distance,
            color="tab:blue",
            marker="o",
            linewidth=1.4,
            markersize=4,
            label="сырые измерения",
        )

        if filtered_distance and not np.all(np.isnan(filtered_distance)):
            ax.plot(
                frame_id,
                filtered_distance,
                color="tab:red",
                marker="s",
                linewidth=1.4,
                markersize=4,
                label="оценка после фильтрации",
            )

        if true_distance and not np.all(np.isnan(true_distance)):
            valid_true = [value for value in true_distance if np.isfinite(value)]
            if valid_true and max(valid_true) - min(valid_true) < 1e-9:
                ax.axhline(
                    valid_true[0],
                    color="tab:green",
                    linestyle="--",
                    linewidth=2,
                    label="истинное значение",
                )
            else:
                ax.plot(
                    frame_id,
                    true_distance,
                    color="tab:green",
                    linestyle="--",
                    linewidth=2,
                    label="истинное значение",
                )

        ax.set_xlabel("Номер кадра", fontsize=13)
        ax.set_ylabel("Расстояние, м", fontsize=13)
        ax.set_title("Расстояние во времени", fontsize=14)
        ax.legend(fontsize=10)

        filename = "distance_time_series.png"
        if start_frame is not None or end_frame is not None:
            start_label = int(frame_id[0])
            end_label = int(frame_id[-1])
            filename = f"distance_time_series_frames_{start_label}_{end_label}.png"

        return self._save(fig, filename)

    def plot_time_series_segments(self, series_data, segment_size=15):
        """Tự động chia dữ liệu thành nhiều đoạn nhỏ và vẽ từng ảnh riêng."""
        frame_id = series_data.get("frame_id", [])
        if not frame_id:
            self._warn("Không đủ dữ liệu time series để chia đoạn")
            return []

        saved_paths = []
        for start_index in range(0, len(frame_id), segment_size):
            end_index = min(start_index + segment_size, len(frame_id))
            segment_frames = frame_id[start_index:end_index]
            if not segment_frames:
                continue

            saved_path = self.plot_distance_time_series(
                series_data,
                start_frame=segment_frames[0],
                end_frame=segment_frames[-1],
            )
            if saved_path:
                saved_paths.append(saved_path)

        return saved_paths

    @staticmethod
    def _filter_frame_range(frame_id, measured_distance, filtered_distance, true_distance,
                            start_frame=None, end_frame=None):
        if start_frame is None and end_frame is None:
            return frame_id, measured_distance, filtered_distance, true_distance

        filtered_rows = []
        for index, frame in enumerate(frame_id):
            if start_frame is not None and frame < start_frame:
                continue
            if end_frame is not None and frame > end_frame:
                continue

            filtered_rows.append((
                frame,
                measured_distance[index],
                filtered_distance[index] if index < len(filtered_distance) else np.nan,
                true_distance[index] if index < len(true_distance) else np.nan,
            ))

        if not filtered_rows:
            return [], [], [], []

        frames, measured, filtered, true = zip(*filtered_rows)
        return list(frames), list(measured), list(filtered), list(true)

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
        return filepath

    def _warn(self, message):
        if self.verbose:
            print(f"✗ {message}")
