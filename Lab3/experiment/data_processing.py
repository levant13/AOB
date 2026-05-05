"""
experiment/data_processing.py
Xử lý dữ liệu CSV riêng cho distance, angle và time-series plots.
"""

from collections import defaultdict
import math
import numpy as np


COLUMN_ALIASES = {
    "test_distance": ("test_distance", "true_distance", "distance_true"),
    "true_distance": ("true_distance", "distance_true", "test_distance"),
    "measured_distance": ("measured_distance", "distance_measured"),
    "filtered_distance": ("filtered_distance",),
    "test_angle": ("test_angle", "true_angle", "angle_true", "angle_true_deg"),
    "true_angle": ("true_angle", "angle_true", "angle_true_deg", "test_angle"),
    "measured_angle": ("measured_angle", "angle_measured", "angle_measured_deg"),
    "frame_id": ("frame_id", "frame_index"),
}


def group_distance_mean(data, group_by="test_distance", use_absolute=True, only_success=True):
    """
    Gom distance case theo test_distance/true_distance.

    Returns:
        true_distance, mean_measured_distance, count
    """
    groups = defaultdict(list)
    true_values_for_group = {}

    for row in data:
        if only_success and not _is_detection_success(row):
            continue

        group_value = _get_float(row, group_by)
        true_distance = _get_float(row, "true_distance")
        measured_distance = _get_float(row, "measured_distance")

        if group_value is None or true_distance is None or measured_distance is None:
            continue

        if use_absolute:
            group_value = abs(group_value)
            true_distance = abs(true_distance)
            measured_distance = abs(measured_distance)

        key = _round_key(group_value)
        groups[key].append(measured_distance)
        true_values_for_group.setdefault(key, true_distance)

    keys = sorted(groups.keys())
    return {
        "true_distance": [true_values_for_group[key] for key in keys],
        "mean_measured_distance": [float(np.mean(groups[key])) for key in keys],
        "count": [len(groups[key]) for key in keys],
    }


def group_angle_mean(data, group_by="test_angle", use_absolute=False, only_success=True):
    """
    Gom angle case theo test_angle/true_angle.

    Không dùng chung logic với distance. measured_angle được đưa về gần
    true_angle theo line vô hướng để không nhảy ±180°.
    """
    groups = defaultdict(list)
    true_values_for_group = {}

    for row in data:
        if only_success and not _is_detection_success(row):
            continue

        group_value = _get_float(row, group_by)
        true_angle = _get_float(row, "true_angle")
        measured_angle = _get_float(row, "measured_angle")

        if group_value is None or true_angle is None or measured_angle is None:
            continue

        measured_angle = true_angle + _normalize_undirected_error_deg(
            measured_angle - true_angle
        )

        if use_absolute:
            group_value = abs(group_value)
            true_angle = abs(true_angle)
            measured_angle = abs(measured_angle)

        key = _round_key(group_value)
        groups[key].append(measured_angle)
        true_values_for_group.setdefault(key, true_angle)

    keys = sorted(groups.keys())
    return {
        "true_angle": [true_values_for_group[key] for key in keys],
        "mean_measured_angle": [float(np.mean(groups[key])) for key in keys],
        "count": [len(groups[key]) for key in keys],
    }


def extract_time_series(data, use_absolute_distance=True):
    """
    Trích frame_id, true_distance, measured_distance, filtered_distance.
    """
    rows = sorted(
        data,
        key=lambda row: _get_float(row, "frame_id")
        if _get_float(row, "frame_id") is not None
        else math.inf,
    )

    frame_id = []
    true_distance = []
    measured_distance = []
    filtered_distance = []

    for index, row in enumerate(rows):
        frame = _get_float(row, "frame_id")
        true_value = _get_float(row, "true_distance")
        measured_value = _get_float(row, "measured_distance")
        filtered_value = _get_float(row, "filtered_distance")

        if use_absolute_distance:
            true_value = abs(true_value) if true_value is not None else None
            measured_value = abs(measured_value) if measured_value is not None else None
            filtered_value = abs(filtered_value) if filtered_value is not None else None

        frame_id.append(frame if frame is not None else index)
        true_distance.append(_nan_if_none(true_value))
        measured_distance.append(_nan_if_none(measured_value))
        filtered_distance.append(_nan_if_none(filtered_value))

    return {
        "frame_id": frame_id,
        "true_distance": true_distance,
        "measured_distance": measured_distance,
        "filtered_distance": filtered_distance,
    }


def _get_float(row, key):
    for column in COLUMN_ALIASES.get(key, (key,)):
        raw_value = row.get(column)
        if raw_value in (None, ""):
            continue
        try:
            value = float(raw_value)
        except (TypeError, ValueError):
            continue
        if np.isfinite(value):
            return value
    return None


def _is_detection_success(row):
    raw_value = row.get("detection_success", 1)
    try:
        return int(float(raw_value)) == 1
    except (TypeError, ValueError):
        return False


def _normalize_undirected_error_deg(error):
    error = (float(error) + 180.0) % 360.0 - 180.0
    if error > 90.0:
        error -= 180.0
    elif error < -90.0:
        error += 180.0
    return error


def _round_key(value, digits=6):
    return round(float(value), digits)


def _nan_if_none(value):
    return np.nan if value is None else value
