"""
experiment/metrics.py
Tính toán các metrics: sai số, tỷ lệ phát hiện thành công, v.v.
"""

import numpy as np
import csv


class MetricsCalculator:
    """Tính toán metrics từ dữ liệu log"""

    COLUMN_ALIASES = {
        'true_distance': ('true_distance', 'distance_true'),
        'measured_distance': ('measured_distance', 'distance_measured'),
        'true_angle': ('true_angle', 'angle_true', 'angle_true_deg'),
        'measured_angle': ('measured_angle', 'angle_measured', 'angle_measured_deg'),
        'filtered_distance': ('filtered_distance',),
        'frame_id': ('frame_id', 'frame_index'),
    }

    def __init__(self, log_filepath, verbose=True):
        """
        Khởi tạo calculator
        
        Args:
            log_filepath: Đường dẫn file CSV log
            verbose: In log hay không
        """
        self.log_filepath = log_filepath
        self.verbose = verbose
        self.data = []
        self._load_data()

    def _load_data(self):
        """Đọc dữ liệu từ file CSV"""
        try:
            with open(self.log_filepath, 'r') as f:
                reader = csv.DictReader(f)
                self.data = list(reader)

            if self.verbose:
                print(f"✓ Đã đọc {len(self.data)} dòng từ log")
                self.print_debug_frames(limit=10)

        except Exception as e:
            if self.verbose:
                print(f"✗ Lỗi khi đọc file log: {e}")
            self.data = []

    @staticmethod
    def normalize_angle_error_deg(error):
        """Normalize sai số góc line vô hướng về [-90°, 90°]."""
        error = (error + 180.0) % 360.0 - 180.0
        if error > 90.0:
            error -= 180.0
        elif error < -90.0:
            error += 180.0
        return error

    def get_float(self, row, column_key):
        """Đọc float theo alias cột, bỏ qua None/NaN/chuỗi rỗng."""
        for column_name in self.COLUMN_ALIASES[column_key]:
            raw_value = row.get(column_name)
            if raw_value in (None, ''):
                continue
            try:
                value = float(raw_value)
            except ValueError:
                continue
            if np.isfinite(value):
                return value
        return None

    @staticmethod
    def is_detection_success(row):
        try:
            return int(float(row.get('detection_success', 1))) == 1
        except (TypeError, ValueError):
            return False

    def iter_valid_detections(self):
        """Duyệt các frame detect thành công."""
        for row in self.data:
            if self.is_detection_success(row):
                yield row

    def normalized_frame_values(self, row):
        """Trả về các giá trị đã chuẩn hóa để tính metric/plot."""
        true_distance = self.get_float(row, 'true_distance')
        measured_distance = self.get_float(row, 'measured_distance')
        filtered_distance = self.get_float(row, 'filtered_distance')
        true_angle = self.get_float(row, 'true_angle')
        measured_angle = self.get_float(row, 'measured_angle')

        if true_distance is not None:
            true_distance = abs(true_distance)
        if measured_distance is not None:
            measured_distance = abs(measured_distance)
        if filtered_distance is not None:
            filtered_distance = abs(filtered_distance)

        distance_error = None
        if true_distance is not None and measured_distance is not None:
            distance_error = measured_distance - true_distance

        filtered_distance_error = None
        if true_distance is not None and filtered_distance is not None:
            filtered_distance_error = filtered_distance - true_distance

        angle_error = None
        measured_angle_for_compare = measured_angle
        if true_angle is not None and measured_angle is not None:
            angle_error = self.normalize_angle_error_deg(measured_angle - true_angle)
            measured_angle_for_compare = true_angle + angle_error

        return {
            'frame_id': self.get_float(row, 'frame_id'),
            'true_distance': true_distance,
            'measured_distance': measured_distance,
            'filtered_distance': filtered_distance,
            'true_angle': true_angle,
            'measured_angle': measured_angle_for_compare,
            'distance_error': distance_error,
            'filtered_distance_error': filtered_distance_error,
            'angle_error': angle_error,
        }

    def print_debug_frames(self, limit=10):
        """In debug metric cho các frame detect thành công đầu tiên."""
        printed = 0
        if not self.data:
            return

        print("\n--- Metric debug (first valid frames) ---")
        for row in self.iter_valid_detections():
            values = self.normalized_frame_values(row)
            if values['true_distance'] is None or values['measured_distance'] is None:
                continue

            print(
                "frame={frame_id:.0f} "
                "true_distance={true_distance:.4f} "
                "measured_distance={measured_distance:.4f} "
                "true_angle={true_angle:.4f} "
                "measured_angle={measured_angle:.4f} "
                "distance_error={distance_error:.4f} "
                "angle_error={angle_error:.4f}".format(
                    frame_id=values['frame_id'] if values['frame_id'] is not None else printed,
                    true_distance=values['true_distance'],
                    measured_distance=values['measured_distance'],
                    true_angle=values['true_angle'] if values['true_angle'] is not None else 0.0,
                    measured_angle=values['measured_angle'] if values['measured_angle'] is not None else 0.0,
                    distance_error=values['distance_error'] if values['distance_error'] is not None else 0.0,
                    angle_error=values['angle_error'] if values['angle_error'] is not None else 0.0,
                )
            )

            printed += 1
            if printed >= limit:
                break
        print("--- End metric debug ---\n")

    def calculate_detection_success_rate(self):
        """
        Tính tỷ lệ phát hiện thành công
        
        Returns:
            float: Tỷ lệ (0-1)
        """
        if not self.data:
            return 0.0

        try:
            successes = sum(1 for row in self.data if int(row.get('detection_success', 0)) == 1)
            total = len(self.data)
            rate = successes / total if total > 0 else 0.0

            if self.verbose:
                print(f"✓ Tỷ lệ phát hiện thành công: {rate * 100:.2f}% ({successes}/{total})")

            return rate

        except Exception as e:
            if self.verbose:
                print(f"✗ Lỗi khi tính detection rate: {e}")
            return 0.0

    def calculate_distance_statistics(self):
        """
        Tính các thống kê về sai số khoảng cách
        
        Returns:
            dict với keys: mean, std, min, max, median
        """
        try:
            errors = []
            for row in self.iter_valid_detections():
                values = self.normalized_frame_values(row)
                if values['distance_error'] is not None:
                    errors.append(values['distance_error'])

            if not errors:
                return None

            errors = np.array(errors)

            stats = {
                'mean': np.mean(errors),
                'std': np.std(errors),
                'min': np.min(errors),
                'max': np.max(errors),
                'median': np.median(errors),
                'rmse': np.sqrt(np.mean(errors ** 2)),
            }

            if self.verbose:
                print(f"✓ Thống kê sai số khoảng cách:")
                print(f"  - Mean: {stats['mean']:.4f} m")
                print(f"  - Std: {stats['std']:.4f} m")
                print(f"  - Min: {stats['min']:.4f} m")
                print(f"  - Max: {stats['max']:.4f} m")
                print(f"  - RMSE: {stats['rmse']:.4f} m")

            return stats

        except Exception as e:
            if self.verbose:
                print(f"✗ Lỗi khi tính distance statistics: {e}")
            return None

    def calculate_distance_filter_statistics(self):
        """So sánh sai số raw measured_distance và filtered_distance."""
        raw_errors = []
        filtered_errors = []

        for row in self.iter_valid_detections():
            values = self.normalized_frame_values(row)
            if values['distance_error'] is not None:
                raw_errors.append(values['distance_error'])
            if values['filtered_distance_error'] is not None:
                filtered_errors.append(values['filtered_distance_error'])

        raw_stats = self._error_stats(raw_errors)
        filtered_stats = self._error_stats(filtered_errors)

        result = {
            'raw': raw_stats,
            'filtered': filtered_stats,
        }

        if self.verbose:
            print("✓ Distance raw vs filtered:")
            self._print_named_stats("raw", raw_stats)
            self._print_named_stats("filtered", filtered_stats)

        return result

    def calculate_angle_statistics(self):
        """
        Tính các thống kê về sai số góc
        
        Returns:
            dict với keys: mean, std, min, max, median
        """
        try:
            errors = []
            for row in self.iter_valid_detections():
                values = self.normalized_frame_values(row)
                if values['angle_error'] is not None:
                    errors.append(values['angle_error'])

            if not errors:
                return None

            errors = np.array(errors)

            stats = {
                'mean': np.mean(errors),
                'std': np.std(errors),
                'min': np.min(errors),
                'max': np.max(errors),
                'median': np.median(errors),
                'rmse': np.sqrt(np.mean(errors ** 2)),
            }

            if self.verbose:
                print(f"✓ Thống kê sai số góc:")
                print(f"  - Mean: {stats['mean']:.4f}°")
                print(f"  - Std: {stats['std']:.4f}°")
                print(f"  - Min: {stats['min']:.4f}°")
                print(f"  - Max: {stats['max']:.4f}°")
                print(f"  - RMSE: {stats['rmse']:.4f}°")

            return stats

        except Exception as e:
            if self.verbose:
                print(f"✗ Lỗi khi tính angle statistics: {e}")
            return None

    def get_distance_errors(self):
        """Lấy danh sách tất cả sai số khoảng cách"""
        errors = []
        for row in self.iter_valid_detections():
            values = self.normalized_frame_values(row)
            if values['distance_error'] is not None:
                errors.append(values['distance_error'])
        return np.array(errors)

    @staticmethod
    def _error_stats(errors):
        if not errors:
            return None

        errors = np.array(errors, dtype=float)
        return {
            'mae': float(np.mean(np.abs(errors))),
            'rmse': float(np.sqrt(np.mean(errors ** 2))),
            'max_error': float(np.max(np.abs(errors))),
        }

    @staticmethod
    def _print_named_stats(name, stats):
        if stats is None:
            print(f"  - {name}: N/A")
            return
        print(
            f"  - {name}: "
            f"MAE={stats['mae']:.4f}, "
            f"RMSE={stats['rmse']:.4f}, "
            f"max={stats['max_error']:.4f}"
        )

    def get_angle_errors(self):
        """Lấy danh sách tất cả sai số góc"""
        errors = []
        for row in self.iter_valid_detections():
            values = self.normalized_frame_values(row)
            if values['angle_error'] is not None:
                errors.append(values['angle_error'])
        return np.array(errors)

    def get_data_by_test_type(self, test_type):
        """Lấy dữ liệu theo loại test"""
        return [row for row in self.data if row.get('test_type') == test_type]

    def print_summary(self):
        """In tóm tắt kết quả"""
        print("\n" + "=" * 60)
        print("SUMMARY REPORT")
        print("=" * 60)

        print(f"\nTotal frames: {len(self.data)}")

        det_rate = self.calculate_detection_success_rate()
        print(f"Detection rate: {det_rate * 100:.2f}%")

        print("\n--- Distance Error Statistics ---")
        dist_stats = self.calculate_distance_statistics()
        if dist_stats:
            for key, val in dist_stats.items():
                print(f"{key}: {val:.4f}")

        print("\n--- Angle Error Statistics ---")
        ang_stats = self.calculate_angle_statistics()
        if ang_stats:
            for key, val in ang_stats.items():
                print(f"{key}: {val:.4f}")

        print("\n" + "=" * 60)
