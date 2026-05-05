"""
vision/calibration.py
Hiệu chuẩn camera: chuyển đổi từ pixel sang mét
"""

import numpy as np
import config


class CameraCalibration:
    """Hiệu chuẩn camera"""

    def __init__(self, image_width=None, image_height=None, fov=None, 
                 camera_height=None, verbose=True):
        """
        Khởi tạo calibration
        
        Args:
            image_width: Độ rộng ảnh (pixels) - default từ config
            image_height: Độ cao ảnh (pixels) - default từ config
            fov: Field of view (degrees) - default từ config
            camera_height: Chiều cao camera từ mặt đất - default từ config
            verbose: In log hay không
        """
        self.image_width = image_width or config.CAMERA_WIDTH
        self.image_height = image_height or config.CAMERA_HEIGHT
        self.fov = fov or config.CAMERA_FOV
        self.camera_height = camera_height or config.CAMERA_HEIGHT_FROM_GROUND
        self.verbose = verbose

        # Tính pixels per meter
        self._calculate_calibration()

    def _calculate_calibration(self):
        """Tính toán calibration parameters"""
        try:
            self.view_width_m, self.view_height_m = self._estimate_view_size(
                self.image_width,
                self.image_height
            )

            self.meters_per_pixel_x = self.view_width_m / self.image_width
            self.meters_per_pixel_y = self.view_height_m / self.image_height
            self.meters_per_pixel = (self.meters_per_pixel_x + self.meters_per_pixel_y) / 2.0
            self.pixels_per_meter_x = 1.0 / self.meters_per_pixel_x
            self.pixels_per_meter_y = 1.0 / self.meters_per_pixel_y
            self.pixels_per_meter = 1.0 / self.meters_per_pixel

            if self.verbose:
                print(f"✓ Calibration:")
                print(f"  - FOV: {self.fov}°")
                print(f"  - Image width: {self.image_width} pixels")
                print(f"  - Image height: {self.image_height} pixels")
                print(f"  - Camera height: {self.camera_height} m")
                print(f"  - View size: {self.view_width_m:.4f} x {self.view_height_m:.4f} m")
                print(f"  - Meters per pixel X: {self.meters_per_pixel_x:.6f} m/pixel")
                print(f"  - Meters per pixel Y: {self.meters_per_pixel_y:.6f} m/pixel")

        except Exception as e:
            if self.verbose:
                print(f"✗ Lỗi trong _calculate_calibration: {e}")
            self.pixels_per_meter = 1.0
            self.pixels_per_meter_x = 1.0
            self.pixels_per_meter_y = 1.0
            self.meters_per_pixel = 1.0
            self.meters_per_pixel_x = 1.0
            self.meters_per_pixel_y = 1.0
            self.view_width_m = float(self.image_width)
            self.view_height_m = float(self.image_height)

    def _estimate_view_size(self, image_width, image_height):
        """Ước lượng kích thước vùng nhìn trên mặt đất cho camera top-down."""
        if config.PIXELS_PER_METER:
            view_width_m = image_width / config.PIXELS_PER_METER
            view_height_m = image_height / config.PIXELS_PER_METER
            return view_width_m, view_height_m

        fov_rad = np.radians(self.fov)
        view_width_m = 2.0 * self.camera_height * np.tan(fov_rad / 2.0)
        view_height_m = view_width_m * (image_height / image_width)
        return view_width_m, view_height_m

    def pixel_to_meter(self, pixel_distance):
        """
        Chuyển đổi khoảng cách pixel sang mét
        
        Args:
            pixel_distance: Khoảng cách tính bằng pixel
            
        Returns:
            meter_distance: Khoảng cách tính bằng mét
        """
        return pixel_distance * self.meters_per_pixel

    def meter_to_pixel(self, meter_distance):
        """
        Chuyển đổi khoảng cách mét sang pixel
        
        Args:
            meter_distance: Khoảng cách tính bằng mét
            
        Returns:
            pixel_distance: Khoảng cách tính bằng pixel
        """
        return meter_distance * self.pixels_per_meter

    def image_line_to_robot_frame(self, line_params, image_shape):
        """
        Chuyển line fit trong ảnh pixel sang robot frame, giả sử camera top-down.

        Args:
            line_params: [vx, vy, x0, y0] trong ảnh pixel
            image_shape: shape của ảnh RGB/gray

        Returns:
            numpy array [vx, vy, x0, y0] trong robot frame, đơn vị mét
        """
        try:
            vx_px, vy_px, x0_px, y0_px = line_params
            height, width = image_shape[:2]

            meters_per_pixel_x, meters_per_pixel_y = self._meters_per_pixel_for_shape(
                width,
                height
            )
            center_x = (width - 1) / 2.0
            center_y = (height - 1) / 2.0

            # Pixel: +x sang phải, +y xuống dưới.
            # Robot top-down quy ước: +x phía trước ảnh, +y sang trái ảnh.
            x0_robot = (center_y - y0_px) * meters_per_pixel_y
            y0_robot = -(x0_px - center_x) * meters_per_pixel_x

            vx_robot = -vy_px * meters_per_pixel_y
            vy_robot = -vx_px * meters_per_pixel_x

            norm = np.sqrt(vx_robot ** 2 + vy_robot ** 2)
            if norm < 1e-9:
                return None

            return np.array(
                [vx_robot / norm, vy_robot / norm, x0_robot, y0_robot],
                dtype=np.float32
            )

        except Exception as e:
            if self.verbose:
                print(f"✗ Lỗi trong image_line_to_robot_frame: {e}")
            return None

    def _meters_per_pixel_for_shape(self, image_width, image_height):
        view_width_m, view_height_m = self._estimate_view_size(image_width, image_height)
        return view_width_m / image_width, view_height_m / image_height

    def get_calibration_info(self):
        """
        Trả về thông tin calibration
        
        Returns:
            dict với các tham số calibration
        """
        return {
            'image_width': self.image_width,
            'image_height': self.image_height,
            'fov': self.fov,
            'camera_height': self.camera_height,
            'view_width_m': self.view_width_m,
            'view_height_m': self.view_height_m,
            'pixels_per_meter': self.pixels_per_meter,
            'pixels_per_meter_x': self.pixels_per_meter_x,
            'pixels_per_meter_y': self.pixels_per_meter_y,
            'meters_per_pixel': self.meters_per_pixel,
            'meters_per_pixel_x': self.meters_per_pixel_x,
            'meters_per_pixel_y': self.meters_per_pixel_y,
        }
