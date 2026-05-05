"""
coppelia/sensors.py
Lấy dữ liệu từ các sensor (camera, laser, etc.) - ZeroMQ API
"""

import numpy as np
import cv2
import config


def get_vision_image(sim, vision_sensor):
    """
    Lấy ảnh từ CoppeliaSim Vision Sensor bằng ZeroMQ và trả về OpenCV BGR.

    ZeroMQ API:
        img, res = sim.getVisionSensorImg(vision_sensor)
    """
    reader = SensorReader(sim, verbose=False)

    try:
        reader._handle_vision_sensor_once(vision_sensor)
        response = sim.getVisionSensorImg(vision_sensor)
        raw_img, resolution = reader._parse_image_response(response, vision_sensor)

        if raw_img is None or resolution is None:
            raise RuntimeError("Vision sensor không trả ảnh hoặc resolution")

        image_rgb = reader._raw_image_to_rgb(raw_img, resolution)
        return cv2.cvtColor(image_rgb, cv2.COLOR_RGB2BGR)

    except Exception as e:
        raise RuntimeError(f"Không lấy được ảnh từ /Vision_Sensor: {e}") from e


class SensorReader:
    """Đọc dữ liệu từ các sensor trong CoppeliaSim"""

    def __init__(self, sim, verbose=True):
        """
        Khởi tạo reader
        
        Args:
            sim: sim object từ ZeroMQ client (client.require('sim'))
            verbose: In log hay không
        """
        self.sim = sim
        self.verbose = verbose

    def get_camera_image(self, vision_sensor_handle):
        """
        Lấy ảnh RGB từ vision sensor bằng ZeroMQ Remote API
        
        Args:
            vision_sensor_handle: Handle của vision sensor
            
        Returns:
            image: numpy array shape (height, width, 3) với giá trị 0-255
            success: bool - True nếu lấy được ảnh
        """
        if vision_sensor_handle is None or vision_sensor_handle == -1:
            if self.verbose:
                print("✗ Vision sensor handle không hợp lệ")
            return None, False

        try:
            image_bgr = get_vision_image(self.sim, vision_sensor_handle)
            image_rgb = cv2.cvtColor(image_bgr, cv2.COLOR_BGR2RGB)
            return image_rgb, True

        except Exception as e:
            if self.verbose:
                print(f"✗ Lỗi trong get_camera_image: {e}")
            return None, False

    def get_camera_image_bgr(self, vision_sensor_handle):
        """Lấy ảnh OpenCV BGR từ vision sensor."""
        try:
            return get_vision_image(self.sim, vision_sensor_handle), True
        except Exception as e:
            if self.verbose:
                print(f"✗ Lỗi trong get_camera_image_bgr: {e}")
            return None, False

    def _handle_vision_sensor_once(self, vision_sensor_handle):
        """Render sensor một lần nếu CoppeliaSim cho phép."""
        try:
            self.sim.handleVisionSensor(vision_sensor_handle)
        except Exception:
            pass

    def _parse_image_response(self, response, vision_sensor_handle):
        """Tách raw image và resolution từ response của sim.getVisionSensorImg()."""
        if response is None:
            return None, None

        if isinstance(response, dict):
            raw_img = response["image"] if "image" in response else response.get("img")
            resolution = response["resolution"] if "resolution" in response else response.get("res")
            return raw_img, self._normalize_resolution(resolution)

        if isinstance(response, tuple) and len(response) >= 2:
            return response[0], self._normalize_resolution(response[1])

        if isinstance(response, list) and len(response) == 2 and self._looks_like_resolution(response[1]):
            return response[0], self._normalize_resolution(response[1])

        return response, self._get_vision_sensor_resolution(vision_sensor_handle)

    def _get_vision_sensor_resolution(self, vision_sensor_handle):
        """Lấy resolution khi API chỉ trả raw image."""
        for method_name in ("getVisionSensorRes", "getVisionSensorResolution"):
            try:
                resolution = getattr(self.sim, method_name)(vision_sensor_handle)
                normalized = self._normalize_resolution(resolution)
                if normalized is not None:
                    return normalized
            except Exception:
                pass

        return self._normalize_resolution((config.CAMERA_WIDTH, config.CAMERA_HEIGHT))

    @staticmethod
    def _looks_like_resolution(value):
        if not isinstance(value, (list, tuple)) or len(value) != 2:
            return False
        try:
            width = int(value[0])
            height = int(value[1])
            return width > 0 and height > 0
        except (TypeError, ValueError):
            return False

    def _normalize_resolution(self, resolution):
        if isinstance(resolution, dict):
            resolution = resolution["resolution"] if "resolution" in resolution else resolution.get("res")

        if not self._looks_like_resolution(resolution):
            return None

        return int(resolution[0]), int(resolution[1])

    def _raw_image_to_rgb(self, raw_img, resolution):
        """Convert bytes/list từ CoppeliaSim thành ảnh RGB OpenCV-compatible."""
        width, height = resolution
        flat = self._raw_to_uint8(raw_img)

        if flat.size == 0:
            raise ValueError("Vision sensor trả ảnh rỗng")

        pixel_count = width * height
        if flat.size == pixel_count * 3:
            channels = 3
        elif flat.size == pixel_count * 4:
            channels = 4
        elif flat.size == pixel_count:
            channels = 1
        else:
            raise ValueError(
                "Kích thước ảnh không khớp: "
                f"nhận {flat.size} values, resolution={width}x{height}"
            )

        image = flat.reshape((height, width, channels))

        if channels == 4:
            image = image[:, :, :3]
        elif channels == 1:
            image = cv2.cvtColor(image, cv2.COLOR_GRAY2RGB)

        if config.VISION_SENSOR_FLIP_VERTICAL:
            image = cv2.flip(image, 0)

        return np.ascontiguousarray(image)

    @staticmethod
    def _raw_to_uint8(raw_img):
        if isinstance(raw_img, (bytes, bytearray, memoryview)):
            return np.frombuffer(raw_img, dtype=np.uint8)

        if isinstance(raw_img, str):
            return np.frombuffer(raw_img.encode("latin1"), dtype=np.uint8)

        array = np.asarray(raw_img)
        if array.size == 0:
            return np.array([], dtype=np.uint8)

        array = array.reshape(-1)
        if array.dtype == np.uint8:
            return array

        if np.issubdtype(array.dtype, np.floating):
            max_value = float(np.nanmax(array))
            if max_value <= 1.0:
                array = array * 255.0
            return np.clip(array, 0, 255).astype(np.uint8)

        array = array.astype(np.int64, copy=False)
        return np.mod(array, 256).astype(np.uint8)

    def get_camera_image_depth(self, vision_sensor_handle):
        """
        Lấy depth map từ vision sensor (nếu có)
        
        Args:
            vision_sensor_handle: Handle của vision sensor
            
        Returns:
            depth_map: numpy array hoặc None
            success: bool
        """
        try:
            try:
                depth_response = self.sim.getVisionSensorDepth(vision_sensor_handle)
            except Exception:
                depth_response = self.sim.getVisionSensorDepthBuffer(vision_sensor_handle)

            if depth_response is None:
                return None, False

            if isinstance(depth_response, tuple) and len(depth_response) >= 2:
                depth = depth_response[0]
                resolution = self._normalize_resolution(depth_response[1])
            else:
                depth = depth_response
                resolution = self._get_vision_sensor_resolution(vision_sensor_handle)

            # Reshape depth buffer
            depth_array = np.array(depth, dtype=np.float32)
            width, height = resolution
            depth_array = depth_array.reshape((height, width))

            return depth_array, True

        except Exception as e:
            if self.verbose:
                print(f"✗ Lỗi trong get_camera_image_depth: {e}")
            return None, False

    def get_object_position(self, object_handle, relative_to_handle=-1):
        """
        Lấy vị trí (position) của object
        
        Args:
            object_handle: Handle của object
            relative_to_handle: Relative to object (default: world frame, -1)
            
        Returns:
            position: [x, y, z] list hoặc None
            success: bool
        """
        try:
            # ZeroMQ: getObjectPosition(handle, relativeToHandle)
            if relative_to_handle == -1:
                position = self.sim.getObjectPosition(object_handle, -1)
            else:
                position = self.sim.getObjectPosition(object_handle, relative_to_handle)

            if position is None:
                return None, False

            return list(position), True

        except Exception as e:
            if self.verbose:
                print(f"✗ Lỗi trong get_object_position: {e}")
            return None, False

    def get_object_orientation(self, object_handle, relative_to_handle=-1):
        """
        Lấy orientation (Euler angles) của object
        
        Args:
            object_handle: Handle của object
            relative_to_handle: Relative to object (default: world frame, -1)
            
        Returns:
            orientation: [alpha, beta, gamma] (radian) hoặc None
            success: bool
        """
        try:
            # ZeroMQ: getObjectOrientation(handle, relativeToHandle)
            if relative_to_handle == -1:
                orientation = self.sim.getObjectOrientation(object_handle, -1)
            else:
                orientation = self.sim.getObjectOrientation(object_handle, relative_to_handle)

            if orientation is None:
                return None, False

            return list(orientation), True

        except Exception as e:
            if self.verbose:
                print(f"✗ Lỗi trong get_object_orientation: {e}")
            return None, False

    def get_object_pose(self, object_handle, relative_to_handle=-1):
        """
        Lấy cả position và orientation của object
        
        Args:
            object_handle: Handle của object
            relative_to_handle: Relative to object (default: world frame, -1)
            
        Returns:
            pose: dict với keys 'position' [x,y,z] và 'orientation' [alpha,beta,gamma]
            success: bool
        """
        pos, pos_ok = self.get_object_position(object_handle, relative_to_handle)
        ori, ori_ok = self.get_object_orientation(object_handle, relative_to_handle)

        if pos_ok and ori_ok:
            return {
                'position': pos,
                'orientation': ori
            }, True
        else:
            return None, False
