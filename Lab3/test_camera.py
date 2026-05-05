"""
test_camera.py
Test script - Kiểm tra kết nối CoppeliaSim và lấy ảnh từ camera
"""

import sys
import os
import cv2

# Import config và modules
import config
from coppelia.connection import CoppeliaConnection
from coppelia.sensors import SensorReader


def test_camera():
    """Test camera connection và lấy ảnh"""
    
    print("=" * 70)
    print("TEST CAMERA - ZeroMQ Remote API")
    print("=" * 70)

    conn = None
    try:
        # Step 1: Kết nối CoppeliaSim
        print("\n[1/4] Kết nối CoppeliaSim ZeroMQ...")
        conn = CoppeliaConnection(verbose=True)
        conn.connect()
        print("✓ Kết nối thành công")

        # Step 2: Lấy object handles
        print("\n[2/4] Lấy object handles...")
        vision_sensor_handle = conn.get_object_handle(config.VISION_SENSOR_NAME)
        if vision_sensor_handle == -1:
            print(f"✗ Không tìm thấy vision sensor: {config.VISION_SENSOR_NAME}")
            print("  Kiểm tra object trong scene có tên/path đúng: /Vision_Sensor")
            return False

        print(f"✓ Vision Sensor handle: {vision_sensor_handle}")

        # Step 3: Khởi tạo sensor reader
        print("\n[3/4] Khởi tạo SensorReader...")
        sensor_reader = SensorReader(conn.sim, verbose=True)
        print("✓ SensorReader initialized")

        # Step 4: Lấy ảnh
        print("\n[4/4] Lấy ảnh từ camera...")
        image, success = sensor_reader.get_camera_image(vision_sensor_handle)

        if not success or image is None:
            print("✗ Không lấy được ảnh từ camera")
            return False

        print(f"✓ Lấy được ảnh: shape={image.shape}, dtype={image.dtype}")

        # Lưu ảnh
        config.ensure_output_dirs()

        # Convert RGB to BGR for OpenCV
        image_bgr = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
        
        output_path = os.path.join(config.OUTPUT_IMAGES_DIR, "test_camera.png")
        if not cv2.imwrite(output_path, image_bgr):
            print(f"✗ Không lưu được ảnh: {output_path}")
            return False
        print(f"✓ Lưu ảnh: {output_path}")

        # Display info
        print("\n" + "=" * 70)
        print("THÔNG TIN CAMERA")
        print("=" * 70)
        print(f"Camera Width: {config.CAMERA_WIDTH} px")
        print(f"Camera Height: {config.CAMERA_HEIGHT} px")
        print(f"Camera FOV: {config.CAMERA_FOV}°")
        print(f"Image Shape: {image.shape}")
        print(f"Image Min: {image.min()}, Max: {image.max()}")
        print("=" * 70)

        print("\n✓ TEST THÀNH CÔNG!")
        print(f"Ảnh được lưu tại: {output_path}")

        return True

    except ConnectionError as e:
        print(f"\n✗ Lỗi kết nối: {e}")
        print("\nKiểm tra:")
        print("1. CoppeliaSim đang chạy?")
        print("2. Scene đã được mở?")
        print("3. ZeroMQ server chạy trên port 23000?")
        print("4. Tên object trong config.py khớp với scene?")
        return False

    except Exception as e:
        print(f"\n✗ Lỗi: {e}")
        import traceback
        traceback.print_exc()
        return False

    finally:
        if conn:
            conn.disconnect()


if __name__ == "__main__":
    success = test_camera()
    sys.exit(0 if success else 1)
