"""
test_camera_pipeline.py
Test riêng ZeroMQ Vision Sensor + OpenCV line detection pipeline.
"""

import os
import sys

import cv2

import config
from coppelia.connection import CoppeliaConnection
from coppelia.sensors import get_vision_image
from vision.preprocessing import to_gray, gaussian_blur, canny_edges
from vision.line_detection import (
    detect_line_segments,
    collect_line_points,
    fit_single_line,
    draw_detected_line,
)
from vision.pose_estimation import estimate_line_pose


def test_camera_pipeline():
    config.ensure_output_dirs()

    conn = CoppeliaConnection(verbose=True)
    simulation_started = False

    try:
        conn.connect()
        vision_sensor = conn.get_object(config.VISION_SENSOR_NAME)

        if not conn.start_simulation():
            print("✗ Không thể start simulation")
            return False
        simulation_started = True

        conn.step()

        frame_bgr = get_vision_image(conn.sim, vision_sensor)
        gray = to_gray(frame_bgr)
        blur = gaussian_blur(gray)
        edges = canny_edges(blur)

        lines = detect_line_segments(edges)
        points = collect_line_points(lines)
        fitted_line = fit_single_line(points)

        detected_bgr = frame_bgr.copy()
        if fitted_line is not None:
            detected_bgr = draw_detected_line(frame_bgr, fitted_line)
            pose = estimate_line_pose(fitted_line, frame_bgr.shape)
            print("✓ Detect line thành công")
            print(f"  angle: {pose['angle_deg']:.3f} deg")
            print(f"  distance: {pose['distance']:.3f} {pose['distance_unit']}")
            print(f"  segments: {0 if lines is None else len(lines)}")
        else:
            print("✗ Không phát hiện được line")

        raw_path = os.path.join(config.OUTPUT_IMAGES_DIR, "test_raw.png")
        edges_path = os.path.join(config.OUTPUT_IMAGES_DIR, "test_edges.png")
        detected_path = os.path.join(config.OUTPUT_IMAGES_DIR, "test_detected_line.png")

        cv2.imwrite(raw_path, frame_bgr)
        cv2.imwrite(edges_path, edges)
        cv2.imwrite(detected_path, detected_bgr)

        print(f"✓ Saved: {raw_path}")
        print(f"✓ Saved: {edges_path}")
        print(f"✓ Saved: {detected_path}")

        return fitted_line is not None

    except Exception as e:
        print(f"✗ Lỗi test_camera_pipeline: {e}")
        return False

    finally:
        if simulation_started:
            conn.stop_simulation()
        conn.disconnect()


if __name__ == "__main__":
    success = test_camera_pipeline()
    sys.exit(0 if success else 1)
