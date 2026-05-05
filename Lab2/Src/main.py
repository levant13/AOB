"""
main.py — Entry point cho Lab2 EKF demo.

Luồng thực thi:
  1. Kết nối CoppeliaSim, lấy pose ban đầu
  2. Khởi tạo EKF + DataLogger
  3. Chạy chuỗi di chuyển 8 giai đoạn (MoveController)
  4. Lưu log → CSV
  5. Dừng simulation
  6. Vẽ & lưu 3 đồ thị PNG
"""

import math
import os
import sys
import time

if __package__ is None or __package__ == "":
    sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from Src.robot      import Robot
from Src.ekf        import EKF
from Src.logger     import DataLogger
from Src.controller import MoveController
from Src.plotter    import plot_results

CSV_PATH = "Lab2/log_ekf.csv"
PLOT_DIR = "Lab2/plots"


def main() -> None:
    # ------------------------------------------------------------------
    # 1. Kết nối & khởi động simulation
    # ------------------------------------------------------------------
    robot = Robot()
    robot.connect()
    robot.list_scene_objects()

    # Đọc tọa độ beacon thật từ sim (trước start_simulation cũng được)
    beacons = robot.load_beacons_from_sim()
    print(f"[Beacons] Đã đọc {len(beacons)} beacon từ sim: "
          + ", ".join(f"{b['name']}=({b['x']:+.3f},{b['y']:+.3f})" for b in beacons))

    # Disable default Braitenberg script so we have direct motor control
    robot.disable_robot_script()

    robot.start_simulation()
    time.sleep(0.5)

    # ------------------------------------------------------------------
    # 2. Pose ban đầu → khởi tạo EKF + DataLogger
    # ------------------------------------------------------------------
    x0, y0, theta0 = robot.get_ground_truth()
    print(f"\n[GT] Pose ban đầu: x={x0:+.4f} m  y={y0:+.4f} m  "
          f"θ={math.degrees(theta0):+.2f}°")

    ekf = EKF(x0, y0, theta0)
    print(f"[EKF] Khởi tạo: {ekf.state_str()}")

    t0     = time.time()
    logger = DataLogger(t0=t0)
    logger.init_odometry(x0, y0, theta0)
    print("[Logger] Khởi tạo DataLogger.")

    # ------------------------------------------------------------------
    # 3. Chuỗi di chuyển
    # ------------------------------------------------------------------
    controller = MoveController(robot, ekf, logger, beacons=beacons)
    print("\nBắt đầu chuỗi di chuyển (EKF predict mỗi bước):")
    try:
        controller.run()
    except KeyboardInterrupt:
        print("\n[!] Ngắt bởi người dùng — dừng robot khẩn cấp.")
        robot.stop_motors()

    # ------------------------------------------------------------------
    # 4. Lưu log CSV
    # ------------------------------------------------------------------
    logger.save_csv(CSV_PATH)

    # ------------------------------------------------------------------
    # 5. Dừng simulation
    # ------------------------------------------------------------------
    robot.stop_simulation()
    time.sleep(0.5)
    print("Hoàn tất simulation!")

    # ------------------------------------------------------------------
    # 6. Vẽ đồ thị
    # ------------------------------------------------------------------
    print("\nVẽ đồ thị kết quả...")
    plot_results(CSV_PATH, out_dir=PLOT_DIR, beacons=beacons)
    print(f"Đồ thị đã lưu vào {PLOT_DIR}/")


if __name__ == "__main__":
    main()
