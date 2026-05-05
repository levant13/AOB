"""
robot.py — Lớp Robot bao gồm:
  - Kết nối CoppeliaSim qua ZMQ Remote API
  - Lấy / đặt tốc độ bánh (có thêm Gaussian noise)
  - Đọc ground-truth pose
  - Tạo noisy beacon measurements
"""

import math
import random

import numpy as np
from coppeliasim_zmqremoteapi_client import RemoteAPIClient

from Src.config import (
    WHEEL_RADIUS, WHEEL_BASE,
    NOISE_STD_WL, NOISE_STD_WR,
    MEAS_STD_RANGE, MEAS_STD_BEARING,
)


class Robot:
    """
    Quản lý toàn bộ tương tác với CoppeliaSim cho robot PioneerP3DX.

    Sử dụng:
        robot = Robot()
        robot.connect()
        robot.start_simulation()
        x, y, th = robot.get_ground_truth()
        wl, wr   = robot.set_motors(left_cmd, right_cmd)   # trả về noisy values
        z        = robot.get_noisy_measurement(beacon)
        robot.stop_simulation()
    """

    def __init__(self, host: str = "localhost", port: int = 23000):
        self._host = host
        self._port = port

        self._client = None
        self.sim     = None

        # Handles — được điền sau khi connect
        self.robot_handle: int = -1
        self.left_handle:  int = -1
        self.right_handle: int = -1

    # -------------------------------------------------------------------------
    # Kết nối & vòng đời simulation
    # -------------------------------------------------------------------------
    def connect(self) -> None:
        """Kết nối tới CoppeliaSim và lấy handle robot + 2 motor."""
        print(f"[Robot] Đang kết nối {self._host}:{self._port}...")
        self._client = RemoteAPIClient(host=self._host, port=self._port)
        self.sim     = self._client.require("sim")
        print("[Robot] Kết nối thành công!")

        version = self.sim.getInt32Param(self.sim.intparam_program_full_version)
        print(f"[Robot] CoppeliaSim version code: {version}")

        self.robot_handle = self.sim.getObject("/PioneerP3DX")
        self.left_handle  = self.sim.getObject("/PioneerP3DX/leftMotor")
        self.right_handle = self.sim.getObject("/PioneerP3DX/rightMotor")
        print(
            f"[Robot] Handles — robot:{self.robot_handle}  "
            f"left:{self.left_handle}  right:{self.right_handle}"
        )

    def get_sim_time(self) -> float:
        """Trả về sim-time hiện tại (giây) từ CoppeliaSim."""
        return self.sim.getSimulationTime()

    def start_simulation(self) -> None:
        """Bắt đầu simulation."""
        self.sim.startSimulation()
        print("[Robot] Simulation bắt đầu.")

    def stop_simulation(self) -> None:
        """Dừng simulation."""
        self.sim.stopSimulation()
        print("[Robot] Simulation dừng.")

    def disable_robot_script(self) -> None:
        """
        Disable the default PioneerP3DX Braitenberg obstacle-avoidance script
        so that external API motor commands are not overridden each sim step.
        Must be called after connect() and before start_simulation().
        """
        try:
            robot_scripts = self.sim.getObjectsInTree(
                self.robot_handle, self.sim.object_script_type, 0
            )
            if not robot_scripts:
                print("[Robot] No robot script found — motor control is direct.")
                return
            sh = robot_scripts[0]
            passive_script = (
                "sim=require'sim'\n\n"
                "function sysCall_init()\nend\n\n"
                "function sysCall_actuation()\n"
                "    -- Motor control disabled: external API controls motors directly\n"
                "end\n\n"
                "function sysCall_cleanup()\nend\n"
            )
            self.sim.setScriptStringParam(
                sh, self.sim.scriptstringparam_text, passive_script
            )
            print("[Robot] Robot Lua script disabled — external API has direct motor control.")
        except Exception as e:
            print(f"[Robot] Warning: could not disable robot script: {e}")

    def stop_motors(self) -> None:
        """Dừng khẩn cấp 2 bánh."""
        self.sim.setJointTargetVelocity(self.left_handle,  0.0)
        self.sim.setJointTargetVelocity(self.right_handle, 0.0)

    def load_beacons_from_sim(self) -> list:
        """
        Đọc tọa độ thật của BC1–BC4 từ CoppeliaSim.
        Trả về list dict: [{"id": 1, "name": "BC1", "x": ..., "y": ...}, ...]
        Gọi sau connect(), trước hoặc sau start_simulation().
        """
        beacons = []
        for i in range(1, 5):
            h   = self.sim.getObject(f"/BC{i}")
            pos = self.sim.getObjectPosition(h, -1)
            beacons.append({"id": i, "name": f"BC{i}", "x": pos[0], "y": pos[1]})
            print(f"[Robot] BC{i}: handle={h}  x={pos[0]:+.4f}  y={pos[1]:+.4f}")
        return beacons

    def list_scene_objects(self) -> None:
        """In danh sách tất cả object trong scene."""
        objects = self.sim.getObjectsInTree(self.sim.handle_scene)
        print("\n[Robot] Danh sách objects trong scene:")
        for h in objects:
            name     = self.sim.getObjectAlias(h, 1)
            obj_type = self.sim.getObjectType(h)
            print(f"  - [{h}] {name} (type: {obj_type})")

    # -------------------------------------------------------------------------
    # Sensors
    # -------------------------------------------------------------------------
    def get_ground_truth(self) -> tuple[float, float, float]:
        """
        Lấy pose thực (x, y, θ) từ CoppeliaSim.
        θ là góc yaw (rz) theo ZYX Euler convention.
        """
        pos = self.sim.getObjectPosition(self.robot_handle, -1)
        ori = self.sim.getObjectOrientation(self.robot_handle, -1)
        return pos[0], pos[1], ori[2]

    def get_wheel_velocities(self) -> tuple[float, float]:
        """
        Đọc tốc độ góc thực tế của 2 bánh (rad/s).
        Lưu ý: chỉ đọc đúng khi robot đang chạy.
        """
        wl = self.sim.getJointVelocity(self.left_handle)
        wr = self.sim.getJointVelocity(self.right_handle)
        return wl, wr

    def get_noisy_measurement(self, beacon: dict) -> np.ndarray:
        """
        Mô phỏng cảm biến beacon: đo từ GT pose, thêm Gaussian noise.
        Trả về z = [range_noisy, bearing_noisy]  (2,).
        """
        x, y, theta = self.get_ground_truth()
        dx  = beacon["x"] - x
        dy  = beacon["y"] - y
        d   = math.sqrt(dx**2 + dy**2)
        phi = math.atan2(dy, dx) - theta
        phi = math.atan2(math.sin(phi), math.cos(phi))

        d_noisy   = d   + random.gauss(0.0, MEAS_STD_RANGE)
        phi_noisy = phi + random.gauss(0.0, MEAS_STD_BEARING)
        phi_noisy = math.atan2(math.sin(phi_noisy), math.cos(phi_noisy))
        return np.array([d_noisy, phi_noisy])

    # -------------------------------------------------------------------------
    # Actuators
    # -------------------------------------------------------------------------
    def set_motors(self, wl_cmd: float, wr_cmd: float,
                   add_noise: bool = True) -> tuple[float, float]:
        """
        Đặt tốc độ 2 bánh (rad/s).
        Nếu add_noise=True, thêm Gaussian noise trước khi gửi lệnh.
        Trả về (wl_actual, wr_actual) — giá trị thực gửi xuống.
        """
        if add_noise:
            wl = wl_cmd + random.gauss(0.0, NOISE_STD_WL)
            wr = wr_cmd + random.gauss(0.0, NOISE_STD_WR)
        else:
            wl, wr = wl_cmd, wr_cmd

        self.sim.setJointTargetVelocity(self.left_handle,  wl)
        self.sim.setJointTargetVelocity(self.right_handle, wr)
        return wl, wr
