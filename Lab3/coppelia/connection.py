"""
coppelia/connection.py
Kết nối và quản lý CoppeliaSim ZeroMQ Remote API
"""

import time

try:
    import zmq
except ImportError:
    zmq = None

try:
    from coppeliasim_zmqremoteapi_client import RemoteAPIClient
    REMOTE_API_IMPORT_ERROR = None
except ImportError as exc:
    RemoteAPIClient = None
    REMOTE_API_IMPORT_ERROR = exc

import config


class CoppeliaConnection:
    """Quản lý kết nối với CoppeliaSim ZeroMQ Remote API"""

    def __init__(self, verbose=True):
        """
        Khởi tạo kết nối
        
        Args:
            verbose: In log chi tiết hay không
        """
        self.client = None
        self.sim = None
        self.verbose = verbose
        self.connected = False
        self.handles = {}

    def connect(self):
        """Kết nối tới CoppeliaSim ZeroMQ Remote API"""
        if self.verbose:
            print(f"Đang kết nối tới CoppeliaSim ZeroMQ ({config.COPPELIA_IP}:{config.COPPELIA_PORT})...")

        if RemoteAPIClient is None:
            raise ConnectionError(
                "Thiếu package ZeroMQ Remote API client.\n"
                "Cài đặt bằng: python -m pip install -r requirements.txt\n"
                f"Chi tiết: {REMOTE_API_IMPORT_ERROR}"
            )

        try:
            self.client = RemoteAPIClient(
                host=config.COPPELIA_IP,
                port=config.COPPELIA_PORT
            )
            self._configure_timeout()

            self.sim = self.client.require("sim")
            simulation_state = self.sim.getSimulationState()

            self.connected = True
            if self.verbose:
                print("✓ Kết nối thành công")
                print(f"✓ Simulation state: {simulation_state}")

            return True

        except Exception as e:
            self.connected = False
            self.client = None
            self.sim = None
            raise ConnectionError(
                "Không thể kết nối tới CoppeliaSim ZeroMQ Remote API.\n"
                "Kiểm tra:\n"
                "  1. CoppeliaSim đang mở.\n"
                "  2. Scene đã được load.\n"
                f"  3. Log có dòng: ZeroMQ Remote API server starting (rpcPort={config.COPPELIA_PORT}).\n"
                "  4. Đã cài pyzmq, cbor2, coppeliasim-zmqremoteapi-client.\n"
                f"Chi tiết lỗi: {e}"
            ) from e

    def _configure_timeout(self):
        """Đặt timeout cho socket nếu client expose socket pyzmq."""
        if zmq is None or self.client is None:
            return

        for attr_name in ("socket", "_socket", "sock"):
            socket = getattr(self.client, attr_name, None)
            if socket is not None and hasattr(socket, "setsockopt"):
                socket.setsockopt(zmq.RCVTIMEO, config.CONNECTION_TIMEOUT)
                socket.setsockopt(zmq.SNDTIMEO, config.CONNECTION_TIMEOUT)
                socket.setsockopt(zmq.LINGER, 0)
                return

    def disconnect(self):
        """Ngắt kết nối"""
        if self.connected:
            try:
                # ZeroMQ client không cần disconnect rõ ràng
                self.client = None
                self.sim = None
                self.connected = False
                if self.verbose:
                    print("✓ Ngắt kết nối thành công")
            except Exception as e:
                print(f"✗ Lỗi khi disconnect: {e}")

    def get_object_handle(self, obj_name):
        """
        Lấy handle của object trong scene
        
        Args:
            obj_name: Tên object trong scene (VD: /PioneerP3DX)
            
        Returns:
            handle (int) hoặc -1 nếu không tìm thấy
        """
        if not self.connected or self.sim is None:
            if self.verbose:
                print(f"✗ Không kết nối CoppeliaSim")
            return -1

        try:
            handle = self.sim.getObject(obj_name)
            self.handles[obj_name] = handle
            if self.verbose:
                print(f"✓ Tìm thấy object '{obj_name}' với handle {handle}")
            return handle

        except Exception as e:
            if self.verbose:
                print(f"✗ Không tìm thấy object: {obj_name}")
                print(f"   Lỗi: {e}")
            return -1

    def get_object(self, path):
        """Lấy object handle theo path ZeroMQ, ví dụ /Vision_Sensor."""
        handle = self.get_object_handle(path)
        if handle == -1:
            raise RuntimeError(f"Không tìm thấy object trong CoppeliaSim: {path}")
        return handle

    def get_all_handles(self):
        """Lấy handle của tất cả objects cần thiết"""
        if self.verbose:
            print("\n--- Lấy Object Handles ---")

        objects = [
            config.ROBOT_NAME,
            config.VISION_SENSOR_NAME,
            config.LINE_OBJECT_NAME,
            config.FLOOR_NAME,
        ]

        for obj_name in objects:
            self.get_object_handle(obj_name)

        return self.handles

    def start_simulation(self):
        """Bắt đầu simulation"""
        if not self.connected or self.sim is None:
            return False

        try:
            if self.is_simulation_running():
                if self.verbose:
                    print("✓ Simulation đang chạy")
                return True

            self.sim.startSimulation()
            if self.verbose:
                print("✓ Simulation đã bắt đầu")
            time.sleep(0.5)
            return True
        except Exception as e:
            if self.verbose:
                print(f"✗ Lỗi khi bắt đầu simulation: {e}")
            return False

    def stop_simulation(self):
        """Dừng simulation"""
        if not self.connected or self.sim is None:
            return False

        try:
            if not self.is_simulation_running():
                if self.verbose:
                    print("✓ Simulation đã dừng sẵn")
                return True

            self.sim.stopSimulation()
            if self.verbose:
                print("✓ Simulation đã dừng")
            time.sleep(0.5)
            return True
        except Exception as e:
            if self.verbose:
                print(f"✗ Lỗi khi dừng simulation: {e}")
            return False

    def step(self):
        """Chạy một simulation step nếu ZeroMQ client hỗ trợ stepping."""
        if not self.connected or self.sim is None:
            return False

        try:
            if self.client is not None and hasattr(self.client, "step"):
                self.client.step()
            elif hasattr(self.sim, "step"):
                self.sim.step()
            return True
        except Exception as e:
            if self.verbose:
                print(f"✗ Lỗi khi simulation step: {e}")
            return False

    def is_simulation_running(self):
        """Kiểm tra xem simulation có đang chạy không"""
        if not self.connected or self.sim is None:
            return False

        try:
            state = self.sim.getSimulationState()
            stopped_state = getattr(self.sim, "simulation_stopped", 0)
            return state != stopped_state
        except Exception:
            return False

    def __del__(self):
        """Dọn dẹp khi object bị hủy"""
        if self.connected:
            self.disconnect()
