"""
coppelia/robot_control.py
Điều khiển robot trong CoppeliaSim - ZeroMQ API
"""

import config
import time


class RobotController:
    """Điều khiển robot trong CoppeliaSim"""

    def __init__(self, sim, robot_handle, verbose=True):
        """
        Khởi tạo controller
        
        Args:
            sim: sim object từ ZeroMQ client
            robot_handle: Handle của robot
            verbose: In log hay không
        """
        self.sim = sim
        self.robot_handle = robot_handle
        self.verbose = verbose
        self.left_motor_handle = None
        self.right_motor_handle = None

        if self.robot_handle is None or self.robot_handle == -1:
            raise ValueError("Robot handle không hợp lệ. Kiểm tra object /PioneerP3DX trong scene.")

        # Tìm motor handles
        self._find_motor_handles()

    def _find_motor_handles(self):
        """Tìm handles của left và right motors"""
        left_candidates = [
            config.LEFT_MOTOR_NAME,
            "/PioneerP3DX/leftMotor",
            "/PioneerP3DX/leftMotorJoint",
            "/PioneerP3DX/leftWheel",
        ]
        right_candidates = [
            config.RIGHT_MOTOR_NAME,
            "/PioneerP3DX/rightMotor",
            "/PioneerP3DX/rightMotorJoint",
            "/PioneerP3DX/rightWheel",
        ]

        self.left_motor_handle = self._find_first_object(left_candidates, "left motor")
        self.right_motor_handle = self._find_first_object(right_candidates, "right motor")

        if self.verbose and self.left_motor_handle is not None and self.right_motor_handle is not None:
            print(f"✓ Left motor handle: {self.left_motor_handle}")
            print(f"✓ Right motor handle: {self.right_motor_handle}")

    def _find_first_object(self, candidates, label):
        for path in candidates:
            try:
                return self.sim.getObject(path)
            except Exception:
                continue

        if self.verbose:
            print(f"✗ Không tìm thấy {label}. Candidates: {candidates}")
        return None

    def set_wheel_velocity(self, left_vel, right_vel):
        """
        Đặt vận tốc cho bánh xe trái và phải
        
        Args:
            left_vel: Vận tốc bánh trái (m/s)
            right_vel: Vận tốc bánh phải (m/s)
            
        Returns:
            success: bool
        """
        if self.sim is None or self.left_motor_handle is None or self.right_motor_handle is None:
            return False

        try:
            # Giới hạn vận tốc
            left_vel = max(config.MIN_MOTOR_VELOCITY, min(config.MAX_MOTOR_VELOCITY, left_vel))
            right_vel = max(config.MIN_MOTOR_VELOCITY, min(config.MAX_MOTOR_VELOCITY, right_vel))

            # Đặt vận tốc motor
            self.sim.setJointTargetVelocity(self.left_motor_handle, left_vel)
            self.sim.setJointTargetVelocity(self.right_motor_handle, right_vel)

            return True
        except Exception as e:
            if self.verbose:
                print(f"✗ Lỗi set_wheel_velocity: {e}")
            return False

    def stop_robot(self):
        """Dừng robot (đặt vận tốc = 0)"""
        return self.set_wheel_velocity(0.0, 0.0)

    def drive_forward(self, speed, duration):
        """
        Lái robot tiến thẳng
        
        Args:
            speed: Vận tốc (m/s)
            duration: Thời gian (giây) - không dùng nếu gọi trong loop timing
        """
        if not self.set_wheel_velocity(speed, speed):
            return False
        return self._run_for_duration(duration)

    def rotate_in_place(self, angular_speed, duration):
        """
        Quay robot ở chỗ (differential drive)
        
        Args:
            angular_speed: Vận tốc góc (rad/s) - dương = quay trái
            duration: Thời gian (giây) - không dùng nếu gọi trong loop timing
        """
        # Chuyển đổi vận tốc góc thành vận tốc bánh xe
        # v_left = angular_speed * wheelbase / 2
        # v_right = -angular_speed * wheelbase / 2
        vel = abs(angular_speed) * config.WHEEL_BASE / 2
        
        if angular_speed > 0:
            # Quay trái
            if not self.set_wheel_velocity(vel, -vel):
                return False
        else:
            # Quay phải
            if not self.set_wheel_velocity(-vel, vel):
                return False

        return self._run_for_duration(duration)

    def drive_arc(self, left_vel, right_vel, duration):
        """
        Lái theo cung (arc)
        
        Args:
            left_vel: Vận tốc bánh trái (m/s)
            right_vel: Vận tốc bánh phải (m/s)
            duration: Thời gian (giây) - không dùng nếu gọi trong loop timing
        """
        if not self.set_wheel_velocity(left_vel, right_vel):
            return False
        return self._run_for_duration(duration)

    def set_robot_pose(self, position, orientation):
        """
        Đặt vị trí và hướng của robot (teleport - không dùng trong motion control)
        
        Args:
            position: [x, y, z] - vị trí trong world frame
            orientation: [alpha, beta, gamma] - Euler angles (radian)
            
        Returns:
            success: bool
        """
        if self.sim is None:
            if self.verbose:
                print("✗ Chưa có sim object để điều khiển robot")
            return False

        try:
            # Set position
            self.sim.setObjectPosition(self.robot_handle, -1, position)

            # Set orientation
            self.sim.setObjectOrientation(self.robot_handle, -1, orientation)

            self._reset_robot_dynamics()

            if self.verbose:
                print(f"✓ Đặt pose robot: pos={position}, ori={orientation}")

            return True

        except Exception as e:
            if self.verbose:
                print(f"✗ Lỗi trong set_robot_pose: {e}")
            return False

    def set_robot_position(self, position):
        """
        Đặt chỉ vị trí của robot
        
        Args:
            position: [x, y, z] list
            
        Returns:
            success: bool
        """
        if self.sim is None:
            return False

        try:
            self.sim.setObjectPosition(self.robot_handle, -1, position)
            self._reset_robot_dynamics()
            return True
        except Exception as e:
            if self.verbose:
                print(f"✗ Lỗi trong set_robot_position: {e}")
            return False

    def set_robot_orientation(self, orientation):
        """
        Đặt chỉ hướng của robot
        
        Args:
            orientation: [alpha, beta, gamma] Euler angles (radian)
            
        Returns:
            success: bool
        """
        if self.sim is None:
            return False

        try:
            self.sim.setObjectOrientation(self.robot_handle, -1, orientation)
            self._reset_robot_dynamics()
            return True
        except Exception as e:
            if self.verbose:
                print(f"✗ Lỗi trong set_robot_orientation: {e}")
            return False

    def _reset_robot_dynamics(self):
        """Reset dynamic state sau khi teleport robot, nếu API hỗ trợ."""
        try:
            self.sim.resetDynamicObject(self.robot_handle)
        except Exception:
            pass

    def reset_to_start(self, pause_seconds=None):
        """
        Dừng robot và đặt về vị trí xuất phát
        
        Args:
            pause_seconds: Thời gian chờ ổn định (nếu None dùng config)
            
        Returns:
            success: bool
        """
        if pause_seconds is None:
            pause_seconds = config.RESET_PAUSE_SECONDS
        
        try:
            # Dừng robot
            self.stop_robot()
            self._pause(0.1)
            
            # Đặt về vị trí xuất phát
            self.set_robot_pose(config.START_POSITION, config.START_ORIENTATION)
            
            # Reset dynamics
            self._reset_robot_dynamics()
            
            # Chờ ổn định
            if pause_seconds > 0:
                self._pause(pause_seconds)
            
            if self.verbose:
                print(f"✓ Reset robot to start position")
            
            return True
            
        except Exception as e:
            if self.verbose:
                print(f"✗ Error in reset_to_start: {e}")
            return False

    def run_phase(self, phase_name, left_vel, right_vel, duration, step_callback=None):
        """
        Chạy robot trong một phase cố định
        
        Args:
            phase_name: Tên phase để in log
            left_vel: Vận tốc bánh trái (m/s)
            right_vel: Vận tốc bánh phải (m/s)
            duration: Thời gian phase (giây)
            step_callback: Hàm callback được gọi mỗi step (nếu dùng stepping mode)
                          Nhận tham số: sim_time (float)
                          Nên gọi sim.step() bên trong
            
        Returns:
            success: bool
        """
        if self.verbose:
            print(f"\n[PHASE] {phase_name} ({left_vel:.2f} m/s L, {right_vel:.2f} m/s R, {duration}s)")
        
        try:
            if not self.set_wheel_velocity(left_vel, right_vel):
                return False
            
            start_time = self.sim.getSimulationTime()
            
            # Chạy trong duration
            while self.sim.getSimulationTime() - start_time < duration:
                sim_time = self.sim.getSimulationTime()
                
                # Gọi callback nếu có (thường dùng để step simulation/capture frame).
                # Callback trả False thì kết thúc phase sớm.
                if step_callback is not None:
                    try:
                        keep_running = step_callback(sim_time)
                    except TypeError:
                        keep_running = step_callback()
                    if keep_running is False:
                        break
                else:
                    if config.USE_STEPPING and hasattr(self.sim, "step"):
                        self.sim.step()
                    else:
                        time.sleep(0.01)

                if not config.USE_STEPPING:
                    time.sleep(0.01)
            
            self.stop_robot()
            self.safe_wait(0.3)
            
            if self.verbose:
                print(f"✓ Phase {phase_name} completed")
            
            return True
            
        except Exception as e:
            if self.verbose:
                print(f"✗ Error in run_phase: {e}")
            return False

    def run_control_case(self, case, step_callback=None):
        """
        Reset robot về pose đầu case, chạy bằng wheel motors, rồi reset lại.

        Args:
            case: dict từ TestPositionGenerator.generate_control_cases()
            step_callback: callback được gọi trong lúc robot đang chạy

        Returns:
            success: bool
        """
        try:
            case_name = case.get('case_name', 'unnamed_case')

            if 'start_position' in case:
                config.START_POSITION = list(case['start_position'])
            if 'start_orientation' in case:
                config.START_ORIENTATION = list(case['start_orientation'])

            if self.verbose:
                print(f"Reset robot for case: {case_name}")

            if not self.reset_to_start(pause_seconds=0.5):
                return False

            success = self.run_phase(
                case_name,
                case.get('left_vel', 0.0),
                case.get('right_vel', 0.0),
                case.get('duration', config.PHASE_DURATION),
                step_callback=step_callback
            )

            if self.verbose:
                print("Case done. Reset robot to start.")

            return success

        except Exception as e:
            if self.verbose:
                print(f"✗ Error in run_control_case: {e}")
            return False

    def safe_wait(self, seconds):
        """Chờ ngắn, tương thích stepping mode."""
        try:
            self._pause(seconds)
            return True
        except Exception as e:
            if self.verbose:
                print(f"✗ Error in safe_wait: {e}")
            return False

    def _run_for_duration(self, duration):
        if duration is None or duration <= 0:
            return True

        try:
            start_time = self.sim.getSimulationTime()
            while self.sim.getSimulationTime() - start_time < duration:
                if config.USE_STEPPING and hasattr(self.sim, "step"):
                    self.sim.step()
                else:
                    time.sleep(0.01)
            return self.stop_robot()
        except Exception as e:
            if self.verbose:
                print(f"✗ Error in _run_for_duration: {e}")
            return False

    def _pause(self, seconds):
        if seconds is None or seconds <= 0:
            return

        if config.USE_STEPPING and hasattr(self.sim, "step"):
            start_time = self.sim.getSimulationTime()
            while self.sim.getSimulationTime() - start_time < seconds:
                self.sim.step()
        else:
            time.sleep(seconds)
