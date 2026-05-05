"""
main.py
Chạy time-based line detection với motor control.
Robot chạy theo kịch bản 5 phase, capture frame mỗi 1 giây.
"""

import os
import sys
import time
import numpy as np

import config
from coppelia.connection import CoppeliaConnection
from coppelia.sensors import SensorReader
from coppelia.robot_control import RobotController
from experiment.distance_case_runner import DistanceCaseRunner
from experiment.angle_case_runner import AngleCaseRunner
from experiment.test_positions import TestPositionGenerator
from plotting.plot_results import ResultsPlotter


class ExperimentRunner:
    """Chạy thí nghiệm time-based line detection"""

    def __init__(self, sim, conn, verbose=True):
        self.sim = sim
        self.conn = conn
        self.verbose = verbose
        
        self.robot_controller = None
        self.sensor_reader = None
        self.distance_case_runner = None
        self.angle_case_runner = None
        
        self.robot_handle = None
        self.vision_sensor_handle = None
        self.line_reference_handle = None
        
        self.line_reference_pos = None
        self.line_reference_ori = None
        self.meters_per_pixel = None
        self.control_cases = []
        self.current_case = None
        self.current_case_start_time = 0.0
        
        self.frame_id = 0
        self.frame_in_case = 0
        self.last_capture_time = None

    def initialize(self):
        """Khởi tạo tất cả modules"""
        try:
            print("\n[1/4] Getting object handles...")
            
            # Lấy handles
            self.robot_handle = self.sim.getObject(config.ROBOT_NAME)
            self.vision_sensor_handle = self.sim.getObject(config.VISION_SENSOR_NAME)
            
            try:
                self.line_reference_handle = self.sim.getObject(config.LINE_OBJECT_NAME)
                print(f"✓ Found LineReference")
            except:
                self.line_reference_handle = None
                print(f"⚠ LineReference not found (optional)")
            
            print(f"✓ Robot handle: {self.robot_handle}")
            print(f"✓ Vision sensor handle: {self.vision_sensor_handle}")

            start_position = self.sim.getObjectPosition(self.robot_handle, -1)
            start_orientation = self.sim.getObjectOrientation(self.robot_handle, -1)
            config.START_POSITION = list(start_position)
            config.START_ORIENTATION = list(start_orientation)
            print(f"✓ Start pose from simulation: pos={config.START_POSITION}, ori={config.START_ORIENTATION}")
            
            self._clear_old_logs()

            # Khởi tạo controllers
            print("\n[2/4] Initializing controllers...")
            self.robot_controller = RobotController(self.sim, self.robot_handle, verbose=self.verbose)
            self.sensor_reader = SensorReader(self.sim, verbose=self.verbose)
            print("✓ RobotController initialized")
            print("✓ SensorReader initialized")

            self.control_cases = TestPositionGenerator(
                config.LINE_START_POINT,
                config.LINE_END_POINT,
                verbose=self.verbose
            ).generate_control_cases(start_z=config.START_POSITION[2])
            
            # Khởi tạo case runners - không dùng detection_log.csv nữa
            print("\n[3/4] Initializing case runners...")
            self.distance_case_runner = DistanceCaseRunner(
                self.sim,
                self.robot_handle,
                self.vision_sensor_handle,
                verbose=self.verbose,
            )
            self.angle_case_runner = AngleCaseRunner(
                self.sim,
                self.robot_handle,
                self.vision_sensor_handle,
                verbose=self.verbose,
            )
            print("✓ DistanceCaseRunner initialized")
            print("✓ AngleCaseRunner initialized")
            
            # Lấy LineReference position nếu có
            if self.line_reference_handle is not None:
                print("\n[4/4] Getting LineReference pose...")
                line_pos, success = self.sensor_reader.get_object_position(self.line_reference_handle)
                line_ori, _ = self.sensor_reader.get_object_orientation(self.line_reference_handle)
                if success:
                    self.line_reference_pos = line_pos
                    self.line_reference_ori = line_ori
                    print(f"✓ LineReference pos: {line_pos}")
            
            # Tạo thư mục output
            config.ensure_output_dirs()
            
            return True
            
        except Exception as e:
            print(f"✗ Initialization error: {e}")
            import traceback
            traceback.print_exc()
            return False

    def _calculate_line_distance_angle(self, robot_pose):
        """
        Tính khoảng cách và góc từ robot position so với LineReference
        Giả sử line từ LINE_START_POINT đến LINE_END_POINT
        """
        if self.line_reference_pos is None:
            return None, None
        
        try:
            # Vector từ start tới end
            line_start = np.array(config.LINE_START_POINT[:2])
            line_end = np.array(config.LINE_END_POINT[:2])
            
            line_vec = line_end - line_start
            line_length = np.linalg.norm(line_vec)
            
            if line_length < 1e-6:
                return None, None
            
            line_unit = line_vec / line_length
            line_normal = np.array([-line_unit[1], line_unit[0]])  # Perpendicular
            
            robot_pos = robot_pose.get('position', [0, 0, 0])
            robot_ori = robot_pose.get('orientation', [0, 0, 0])
            robot_yaw = robot_ori[2] if len(robot_ori) > 2 else 0.0
            robot_2d = np.array(robot_pos[:2])
            
            # Khoảng cách từ robot tới line
            to_start = robot_2d - line_start
            dist_perpendicular = np.dot(to_start, line_normal)
            
            line_angle = np.degrees(np.arctan2(line_vec[1], line_vec[0]))
            robot_yaw_deg = np.degrees(robot_yaw)
            angle_deg = self._normalize_undirected_angle_deg(line_angle - robot_yaw_deg)
            
            return abs(dist_perpendicular), angle_deg
            
        except Exception as e:
            return None, None

    @staticmethod
    def _normalize_undirected_angle_deg(angle):
        angle = (angle + 180.0) % 360.0 - 180.0
        if angle > 90.0:
            angle -= 180.0
        elif angle < -90.0:
            angle += 180.0
        return angle

    def _process_frame(self, sim_time, robot_pose):
        """Gọi pipeline mới theo từng case, không ghi detection_log.csv."""
        try:
            self.frame_id += 1
            self.frame_in_case += 1

            if self.current_case is None:
                return

            case_type = self.current_case.get('type')
            if case_type == 'angle':
                result = self.angle_case_runner.capture_and_log(
                    self.frame_id,
                    self.current_case.get('target_angle')
                )
                angle_str = f"{result.get('measured_angle'):.1f}" if result.get('measured_angle') is not None else "N/A"
                print(
                    f"frame {self.frame_in_case}/{config.FRAMES_PER_CASE} | "
                    f"detected={result.get('detection_success')} | angle={angle_str}"
                )
            else:
                result = self.distance_case_runner.capture_and_log(
                    self.frame_id,
                    self.current_case.get('target_distance')
                )
                dist_str = f"{result.get('measured_distance'):.3f}" if result.get('measured_distance') is not None else "N/A"
                filt_str = f"{result.get('filtered_distance'):.3f}" if result.get('filtered_distance') is not None else "N/A"
                print(
                    f"frame {self.frame_in_case}/{config.FRAMES_PER_CASE} | "
                    f"detected={result.get('detection_success')} | d={dist_str} | filtered={filt_str}"
                )
            
        except Exception as e:
            print(f"✗ Error processing frame {self.frame_id}: {e}")

    def run(self):
        """Chạy thí nghiệm chính - multiple phases với reset giữa các phase"""
        print("\n" + "=" * 70)
        print("STARTING SIMULATION - MULTIPLE PHASES")
        print("=" * 70)
        
        try:
            if config.USE_STEPPING:
                try:
                    self.conn.client.setStepping(True)
                    print("✓ Stepping mode enabled")
                except Exception as e:
                    print(f"⚠ Không bật được stepping mode: {e}")

            # Start simulation
            if not self.conn.start_simulation():
                print("✗ Cannot start simulation")
                return False
            
            print(f"✓ Simulation started")
            print()
            
            self.last_capture_time = self.sim.getSimulationTime()
            
            total_cases = len(self.control_cases)
            for case_index, case in enumerate(self.control_cases, start=1):
                if not self._run_control_case(case_index, total_cases, case):
                    print(f"✗ Error in {case['case_name']}")
                    self.robot_controller.stop_robot()
                    self.conn.stop_simulation()
                    self._close_case_runners()
                    return False
            
            # Stop simulation
            self.robot_controller.stop_robot()
            time.sleep(0.1)
            self.conn.stop_simulation()
            if config.USE_STEPPING:
                try:
                    self.conn.client.setStepping(False)
                except Exception:
                    pass
            print()
            print("✓ Simulation stopped")
            
            # Close case loggers
            self._close_case_runners()
            
            print(f"\n✓ Captured {self.frame_id} frames")
            print(f"✓ Distance log: {os.path.join(config.OUTPUT_LOGS_DIR, 'distance_case_log.csv')}")
            print(f"✓ Angle log: {os.path.join(config.OUTPUT_LOGS_DIR, 'angle_case_log.csv')}")
            print(f"✓ Images saved to: {config.OUTPUT_IMAGES_DIR}")

            try:
                ResultsPlotter(verbose=self.verbose).generate_all_plots()
            except Exception as e:
                print(f"⚠ Không tạo được plots: {e}")
            
            return True
            
        except Exception as e:
            print(f"✗ Error during simulation: {e}")
            import traceback
            traceback.print_exc()
            return False

    def _step_callback(self, sim_time):
        """
        Callback cho mỗi step simulation (dùng với run_phase)
        Xử lý capture frame mỗi CAPTURE_INTERVAL giây
        """
        if self.frame_in_case >= config.FRAMES_PER_CASE:
            return False

        case_time = sim_time - self.current_case_start_time

        if self.last_capture_time is None:
            self.current_case_start_time = sim_time
            self.last_capture_time = 0.0
            if config.USE_STEPPING:
                self.conn.step()
            return True

        if case_time - self.last_capture_time >= config.CAPTURE_INTERVAL:
            # Get robot pose
            robot_pos, _ = self.sensor_reader.get_object_position(self.robot_handle)
            robot_ori, _ = self.sensor_reader.get_object_orientation(self.robot_handle)
            
            robot_pose = {
                'position': robot_pos,
                'orientation': robot_ori,
            }
            
            # Process frame
            self._process_frame(case_time, robot_pose)
            self.last_capture_time = case_time

            if self.frame_in_case >= config.FRAMES_PER_CASE:
                if config.USE_STEPPING:
                    self.conn.step()
                return False
        
        # Step simulation if in stepping mode
        if config.USE_STEPPING:
            self.conn.step()

        return True

    def _run_control_case(self, case_index, total_cases, case):
        """
        Chạy một control case bằng RobotController.run_control_case().
        """
        try:
            print()
            print(f"Case {case_index}/{total_cases}: {case['case_name']}")

            self.current_case = case
            self.current_case_start_time = self.sim.getSimulationTime()
            self.frame_in_case = 0
            self.last_capture_time = None
            if self.current_case.get('type') != 'angle':
                self.distance_case_runner.reset_filter()

            success = self.robot_controller.run_control_case(
                case,
                step_callback=self._step_callback
            )

            print(f"Case completed: {self.frame_in_case} frames captured")

            self.current_case = None
            return success

        except Exception as e:
            print(f"✗ Error in _run_control_case: {e}")
            return False

    def _clear_old_logs(self):
        """Xóa log cũ để tránh nhầm detection_log.csv với case log mới."""
        for filename in ("detection_log.csv", "distance_case_log.csv", "angle_case_log.csv"):
            filepath = os.path.join(config.OUTPUT_LOGS_DIR, filename)
            if os.path.exists(filepath):
                os.remove(filepath)
                if self.verbose:
                    print(f"✓ Removed old log: {filepath}")

    def _close_case_runners(self):
        if self.distance_case_runner:
            self.distance_case_runner.close()
        if self.angle_case_runner:
            self.angle_case_runner.close()


def main():
    """Main entry point"""
    
    # Ensure output directories exist
    config.ensure_output_dirs()
    
    conn = None
    
    try:
        # Connect to CoppeliaSim
        print("\n" + "=" * 70)
        print("CONNECTING TO COPPELIASIM ZeroMQ")
        print("=" * 70)
        
        conn = CoppeliaConnection(verbose=True)
        conn.connect()
        
        # Initialize experiment
        runner = ExperimentRunner(conn.sim, conn, verbose=True)
        
        if not runner.initialize():
            print("✗ Initialization failed")
            return False
        
        # Run experiment
        if not runner.run():
            print("✗ Experiment failed")
            return False
        
        print("\n" + "=" * 70)
        print("✓ EXPERIMENT COMPLETED SUCCESSFULLY")
        print("=" * 70)
        
        return True
        
    except Exception as e:
        print(f"\n✗ Fatal error: {e}")
        import traceback
        traceback.print_exc()
        return False
        
    finally:
        if conn:
            try:
                conn.disconnect()
            except:
                pass


if __name__ == "__main__":
    success = main()
    sys.exit(0 if success else 1)
