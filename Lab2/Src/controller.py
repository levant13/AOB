"""
controller.py — MoveController: controls robot movement sequence.

Each control step:
  1. Add noise to command → send to motors via Robot
  2. Call EKF.predict()
  3. Log all state via DataLogger

At key waypoints (print_state):
  - Print GT / EKF before update
  - Call EKF.update() for all beacons
  - Print EKF after update + error

Boundary safety:
  Floor 5x5 m, center (0,0) → physical boundary +-2.5 m
  FLOOR_LIMIT = 2.0 m → 0.5 m margin from floor edge
  Each step checks GT pose; stops immediately if boundary hit.

Route (dt_sim ~ 1.0 s/step):
  Start  : (~1.56, -1.14, 125 deg)
  Pre    : Turn left  ~35 deg (4 steps)  -> heading 160 deg
  Leg 1  : Forward 155 deg, ramp(5)+fixed(25)+ramp(5) ~ 1.3 m
  Turn A : Turn right ~175 deg (20 steps) -> heading 330 deg
  Leg 2  : Forward 330 deg, ramp(5)+fixed(25)+ramp(5) ~ 1.3 m
  Turn B : Turn left  ~175 deg (20 steps) -> heading 135 deg
  Leg 3  : Forward 135 deg, ramp(5)+fixed(25)+ramp(5) ~ 1.3 m
  Turn C : Turn right ~175 deg (20 steps) -> heading 315 deg
  Leg 4  : Forward 315 deg, ramp(5)+fixed(25)+ramp(5) ~ 1.3 m
  Stop
"""

import math
import time

from Src.ekf import EKF, compute_nis
from Src.robot import Robot
from Src.logger import DataLogger
from Src.config import FLOOR_HALF

# Safety limit: floor 5x5 m (FLOOR_HALF=2.5 m), margin 0.3 m
# -> robot must not exceed |x| or |y| > FLOOR_LIMIT
FLOOR_LIMIT: float = FLOOR_HALF - 0.3   # = 2.2 m


class MoveController:
    """
    Controls an 8-phase movement sequence for PioneerP3DX.

    Parameters:
        robot      : Robot instance (connected, simulation running)
        ekf        : EKF instance (initialized from initial pose)
        logger     : DataLogger instance (init_odometry done)
        beacons    : list of beacon dicts from robot.load_beacons_from_sim()
        max_speed  : max wheel speed (rad/s), default 0.5
        turn_speed : turn wheel speed (rad/s), default 0.3
        ramp_steps : number of ramp-up/down steps, default 5
        dt         : timestep per step (s), default 0.025
    """

    def __init__(self, robot: Robot, ekf: EKF, logger: DataLogger,
                 beacons: list  = None,
                 max_speed:  float = 0.5,
                 turn_speed: float = 0.3,
                 ramp_steps: int   = 5,
                 dt:         float = 0.025):
        self._robot      = robot
        self._ekf        = ekf
        self._logger     = logger
        self._beacons    = beacons if beacons is not None else []
        self._max_speed  = max_speed
        self._turn_speed = turn_speed
        self._ramp_steps = ramp_steps
        self._dt         = dt
        self._last_sim_t: float = -1.0   # sim-time of previous step, used to compute actual dt

    # -------------------------------------------------------------------------
    # Boundary check
    # -------------------------------------------------------------------------
    def _is_near_boundary(self) -> bool:
        """
        Return True if robot is near or beyond FLOOR_LIMIT.
        Uses GT pose for accurate check.
        """
        gx, gy, _ = self._robot.get_ground_truth()
        if abs(gx) >= FLOOR_LIMIT or abs(gy) >= FLOOR_LIMIT:
            print(f"  [BOUNDARY] GT=({gx:+.3f}, {gy:+.3f}) hit boundary {FLOOR_LIMIT} m — stopping!")
            return True
        return False

    # -------------------------------------------------------------------------
    # Bước cơ bản
    # -------------------------------------------------------------------------
    def _step(self, wl_cmd: float, wr_cmd: float) -> bool:
        """
        Send 1 noisy command -> sleep -> measure dt_actual from sim-time AFTER sleep
        -> EKF predict -> EKF update -> log.

        dt_actual is measured AFTER time.sleep() to capture the exact sim-time
        interval the robot moved during this step.
        Returns False if boundary hit.
        """
        if self._is_near_boundary():
            self._robot.stop_motors()
            return False

        wl, wr = self._robot.set_motors(wl_cmd, wr_cmd, add_noise=True)

        # Wait for sim to advance
        time.sleep(self._dt)

        # Measure actual dt from sim-time AFTER sleep (sim has advanced)
        sim_now = self._robot.get_sim_time()
        if self._last_sim_t < 0:
            dt_actual = self._dt          # first step: use configured dt
        else:
            dt_actual = sim_now - self._last_sim_t
            if dt_actual <= 0 or dt_actual > 1.0:
                dt_actual = self._dt      # fallback if value is abnormal
        self._last_sim_t = sim_now

        self._ekf.predict(wl, wr, dt=dt_actual)

        # EKF update each step with all beacons
        nis_values = []
        for beacon in self._beacons:
            z_real = self._robot.get_noisy_measurement(beacon)
            y, _, S = self._ekf.update(z_real, beacon)
            nis_values.append(compute_nis(y, S))

        self._log_current(wl, wr, dt_actual, nis_values)
        return True

    def _step_fixed(self, wl_cmd: float, wr_cmd: float,
                    duration: float) -> None:
        """
        Send fixed command for duration seconds, looping every dt.
        Stops early if boundary hit.
        """
        t_end = time.time() + duration
        while time.time() < t_end:
            if not self._step(wl_cmd, wr_cmd):
                break

    def _log_current(self, wl: float, wr: float,
                     dt: float = None,
                     nis_values: list[float] | None = None) -> None:
        """Log all data sources for the current step.
        dt: actual dt (sim-time), used for odometry integration.
        """
        if dt is None:
            dt = self._dt
        if nis_values is None:
            nis_values = []
        gx, gy, gth = self._robot.get_ground_truth()
        self._logger.log_ground_truth(gx, gy, gth)
        self._logger.log_control(wl, wr)
        self._logger.log_odometry(wl, wr, dt=dt)    # dùng dt thực tế
        self._logger.log_ekf(self._ekf.mu)
        self._logger.log_covariance(self._ekf.P)
        self._logger.log_consistency(nis_values, self._ekf.mu, self._ekf.P, gx, gy, gth)
        self._logger.commit(time.time())

    # -------------------------------------------------------------------------
    # EKF update + in trạng thái
    # -------------------------------------------------------------------------
    def _ekf_update_all_beacons(self) -> None:
        """Call EKF.update() for all beacons, print innovation."""
        for beacon in self._beacons:
            z_real  = self._robot.get_noisy_measurement(beacon)
            z_hat   = self._ekf.compute_measurement_prediction(beacon)
            y, K, S = self._ekf.update(z_real, beacon)
            print(
                f"    [UPD] Beacon_{beacon['id']}  "
                f"z=[{z_real[0]:.3f}m, {math.degrees(z_real[1]):+.1f}°]  "
                f"z_hat=[{z_hat[0]:.3f}m, {math.degrees(z_hat[1]):+.1f}°]  "
                f"innov=[{y[0]:+.4f}, {math.degrees(y[1]):+.2f}°]"
            )

    def _print_state(self, tag: str) -> None:
        """Print GT + EKF current state + error.
        Read-only: no extra EKF update (update happens each _step()).
        """
        gx, gy, gth = self._robot.get_ground_truth()
        ex, ey, eth = self._ekf.mu
        err_pos = math.sqrt((gx - ex)**2 + (gy - ey)**2)
        err_ang = abs(math.degrees(
            math.atan2(math.sin(gth - eth), math.cos(gth - eth))
        ))
        print(f"  [{tag}]")
        print(f"    [GT]  x={gx:+.4f}  y={gy:+.4f}  θ={math.degrees(gth):+.2f}°")
        print(f"    [EKF] {self._ekf.state_str()}")
        print(f"    [ERR] pos={err_pos:.4f} m  ang={err_ang:.2f}°")

    # -------------------------------------------------------------------------
    # Chuỗi di chuyển chính
    # -------------------------------------------------------------------------
    def run(self) -> None:
        """
        Rectangular loop around the beacon cluster (beacons at ~0-1.2m range).
        Actual sim measurements: ~0.005 m/step forward, ~4 deg/step turn at dt=0.025s.

        Start  : (~1.56, -1.14,  125 deg)
        Pre    : Turn right ~55 deg  (14 steps) -> heading  ~70 deg
        Leg 1  : Forward  70 deg, 80 steps -> ~+0.38 m -> (~1.69, -0.78)
        Turn A : Turn left ~160 deg (40 steps) -> heading ~270 deg (West)
        Leg 2  : Forward 270 deg, 150 steps -> ~-0.72 m -> (~0.97, -0.78)
        Turn B : Turn right ~90 deg (23 steps) -> heading ~360/0 deg (North)
        Leg 3  : Forward   0 deg, 150 steps -> ~+0.72 m -> (~0.97, -0.06)
        Turn C : Turn right ~90 deg (23 steps) -> heading  ~90 deg (East)
        Leg 4  : Forward  90 deg, 150 steps -> ~+0.72 m -> (~1.69, -0.06)
        Turn D : Turn right ~90 deg (23 steps) -> heading ~180 deg (South)
        Leg 5  : Forward 180 deg, 80 steps  -> ~-0.38 m -> (~1.69, -0.44)
        Stop
        Total ~780+ logged steps, all within +-2.0 m.
        """
        ms = self._max_speed    # 0.5 rad/s
        ts = self._turn_speed   # 0.3 rad/s
        rs = self._ramp_steps   # 5

        def ramp(start_w, end_w, steps):
            return [
                (start_w + (end_w - start_w) * i / steps,
                 start_w + (end_w - start_w) * i / steps)
                for i in range(steps + 1)
            ]

        def fixed_cmd(wl, wr, n):
            return [(wl, wr)] * n

        def turn_cmd(wl, wr, n):
            return [(wl, wr)] * n

        def brake(n=3):
            """Send n zero-command steps to bleed momentum."""
            for _ in range(n):
                if not self._step(0.0, 0.0):
                    return False
            return True

        # ------------------------------------------------------------------
        # Pre-turn: turn right ~55 deg (wl>0, wr<0) -> heading ~70 deg (14 steps)
        # ------------------------------------------------------------------
        print("  [Pre] Turn right ~55 deg -> heading ~70 deg...")
        for wl, wr in turn_cmd(ts, -ts, 14):
            if not self._step(wl, wr):
                return
        if not brake(2):
            return
        self._print_state("after pre-turn")

        # ------------------------------------------------------------------
        # Leg 1: forward ~70 deg, 80 steps
        # ------------------------------------------------------------------
        print("  [Leg1] Forward ~70 deg, 80 steps...")
        for wl, wr in ramp(0, ms, rs):
            if not self._step(wl, wr):
                return
        for wl, wr in fixed_cmd(ms, ms, 80):
            if not self._step(wl, wr):
                return
        for wl, wr in ramp(ms, 0, rs):
            if not self._step(wl, wr):
                return
        if not brake(3):
            return
        self._print_state("after Leg1")

        # ------------------------------------------------------------------
        # Turn A: turn left ~160 deg (wl<0, wr>0) -> heading ~270 deg (40 steps)
        # ------------------------------------------------------------------
        print("  [TurnA] Turn left ~160 deg -> heading ~270 deg...")
        for wl, wr in turn_cmd(-ts, ts, 40):
            if not self._step(wl, wr):
                return
        if not brake(3):
            return
        self._print_state("after TurnA")

        # ------------------------------------------------------------------
        # Leg 2: forward ~270 deg (West), 150 steps
        # ------------------------------------------------------------------
        print("  [Leg2] Forward ~270 deg (West), 150 steps...")
        for wl, wr in ramp(0, ms, rs):
            if not self._step(wl, wr):
                return
        for wl, wr in fixed_cmd(ms, ms, 150):
            if not self._step(wl, wr):
                return
        for wl, wr in ramp(ms, 0, rs):
            if not self._step(wl, wr):
                return
        if not brake(3):
            return
        self._print_state("after Leg2")

        # ------------------------------------------------------------------
        # Turn B: turn right ~90 deg (wl>0, wr<0) -> heading ~0 deg (North) (23 steps)
        # ------------------------------------------------------------------
        print("  [TurnB] Turn right ~90 deg -> heading ~0 deg (North)...")
        for wl, wr in turn_cmd(ts, -ts, 23):
            if not self._step(wl, wr):
                return
        if not brake(3):
            return
        self._print_state("after TurnB")

        # ------------------------------------------------------------------
        # Leg 3: forward ~0 deg (North), 150 steps
        # ------------------------------------------------------------------
        print("  [Leg3] Forward ~0 deg (North), 150 steps...")
        for wl, wr in ramp(0, ms, rs):
            if not self._step(wl, wr):
                return
        for wl, wr in fixed_cmd(ms, ms, 150):
            if not self._step(wl, wr):
                return
        for wl, wr in ramp(ms, 0, rs):
            if not self._step(wl, wr):
                return
        if not brake(3):
            return
        self._print_state("after Leg3")

        # ------------------------------------------------------------------
        # Turn C: turn right ~90 deg (wl>0, wr<0) -> heading ~90 deg (East) (23 steps)
        # ------------------------------------------------------------------
        print("  [TurnC] Turn right ~90 deg -> heading ~90 deg (East)...")
        for wl, wr in turn_cmd(ts, -ts, 23):
            if not self._step(wl, wr):
                return
        if not brake(3):
            return
        self._print_state("after TurnC")

        # ------------------------------------------------------------------
        # Leg 4: forward ~90 deg (East), 150 steps
        # ------------------------------------------------------------------
        print("  [Leg4] Forward ~90 deg (East), 150 steps...")
        for wl, wr in ramp(0, ms, rs):
            if not self._step(wl, wr):
                return
        for wl, wr in fixed_cmd(ms, ms, 150):
            if not self._step(wl, wr):
                return
        for wl, wr in ramp(ms, 0, rs):
            if not self._step(wl, wr):
                return
        if not brake(3):
            return
        self._print_state("after Leg4")

        # ------------------------------------------------------------------
        # Stop
        # ------------------------------------------------------------------
        print("  [Stop] Stopping...")
        self._robot.stop_motors()
        self._print_state("final pose")

        # ------------------------------------------------------------------
        # Leg 4: forward 315 deg -> ramp(5)+fixed(15)+ramp(5)
        # ------------------------------------------------------------------
        print("  [Leg4] Forward ~315 deg, ramp+fixed+ramp...")
        for wl, wr in ramp(0, ms, rs):
            if not self._step(wl, wr):
                return
        for wl, wr in fixed(ms, ms, 15):
            if not self._step(wl, wr):
                return

        # ------------------------------------------------------------------
        # Stop
        # ------------------------------------------------------------------
        print("  [Stop] Stopping...")
        for wl, wr in ramp(ms, 0, rs):
            if not self._step(wl, wr):
                return
        self._robot.stop_motors()
        self._print_state("final pose")
