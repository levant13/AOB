"""
main_compare.py — Run EKF and UKF in parallel using live CoppeliaSim API.

Both filters receive IDENTICAL measurements each step (same API call).
This gives a fair direct comparison.

Output:
  Lab2/log_compare.csv   -- GT + EKF + UKF columns every step
  Lab2/plots/compare/    -- 4 comparison plots
"""

import csv
import math
import os
import sys
import time

if __package__ is None or __package__ == "":
    sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Ellipse, Rectangle
import numpy as np

from Src.robot      import Robot
from Src.ekf        import EKF, wrap_angle
from Src.controller import MoveController, FLOOR_LIMIT
from Src.config     import FLOOR_HALF
from Src.bonus      import UKF

CSV_PATH = "Lab2/log_compare.csv"
PLOT_DIR = "Lab2/plots/compare"


# ---------------------------------------------------------------------------
# CompareController — runs EKF and UKF with identical inputs each step
# ---------------------------------------------------------------------------
class CompareController(MoveController):
    """
    Extends MoveController to also run a UKF in parallel.
    Both EKF and UKF receive the SAME noisy measurements each step.
    """

    def __init__(self, robot, ekf, ukf, rows, beacons,
                 max_speed=0.5, turn_speed=0.3, ramp_steps=5, dt=0.025):
        super().__init__(robot, ekf, logger=None, beacons=beacons,
                         max_speed=max_speed, turn_speed=turn_speed,
                         ramp_steps=ramp_steps, dt=dt)
        self._ukf        = ukf
        self._rows       = rows
        self._step_count = 0

    # ------------------------------------------------------------------
    def _step(self, wl_cmd, wr_cmd):
        """Override: send command, predict + update BOTH filters identically."""
        # Boundary check
        gx, gy, _ = self._robot.get_ground_truth()
        if abs(gx) >= FLOOR_LIMIT or abs(gy) >= FLOOR_LIMIT:
            print(f"  [BOUNDARY] GT=({gx:+.3f}, {gy:+.3f}) hit boundary — stopping!")
            self._robot.stop_motors()
            return False

        # Send noisy motor command
        wl, wr = self._robot.set_motors(wl_cmd, wr_cmd, add_noise=True)

        # Wait for sim to advance
        time.sleep(self._dt)

        # Measure actual sim dt
        sim_now = self._robot.get_sim_time()
        if self._last_sim_t < 0:
            dt_actual = self._dt
        else:
            dt_actual = sim_now - self._last_sim_t
            if dt_actual <= 0 or dt_actual > 1.0:
                dt_actual = self._dt
        self._last_sim_t = sim_now

        # Predict both filters
        self._ekf.predict(wl, wr, dt=dt_actual)
        self._ukf.predict(wl, wr, dt=dt_actual)

        # Get ONE set of measurements from API — same for both filters
        measurements = []
        for beacon in self._beacons:
            z = self._robot.get_noisy_measurement(beacon)
            measurements.append((z, beacon))

        # Update both filters with identical measurements
        for z, beacon in measurements:
            self._ekf.update(z, beacon)
            self._ukf.update(z, beacon)

        # Log
        gt_x, gt_y, gt_th = self._robot.get_ground_truth()
        self._rows.append({
            "step":      self._step_count,
            "t":         sim_now,
            "gt_x":      gt_x,
            "gt_y":      gt_y,
            "gt_theta":  gt_th,
            "wl":        wl,
            "wr":        wr,
            "ekf_x":     self._ekf.mu[0],
            "ekf_y":     self._ekf.mu[1],
            "ekf_theta": self._ekf.mu[2],
            "ekf_pxx":   self._ekf.P[0, 0],
            "ekf_pyy":   self._ekf.P[1, 1],
            "ukf_x":     self._ukf.mu[0],
            "ukf_y":     self._ukf.mu[1],
            "ukf_theta": self._ukf.mu[2],
            "ukf_pxx":   self._ukf.P[0, 0],
            "ukf_pyy":   self._ukf.P[1, 1],
        })
        self._step_count += 1
        return True

    # ------------------------------------------------------------------
    def _print_state(self, tag):
        """Print GT + EKF + UKF side by side."""
        gx, gy, gth = self._robot.get_ground_truth()

        def pos_err(mu):
            return math.sqrt((gx - mu[0])**2 + (gy - mu[1])**2)

        def ang_err(mu):
            return abs(math.degrees(wrap_angle(gth - mu[2])))

        print(f"  [{tag}]")
        print(f"    [GT ] x={gx:+.4f}  y={gy:+.4f}  "
              f"theta={math.degrees(gth):+.2f} deg")
        print(f"    [EKF] x={self._ekf.mu[0]:+.4f}  y={self._ekf.mu[1]:+.4f}  "
              f"theta={math.degrees(self._ekf.mu[2]):+.2f} deg  "
              f"err={pos_err(self._ekf.mu):.4f} m  {ang_err(self._ekf.mu):.2f} deg")
        print(f"    [UKF] x={self._ukf.mu[0]:+.4f}  y={self._ukf.mu[1]:+.4f}  "
              f"theta={math.degrees(self._ukf.mu[2]):+.2f} deg  "
              f"err={pos_err(self._ukf.mu):.4f} m  {ang_err(self._ukf.mu):.2f} deg")


# ---------------------------------------------------------------------------
# Save CSV
# ---------------------------------------------------------------------------
def save_csv(rows, path):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    if not rows:
        print("[CSV] No data to save.")
        return
    with open(path, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)
    print(f"[CSV] Saved {len(rows)} rows -> {path}")


# ---------------------------------------------------------------------------
# Plots
# ---------------------------------------------------------------------------
def _floor_rect():
    return Rectangle(
        (-FLOOR_HALF, -FLOOR_HALF), FLOOR_HALF * 2, FLOOR_HALF * 2,
        lw=1.2, edgecolor="dimgray", facecolor="whitesmoke", zorder=0
    )


def plot_compare(rows, beacons, out_dir):
    os.makedirs(out_dir, exist_ok=True)

    gt_x = np.array([r["gt_x"]    for r in rows])
    gt_y = np.array([r["gt_y"]    for r in rows])
    t    = np.array([r["t"]       for r in rows])
    ex   = np.array([r["ekf_x"]   for r in rows])
    ey   = np.array([r["ekf_y"]   for r in rows])
    ux   = np.array([r["ukf_x"]   for r in rows])
    uy   = np.array([r["ukf_y"]   for r in rows])
    epxx = np.array([r["ekf_pxx"] for r in rows])
    epyy = np.array([r["ekf_pyy"] for r in rows])
    upxx = np.array([r["ukf_pxx"] for r in rows])
    upyy = np.array([r["ukf_pyy"] for r in rows])

    ekf_err  = np.sqrt((gt_x - ex)**2 + (gt_y - ey)**2)
    ukf_err  = np.sqrt((gt_x - ux)**2 + (gt_y - uy)**2)
    ekf_rmse = float(np.sqrt(np.mean(ekf_err**2)))
    ukf_rmse = float(np.sqrt(np.mean(ukf_err**2)))

    # --- Plot 1: Trajectory ---
    fig, ax = plt.subplots(figsize=(7, 7))
    ax.add_patch(_floor_rect())
    ax.plot(gt_x, gt_y, color="tab:green", lw=2.0, label="Ground Truth")
    ax.plot(ex, ey, color="tab:blue", lw=1.5, linestyle="-.",
            label=f"EKF (RMSE={ekf_rmse:.4f} m)")
    ax.plot(ux, uy, color="tab:red", lw=1.5, linestyle=":",
            label=f"UKF (RMSE={ukf_rmse:.4f} m)")
    for b in beacons:
        ax.scatter(b["x"], b["y"], marker="^", s=120, color="black", zorder=6)
        ax.annotate(b.get("name", f"BC{b['id']}"),
                    xy=(b["x"], b["y"]), xytext=(4, 5),
                    textcoords="offset points", fontsize=8)
    ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)")
    ax.set_title("Trajectory: EKF vs UKF  (live CoppeliaSim API)")
    ax.legend(fontsize=9); ax.set_aspect("equal")
    ax.set_xlim(-FLOOR_HALF - 0.3, FLOOR_HALF + 0.3)
    ax.set_ylim(-FLOOR_HALF - 0.3, FLOOR_HALF + 0.3)
    ax.grid(True, linestyle=":", alpha=0.5)
    fig.tight_layout()
    p = f"{out_dir}/compare_trajectory.png"
    fig.savefig(p, dpi=150); plt.close(fig)
    print(f"[Plot] {p}")

    # --- Plot 2: Position error over time ---
    fig, ax = plt.subplots(figsize=(10, 4))
    ax.plot(t, ekf_err, color="tab:blue", lw=1.4,
            label=f"EKF  RMSE={ekf_rmse:.4f} m")
    ax.plot(t, ukf_err, color="tab:red", lw=1.4, linestyle="--",
            label=f"UKF  RMSE={ukf_rmse:.4f} m")
    ax.set_xlabel("Sim time (s)"); ax.set_ylabel("Position error (m)")
    ax.set_title("Position Error: EKF vs UKF  (live CoppeliaSim API)")
    ax.legend(fontsize=9); ax.grid(True, linestyle=":", alpha=0.5)
    fig.tight_layout()
    p = f"{out_dir}/compare_error.png"
    fig.savefig(p, dpi=150); plt.close(fig)
    print(f"[Plot] {p}")

    # --- Plot 3: Covariance evolution ---
    fig, ax = plt.subplots(figsize=(10, 4))
    ax.plot(t, np.sqrt(epxx), color="tab:blue",  lw=1.4, label="EKF sigma_x")
    ax.plot(t, np.sqrt(upxx), color="tab:red",   lw=1.4, linestyle="--", label="UKF sigma_x")
    ax.plot(t, np.sqrt(epyy), color="tab:cyan",  lw=1.0, linestyle=":", label="EKF sigma_y")
    ax.plot(t, np.sqrt(upyy), color="tab:pink",  lw=1.0, linestyle=":", label="UKF sigma_y")
    ax.set_xlabel("Sim time (s)"); ax.set_ylabel("Std dev (m)")
    ax.set_title("Covariance Evolution: EKF vs UKF  (live CoppeliaSim API)")
    ax.legend(fontsize=9); ax.grid(True, linestyle=":", alpha=0.5)
    fig.tight_layout()
    p = f"{out_dir}/compare_covariance.png"
    fig.savefig(p, dpi=150); plt.close(fig)
    print(f"[Plot] {p}")

    # --- Plot 4: RMSE bar summary ---
    fig, ax = plt.subplots(figsize=(5, 4))
    colors = ["tab:blue", "tab:red"]
    bars = ax.bar(["EKF", "UKF"], [ekf_rmse, ukf_rmse], color=colors, width=0.4)
    for bar, val in zip(bars, [ekf_rmse, ukf_rmse]):
        ax.text(bar.get_x() + bar.get_width() / 2,
                val + 0.0005, f"{val:.4f} m",
                ha="center", va="bottom", fontsize=10)
    ax.set_ylabel("RMSE (m)")
    ax.set_title("RMSE Comparison: EKF vs UKF\n(live CoppeliaSim API)")
    ax.set_ylim(0, max(ekf_rmse, ukf_rmse) * 1.5)
    ax.grid(True, axis="y", linestyle=":", alpha=0.5)
    fig.tight_layout()
    p = f"{out_dir}/compare_summary.png"
    fig.savefig(p, dpi=150); plt.close(fig)
    print(f"[Plot] {p}")

    # Print summary
    winner = "EKF" if ekf_rmse <= ukf_rmse else "UKF"
    diff   = abs(ekf_rmse - ukf_rmse)
    print(f"\n=== FINAL COMPARISON ===")
    print(f"  EKF RMSE = {ekf_rmse:.4f} m")
    print(f"  UKF RMSE = {ukf_rmse:.4f} m")
    print(f"  Winner  : {winner}  (diff = {diff:.4f} m, {diff/max(ekf_rmse,ukf_rmse)*100:.1f}%)")


# ---------------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------------
def main():
    # 1. Connect to CoppeliaSim
    robot = Robot()
    robot.connect()

    beacons = robot.load_beacons_from_sim()
    print(f"[Beacons] {len(beacons)} beacons: "
          + ", ".join(f"{b['name']}=({b['x']:+.3f},{b['y']:+.3f})" for b in beacons))

    robot.disable_robot_script()
    robot.start_simulation()
    time.sleep(0.5)

    # 2. Initial pose
    x0, y0, th0 = robot.get_ground_truth()
    print(f"\n[GT] Initial pose: x={x0:+.4f}  y={y0:+.4f}  "
          f"theta={math.degrees(th0):+.2f} deg")

    # 3. Init both filters from identical initial state
    from Src.config import Q_CTRL, R_MEAS
    ekf = EKF(x0, y0, th0)
    ukf = UKF(x0, y0, th0, Q=Q_CTRL, R=R_MEAS, alpha=0.1)
    print(f"[EKF] {ekf.state_str()}")
    print(f"[UKF] x={ukf.mu[0]:+.4f}  y={ukf.mu[1]:+.4f}  "
          f"theta={math.degrees(ukf.mu[2]):+.2f} deg  alpha=0.1")

    # 4. Run movement sequence — both filters updated every step
    rows = []
    controller = CompareController(robot, ekf, ukf, rows, beacons=beacons)
    print("\nStarting movement (EKF + UKF in parallel via live API):")
    try:
        controller.run()
    except KeyboardInterrupt:
        print("\n[!] Interrupted — stopping robot.")
        robot.stop_motors()

    # 5. Save CSV
    save_csv(rows, CSV_PATH)

    # 6. Stop sim
    robot.stop_simulation()
    time.sleep(0.5)
    print("Simulation complete!")

    # 7. Plot
    print("\nGenerating comparison plots...")
    plot_compare(rows, beacons, PLOT_DIR)
    print(f"Plots saved to {PLOT_DIR}/")


if __name__ == "__main__":
    main()
