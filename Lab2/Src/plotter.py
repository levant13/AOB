"""
plotter.py — Vẽ và lưu 3 đồ thị kết quả EKF từ file CSV.

  plot_results(csv_path, out_dir)
    14. Trajectory  — GT, Odometry, EKF + beacons
    15. Error       — sai số vị trí & góc theo thời gian
    16. Covariance ellipse — uncertainty 2σ dọc theo quỹ đạo EKF
    17. NIS/NEES    — consistency metrics theo thời gian
"""

import math
import os

import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")                   # non-interactive backend
import matplotlib.pyplot as plt
from matplotlib.patches import Ellipse, Rectangle

from Src.config import BEACONS as _DEFAULT_BEACONS, FLOOR_HALF


# ---------------------------------------------------------------------------
# Helper nội bộ
# ---------------------------------------------------------------------------
def _make_cov_ellipse(cx: float, cy: float,
                      P2x2: np.ndarray,
                      n_std: float = 2.0,
                      **kwargs) -> Ellipse:
    """
    Tạo Ellipse patch từ ma trận hiệp phương sai 2×2.
    Bán trục = n_std × sqrt(eigenvalue).
    """
    vals, vecs = np.linalg.eigh(P2x2)
    vals  = np.maximum(vals, 0.0)           # clamp để tránh sqrt âm
    order = vals.argsort()[::-1]
    vals, vecs = vals[order], vecs[:, order]

    angle  = math.degrees(math.atan2(vecs[1, 0], vecs[0, 0]))
    width  = 2 * n_std * math.sqrt(vals[0])
    height = 2 * n_std * math.sqrt(vals[1])

    return Ellipse(xy=(cx, cy), width=width, height=height,
                   angle=angle, **kwargs)


# ---------------------------------------------------------------------------
# Hàm công khai
# ---------------------------------------------------------------------------
def plot_results(csv_path: str, out_dir: str = "Lab2/plots",
                 beacons: list = None) -> None:
    """
    Đọc CSV và lưu 3 file PNG vào out_dir:
      14_trajectory.png
      15_error.png
      16_covariance_ellipse.png
      17_nis_nees.png (nếu CSV có cột consistency)

    beacons: list dict từ robot.load_beacons_from_sim(), ví dụ:
        [{"id": 1, "name": "BC1", "x": 0.7, "y": 0.1}, ...]
    Nếu None, dùng BEACONS thật đã hardcode từ config.py.
    """
    if beacons is None:
        beacons = _DEFAULT_BEACONS
    os.makedirs(out_dir, exist_ok=True)
    df = pd.read_csv(csv_path)

    t        = df["t"].values
    gt_x     = df["gt_x"].values
    gt_y     = df["gt_y"].values
    gt_theta = df["gt_theta"].values
    od_x     = df["odom_x"].values
    od_y     = df["odom_y"].values
    od_theta = df["odom_theta"].values
    ek_x     = df["ekf_x"].values
    ek_y     = df["ekf_y"].values
    ek_theta = df["ekf_theta"].values
    p_xx     = df["p_xx"].values
    p_yy     = df["p_yy"].values
    p_xy     = df["p_xy"].values if "p_xy" in df.columns else np.zeros_like(p_xx)

    nis_mean = df["nis_mean"].values if "nis_mean" in df.columns else None
    nees     = df["nees"].values if "nees" in df.columns else None

    _plot_trajectory(ax=None, out_dir=out_dir,
                     gt_x=gt_x, gt_y=gt_y,
                     od_x=od_x, od_y=od_y,
                     ek_x=ek_x, ek_y=ek_y,
                     beacons=beacons)

    _plot_error(out_dir=out_dir, t=t,
                gt_x=gt_x, gt_y=gt_y, gt_theta=gt_theta,
                od_x=od_x, od_y=od_y, od_theta=od_theta,
                ek_x=ek_x, ek_y=ek_y, ek_theta=ek_theta)

    _plot_covariance_ellipse(out_dir=out_dir,
                             gt_x=gt_x, gt_y=gt_y,
                             ek_x=ek_x, ek_y=ek_y,
                             p_xx=p_xx, p_yy=p_yy, p_xy=p_xy,
                             beacons=beacons)

    if nis_mean is not None and nees is not None:
        _plot_consistency(out_dir=out_dir, t=t, nis_mean=nis_mean, nees=nees)


# ---------------------------------------------------------------------------
# Sub-plots
# ---------------------------------------------------------------------------
def _plot_trajectory(ax, out_dir,
                     gt_x, gt_y, od_x, od_y, ek_x, ek_y,
                     beacons: list = None) -> None:
    """Plot 14 — quỹ đạo GT / Odometry / EKF."""
    if beacons is None:
        beacons = _DEFAULT_BEACONS
    fig, ax = plt.subplots(figsize=(9, 7))

    # Vẽ biên sàn thực tế: 5×5 m, tâm (0,0)
    floor_rect = Rectangle((-FLOOR_HALF, -FLOOR_HALF),
                            FLOOR_HALF * 2, FLOOR_HALF * 2,
                            linewidth=1.5, edgecolor="dimgray",
                            facecolor="whitesmoke", zorder=0,
                            label=f"Floor ({FLOOR_HALF*2:.0f}×{FLOOR_HALF*2:.0f} m)")
    ax.add_patch(floor_rect)

    ax.plot(gt_x, gt_y, color="tab:green",  lw=1.8, label="Ground Truth")
    ax.plot(od_x, od_y, color="tab:orange", lw=1.4, linestyle="--",
            label="Odometry (dead-reckoning)")
    ax.plot(ek_x, ek_y, color="tab:blue",   lw=1.8, linestyle="-.",
            label="EKF estimate")

    ax.scatter([gt_x[0]],  [gt_y[0]],  marker="o", s=80,
               color="tab:green", zorder=5, label="Start (GT)")
    ax.scatter([gt_x[-1]], [gt_y[-1]], marker="s", s=80,
               color="tab:green", zorder=5, label="End (GT)")

    for b in beacons:
        label = b.get("name", f"BC{b['id']}")
        ax.scatter(b["x"], b["y"], marker="^", s=160, color="red", zorder=6)
        ax.annotate(label, xy=(b["x"], b["y"]),
                    xytext=(5, 6), textcoords="offset points",
                    color="red", fontsize=9, fontweight="bold")

    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_title("Trajectory: Ground Truth vs Odometry vs EKF")
    ax.legend(loc="best", fontsize=9)
    ax.set_aspect("equal")
    # Giới hạn trục bao phủ toàn bộ sàn + margin nhỏ
    margin = 0.3
    ax.set_xlim(-FLOOR_HALF - margin, FLOOR_HALF + margin)
    ax.set_ylim(-FLOOR_HALF - margin, FLOOR_HALF + margin)
    ax.grid(True, linestyle=":", alpha=0.6)

    out = os.path.join(out_dir, "14_trajectory.png")
    fig.tight_layout()
    fig.savefig(out, dpi=150)
    plt.close(fig)
    print(f"[Plot] Lưu trajectory → {out}")


def _plot_error(out_dir, t,
                gt_x, gt_y, gt_theta,
                od_x, od_y, od_theta,
                ek_x, ek_y, ek_theta) -> None:
    """Plot 15 — sai số vị trí & góc theo thời gian."""
    pos_err_od = np.sqrt((gt_x - od_x)**2 + (gt_y - od_y)**2)
    pos_err_ek = np.sqrt((gt_x - ek_x)**2 + (gt_y - ek_y)**2)

    ang_err_od = np.degrees(np.array([
        math.atan2(math.sin(g - o), math.cos(g - o))
        for g, o in zip(gt_theta, od_theta)
    ]))
    ang_err_ek = np.degrees(np.array([
        math.atan2(math.sin(g - e), math.cos(g - e))
        for g, e in zip(gt_theta, ek_theta)
    ]))

    fig, (ax_pos, ax_ang) = plt.subplots(2, 1, figsize=(10, 7), sharex=True)

    ax_pos.plot(t, pos_err_od, color="tab:orange", lw=1.4, linestyle="--",
                label="Odometry")
    ax_pos.plot(t, pos_err_ek, color="tab:blue",   lw=1.8, linestyle="-.",
                label="EKF")
    ax_pos.set_ylabel("Position error (m)")
    ax_pos.set_title("Estimation error over time")
    ax_pos.legend(fontsize=9)
    ax_pos.grid(True, linestyle=":", alpha=0.6)

    ax_ang.plot(t, ang_err_od, color="tab:orange", lw=1.4, linestyle="--",
                label="Odometry")
    ax_ang.plot(t, ang_err_ek, color="tab:blue",   lw=1.8, linestyle="-.",
                label="EKF")
    ax_ang.set_xlabel("Time (s)")
    ax_ang.set_ylabel("Angle error (°)")
    ax_ang.legend(fontsize=9)
    ax_ang.grid(True, linestyle=":", alpha=0.6)

    out = os.path.join(out_dir, "15_error.png")
    fig.tight_layout()
    fig.savefig(out, dpi=150)
    plt.close(fig)
    print(f"[Plot] Lưu error → {out}")


def _plot_covariance_ellipse(out_dir,
                              gt_x, gt_y,
                              ek_x, ek_y,
                              p_xx, p_yy, p_xy,
                              beacons: list = None) -> None:
    """Plot 16 — covariance ellipse 2σ dọc quỹ đạo EKF."""
    if beacons is None:
        beacons = _DEFAULT_BEACONS
    fig, ax = plt.subplots(figsize=(9, 7))

    # Vẽ biên sàn thực tế
    floor_rect = Rectangle((-FLOOR_HALF, -FLOOR_HALF),
                            FLOOR_HALF * 2, FLOOR_HALF * 2,
                            linewidth=1.5, edgecolor="dimgray",
                            facecolor="whitesmoke", zorder=0,
                            label=f"Floor ({FLOOR_HALF*2:.0f}×{FLOOR_HALF*2:.0f} m)")
    ax.add_patch(floor_rect)

    ax.plot(ek_x, ek_y, color="tab:blue",  lw=1.0, alpha=0.4,
            label="EKF trajectory")
    ax.plot(gt_x, gt_y, color="tab:green", lw=1.0, alpha=0.4,
            label="Ground truth")

    n          = len(ek_x)
    step       = max(1, n // 30)   # ~30 ellipses
    for i in range(0, n, step):
        P2 = np.array([[p_xx[i], p_xy[i]],
                       [p_xy[i], p_yy[i]]])
        alpha_val = 0.2 + 0.6 * (i / n)
        el = _make_cov_ellipse(ek_x[i], ek_y[i], P2, n_std=2.0,
                               edgecolor="tab:blue", facecolor="tab:blue",
                               alpha=alpha_val * 0.35, linewidth=1.0)
        ax.add_patch(el)

    for b in beacons:
        label = b.get("name", f"BC{b['id']}")
        ax.scatter(b["x"], b["y"], marker="^", s=160, color="red", zorder=6)
        ax.annotate(label, xy=(b["x"], b["y"]),
                    xytext=(5, 6), textcoords="offset points",
                    color="red", fontsize=9, fontweight="bold")

    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_title("EKF covariance ellipses (2σ) along trajectory")
    ax.legend(loc="best", fontsize=9)
    ax.set_aspect("equal")
    margin = 0.3
    ax.set_xlim(-FLOOR_HALF - margin, FLOOR_HALF + margin)
    ax.set_ylim(-FLOOR_HALF - margin, FLOOR_HALF + margin)
    ax.grid(True, linestyle=":", alpha=0.6)

    out = os.path.join(out_dir, "16_covariance_ellipse.png")
    fig.tight_layout()
    fig.savefig(out, dpi=150)
    plt.close(fig)
    print(f"[Plot] Lưu covariance ellipse → {out}")


def _plot_consistency(out_dir, t, nis_mean, nees) -> None:
    """Plot 17 — NIS/NEES consistency theo thời gian."""
    # 95% upper bounds for chi-square (per-step)
    # NIS: df=2 (range+bearing), NEES: df=3 (x,y,theta)
    nis_upper_95 = 5.991
    nees_upper_95 = 7.815

    fig, (ax_nis, ax_nees) = plt.subplots(2, 1, figsize=(10, 7), sharex=True)

    ax_nis.plot(t, nis_mean, color="tab:purple", lw=1.6, label="NIS (mean over beacons)")
    ax_nis.axhline(nis_upper_95, color="crimson", lw=1.2, ls="--", label="chi2 95% (df=2)")
    ax_nis.set_ylabel("NIS")
    ax_nis.set_title("Consistency metrics over time")
    ax_nis.legend(fontsize=9)
    ax_nis.grid(True, linestyle=":", alpha=0.6)

    ax_nees.plot(t, nees, color="tab:brown", lw=1.6, label="NEES (state x,y,theta)")
    ax_nees.axhline(nees_upper_95, color="crimson", lw=1.2, ls="--", label="chi2 95% (df=3)")
    ax_nees.set_xlabel("Time (s)")
    ax_nees.set_ylabel("NEES")
    ax_nees.legend(fontsize=9)
    ax_nees.grid(True, linestyle=":", alpha=0.6)

    out = os.path.join(out_dir, "17_nis_nees.png")
    fig.tight_layout()
    fig.savefig(out, dpi=150)
    plt.close(fig)
    print(f"[Plot] Lưu NIS/NEES → {out}")
