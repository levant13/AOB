"""
experiment_qr.py — Chạy EKF offline với 5 bộ Q/R khác nhau.

Đọc Lab2/log_ekf.csv (có sẵn wl_noisy, wr_noisy, gt_x/y/theta, v),
tái tạo dt_sim đúng từ GT displacement / v_cmd,
replay EKF với từng bộ Q/R, vẽ 4 đồ thị so sánh.

Chạy: python experiment_qr.py
"""

import math, os
import sys
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Ellipse, Rectangle

if __package__ is None or __package__ == "":
    sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from Src.ekf import EKF, wrap_angle, compute_nis, compute_nees
from Src.config import BEACONS, FLOOR_HALF, WHEEL_RADIUS, WHEEL_BASE

# ---------------------------------------------------------------------------
# 5 bộ Q / R cần thử nghiệm
# ---------------------------------------------------------------------------
#   Q = diag([σ_wl², σ_wr²])  — noise bánh (rad/s)²
#   R = diag([σ_range², σ_bearing²])  — noise cảm biến (m², rad²)
EXPERIMENTS = [
    {
        "name": "Low Q, Low R",
        "desc": "Trust both model & sensor",
        "Q": np.diag([0.01**2, 0.01**2]),
        "R": np.diag([0.05**2, 0.01**2]),
    },
    {
        "name": "Mid Q, Mid R",
        "desc": "Balanced (baseline)",
        "Q": np.diag([0.02**2, 0.02**2]),
        "R": np.diag([0.10**2, 0.03**2]),
    },
    {
        "name": "High Q, High R",
        "desc": "Distrust both model & sensor",
        "Q": np.diag([0.10**2, 0.10**2]),
        "R": np.diag([0.50**2, 0.15**2]),
    },
    {
        "name": "Low Q, High R",
        "desc": "Trust model, distrust sensor",
        "Q": np.diag([0.01**2, 0.01**2]),
        "R": np.diag([0.50**2, 0.15**2]),
    },
    {
        "name": "High Q, Low R",
        "desc": "Distrust model, trust sensor",
        "Q": np.diag([0.10**2, 0.10**2]),
        "R": np.diag([0.05**2, 0.01**2]),
    },
]

CSV_PATH = "Lab2/log_ekf.csv"
OUT_DIR  = "Lab2/plots/qr_experiment"

# ---------------------------------------------------------------------------
# Step 1: Tính dt_sim từ GT displacement / v_cmd
# ---------------------------------------------------------------------------
def compute_dt_sim(df: pd.DataFrame) -> np.ndarray:
    """
    dt_sim[i] = distance robot actually moved in sim / v_cmd[i].
    Fallback to 0.025 s when v ≈ 0 (robot stationary / turning in place).
    Clip to [0.005, 2.0] s to avoid outliers.
    """
    n = len(df)
    dt_sim = np.full(n, 0.025)

    gt_x = df["gt_x"].values
    gt_y = df["gt_y"].values
    v    = df["v"].values

    for i in range(1, n):
        dx = gt_x[i] - gt_x[i - 1]
        dy = gt_y[i] - gt_y[i - 1]
        dist = math.sqrt(dx**2 + dy**2)
        vi   = abs(v[i])
        if vi > 1e-3:
            dt_est = dist / vi
            dt_sim[i] = float(np.clip(dt_est, 0.005, 2.0))
        # else: keep fallback 0.025

    return dt_sim


# ---------------------------------------------------------------------------
# Step 2: Tái tạo odometry dead-reckoning từ wl_noisy/wr_noisy + dt_sim
# ---------------------------------------------------------------------------
def compute_odometry(df: pd.DataFrame, dt_sim: np.ndarray) -> tuple:
    """
    Tái tạo dead-reckoning đúng với dt_sim.
    Trả về (od_x, od_y, od_theta) arrays shape (n,).
    """
    n   = len(df)
    wl  = df["wl_noisy"].values
    wr  = df["wr_noisy"].values
    r   = WHEEL_RADIUS
    L   = WHEEL_BASE

    od_x   = np.zeros(n)
    od_y   = np.zeros(n)
    od_th  = np.zeros(n)

    od_x[0]  = df["gt_x"].iloc[0]
    od_y[0]  = df["gt_y"].iloc[0]
    od_th[0] = df["gt_theta"].iloc[0]

    for i in range(1, n):
        x, y, th = od_x[i-1], od_y[i-1], od_th[i-1]
        dt = dt_sim[i]
        v  = r * (wl[i] + wr[i]) / 2.0
        w  = r * (wr[i] - wl[i]) / L

        if abs(w) > 1e-6:
            rt  = v / w
            dth = w * dt
            x  += rt * (-math.sin(th) + math.sin(th + dth))
            y  += rt * ( math.cos(th) - math.cos(th + dth))
            th += dth
        else:
            x  += v * dt * math.cos(th)
            y  += v * dt * math.sin(th)

        od_x[i]  = x
        od_y[i]  = y
        od_th[i] = wrap_angle(th)

    return od_x, od_y, od_th


# ---------------------------------------------------------------------------
# Step 3: Replay EKF với Q/R cho trước
# ---------------------------------------------------------------------------
def replay_ekf(df: pd.DataFrame, dt_sim: np.ndarray,
               Q: np.ndarray, R: np.ndarray,
               seed: int = 42) -> dict:
    """
    Replay EKF trên dữ liệu CSV với Q, R cho trước.
    Noise được tái tạo từ seed cố định → so sánh công bằng giữa 3 bộ.
    Trả về dict: ekf_x, ekf_y, ekf_theta, p_xx, p_yy, p_xy,
                 nis_mean, nis_max, nees, nees_pos
    """
    rng = np.random.default_rng(seed=seed)

    x0  = df["gt_x"].iloc[0]
    y0  = df["gt_y"].iloc[0]
    th0 = df["gt_theta"].iloc[0]
    ekf = EKF(x0, y0, th0, Q=Q, R=R)

    ex, ey, eth = [], [], []
    pxx, pyy, pxy = [], [], []
    nis_mean, nis_max = [], []
    nees, nees_pos = [], []

    gt_x   = df["gt_x"].values
    gt_y   = df["gt_y"].values
    gt_th  = df["gt_theta"].values
    wl_n   = df["wl_noisy"].values
    wr_n   = df["wr_noisy"].values

    sig_r   = math.sqrt(R[0, 0])   # range noise std
    sig_phi = math.sqrt(R[1, 1])   # bearing noise std

    for i in range(len(df)):
        dt = dt_sim[i]

        # --- Predict ---
        ekf.predict(wl_n[i], wr_n[i], dt)

        # --- Update with every beacon ---
        gx, gy, gth = gt_x[i], gt_y[i], gt_th[i]
        nis_step = []
        for b in BEACONS:
            dx  = b["x"] - gx
            dy  = b["y"] - gy
            d   = math.sqrt(dx**2 + dy**2)
            phi = wrap_angle(math.atan2(dy, dx) - gth)
            z   = np.array([
                d   + rng.normal(0, sig_r),
                wrap_angle(phi + rng.normal(0, sig_phi)),
            ])
            y, _, S = ekf.update(z, b)
            nis_step.append(compute_nis(y, S))

        x_true = np.array([gx, gy, gth])
        nees_full = compute_nees(ekf.mu, ekf.P, x_true)
        e_xy = np.array([gx - ekf.mu[0], gy - ekf.mu[1]])
        try:
            nees_xy = float(e_xy.T @ np.linalg.solve(ekf.P[:2, :2], e_xy))
        except np.linalg.LinAlgError:
            nees_xy = float("nan")

        ex.append(ekf.mu[0]); ey.append(ekf.mu[1]); eth.append(ekf.mu[2])
        pxx.append(ekf.P[0, 0]); pyy.append(ekf.P[1, 1]); pxy.append(ekf.P[0, 1])
        nis_arr = np.asarray(nis_step, dtype=float)
        nis_mean.append(float(np.nanmean(nis_arr)))
        nis_max.append(float(np.nanmax(nis_arr)))
        nees.append(float(nees_full))
        nees_pos.append(float(nees_xy))

    return dict(
        ekf_x=np.array(ex), ekf_y=np.array(ey), ekf_theta=np.array(eth),
        p_xx=np.array(pxx), p_yy=np.array(pyy), p_xy=np.array(pxy),
        nis_mean=np.array(nis_mean), nis_max=np.array(nis_max),
        nees=np.array(nees), nees_pos=np.array(nees_pos),
    )


# ---------------------------------------------------------------------------
# Helper: vẽ covariance ellipse 2σ
# ---------------------------------------------------------------------------
def _ellipse(cx, cy, pxx, pyy, pxy, n_std=2.0, **kw):
    P2   = np.array([[pxx, pxy], [pxy, pyy]])
    vals, vecs = np.linalg.eigh(P2)
    vals = np.maximum(vals, 0)
    order = vals.argsort()[::-1]
    vals, vecs = vals[order], vecs[:, order]
    angle = math.degrees(math.atan2(vecs[1, 0], vecs[0, 0]))
    return Ellipse(
        xy=(cx, cy),
        width=2 * n_std * math.sqrt(vals[0]),
        height=2 * n_std * math.sqrt(vals[1]),
        angle=angle, **kw
    )


# ---------------------------------------------------------------------------
# One figure per Q/R setting per chart type → 5 settings × 4 charts = 20 PNGs
# Output naming: {slug}_{chart}.png   e.g. low_q_low_r_trajectory.png
# ---------------------------------------------------------------------------
COLORS = {
    "Low Q, Low R":   "tab:blue",
    "Mid Q, Mid R":   "tab:orange",
    "High Q, High R": "tab:green",
    "Low Q, High R":  "tab:purple",
    "High Q, Low R":  "tab:red",
}


def _slug(name: str) -> str:
    """'Low Q, High R' → 'low_q_high_r'"""
    return name.lower().replace(", ", "_").replace(" ", "_")


def _floor_rect():
    return Rectangle(
        (-FLOOR_HALF, -FLOOR_HALF), FLOOR_HALF * 2, FLOOR_HALF * 2,
        lw=1.2, edgecolor="dimgray", facecolor="white", zorder=0
    )


def _plot_trajectory(exp: dict, res: dict, col: str,
                     gt_x, gt_y, od_x, od_y, path: str):
    """Trajectory: Ground Truth vs Odometry vs EKF."""
    fig, ax = plt.subplots(figsize=(7, 7))
    ax.set_facecolor("whitesmoke")
    ax.add_patch(_floor_rect())
    ax.plot(gt_x, gt_y, color="tab:green", lw=2.0, label="Ground Truth")
    ax.plot(od_x, od_y, color="gray",      lw=1.4, ls="--",
            label="Odometry (dead-reckoning)")
    ax.plot(res["ekf_x"], res["ekf_y"], color=col, lw=2.0, ls="-.",
            label="EKF estimate")
    # Start / end markers
    ax.scatter(gt_x[0],  gt_y[0],  marker="o", s=80, color="black",
               zorder=6, label="Start")
    ax.scatter(gt_x[-1], gt_y[-1], marker="s", s=80, color="black",
               zorder=6, label="End")
    for b in BEACONS:
        ax.scatter(b["x"], b["y"], marker="^", s=90, color="crimson", zorder=5)
        ax.annotate(b["name"], (b["x"], b["y"]), xytext=(5, 5),
                    textcoords="offset points", fontsize=8, color="crimson")
    ax.set_title(f"Trajectory  —  {exp['name']}\n{exp['desc']}",
                 fontsize=11, fontweight="bold")
    ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)")
    ax.set_aspect("equal")
    ax.set_xlim(-FLOOR_HALF - .4, FLOOR_HALF + .4)
    ax.set_ylim(-FLOOR_HALF - .4, FLOOR_HALF + .4)
    ax.legend(fontsize=8, loc="upper right")
    ax.grid(True, ls=":", alpha=.5)
    fig.tight_layout()
    fig.savefig(path, dpi=150); plt.close(fig)
    print(f"[Plot] Saved → {path}")


def _plot_error(exp: dict, res: dict, col: str,
                t, gt_x, gt_y, od_x, od_y, path: str):
    """Position error (Euclidean) over time."""
    err_od = np.sqrt((gt_x - od_x)**2 + (gt_y - od_y)**2)
    err_ek = np.sqrt((gt_x - res["ekf_x"])**2 + (gt_y - res["ekf_y"])**2)
    rmse   = np.sqrt(np.mean(err_ek**2))

    fig, ax = plt.subplots(figsize=(8, 4))
    ax.plot(t, err_od, color="gray", lw=1.4, ls="--",
            label=f"Odometry  RMSE={np.sqrt(np.mean(err_od**2)):.3f} m")
    ax.plot(t, err_ek, color=col,   lw=2.0,
            label=f"EKF  RMSE={rmse:.3f} m")
    ax.set_title(f"Position Error over Time  —  {exp['name']}\n{exp['desc']}",
                 fontsize=11, fontweight="bold")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Euclidean position error (m)")
    ax.legend(fontsize=9)
    ax.grid(True, ls=":", alpha=.5)
    fig.tight_layout()
    fig.savefig(path, dpi=150); plt.close(fig)
    print(f"[Plot] Saved → {path}")


def _plot_covariance(exp: dict, res: dict, col: str,
                     gt_x, gt_y, path: str):
    """EKF trajectory with 2-sigma covariance ellipses."""
    fig, ax = plt.subplots(figsize=(7, 7))
    ax.set_facecolor("whitesmoke")
    ax.add_patch(_floor_rect())
    ax.plot(gt_x, gt_y, color="tab:green", lw=1.2, alpha=.6,
            label="Ground Truth")
    ax.plot(res["ekf_x"], res["ekf_y"], color=col, lw=1.4, alpha=.7,
            label="EKF estimate")
    n    = len(res["ekf_x"])
    step = max(1, n // 20)
    for i in range(0, n, step):
        el = _ellipse(
            res["ekf_x"][i], res["ekf_y"][i],
            res["p_xx"][i], res["p_yy"][i], res["p_xy"][i],
            n_std=2.0, edgecolor=col, facecolor=col,
            alpha=0.18, linewidth=0.9
        )
        ax.add_patch(el)
    for b in BEACONS:
        ax.scatter(b["x"], b["y"], marker="^", s=90, color="crimson", zorder=5)
        ax.annotate(b["name"], (b["x"], b["y"]), xytext=(5, 5),
                    textcoords="offset points", fontsize=8, color="crimson")
    ax.set_title(
        f"Covariance Ellipses (2\u03c3)  —  {exp['name']}\n{exp['desc']}",
        fontsize=11, fontweight="bold")
    ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)")
    ax.set_aspect("equal")
    ax.set_xlim(-FLOOR_HALF - .4, FLOOR_HALF + .4)
    ax.set_ylim(-FLOOR_HALF - .4, FLOOR_HALF + .4)
    ax.legend(fontsize=8, loc="upper right")
    ax.grid(True, ls=":", alpha=.5)
    fig.tight_layout()
    fig.savefig(path, dpi=150); plt.close(fig)
    print(f"[Plot] Saved → {path}")


def _plot_sigma(exp: dict, res: dict, col: str, t, path: str):
    """Standard deviations sigma_x and sigma_y over time."""
    sx = np.sqrt(np.maximum(res["p_xx"], 0))
    sy = np.sqrt(np.maximum(res["p_yy"], 0))

    fig, ax = plt.subplots(figsize=(8, 4))
    ax.plot(t, sx, color=col, lw=2.0,        label=r"$\sigma_x$  (std x)")
    ax.plot(t, sy, color=col, lw=2.0, ls="--", label=r"$\sigma_y$  (std y)")
    ax.set_title(
        f"Position Std Deviation over Time  —  {exp['name']}\n{exp['desc']}",
        fontsize=11, fontweight="bold")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Standard deviation (m)")
    ax.legend(fontsize=9)
    ax.grid(True, ls=":", alpha=.5)
    fig.tight_layout()
    fig.savefig(path, dpi=150); plt.close(fig)
    print(f"[Plot] Saved → {path}")


def _plot_consistency(exp: dict, res: dict, col: str, t, path: str):
    """NIS/NEES consistency plot for one Q/R setting."""
    nis_upper_95 = 5.991   # chi2.ppf(0.95, df=2)
    nees_upper_95 = 7.815  # chi2.ppf(0.95, df=3)

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(8, 6), sharex=True)
    ax1.plot(t, res["nis_mean"], color=col, lw=1.8, label="NIS mean")
    ax1.axhline(nis_upper_95, color="crimson", ls="--", lw=1.1,
                label="chi2 95% (df=2)")
    ax1.set_ylabel("NIS")
    ax1.set_title(f"NIS / NEES  —  {exp['name']}\n{exp['desc']}",
                  fontsize=11, fontweight="bold")
    ax1.legend(fontsize=8)
    ax1.grid(True, ls=":", alpha=.5)

    ax2.plot(t, res["nees"], color=col, lw=1.8, label="NEES")
    ax2.axhline(nees_upper_95, color="crimson", ls="--", lw=1.1,
                label="chi2 95% (df=3)")
    ax2.set_xlabel("Time (s)")
    ax2.set_ylabel("NEES")
    ax2.legend(fontsize=8)
    ax2.grid(True, ls=":", alpha=.5)

    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)
    print(f"[Plot] Saved → {path}")


def plot_all(df: pd.DataFrame, dt_sim: np.ndarray,
             od_x, od_y, results: list):
    os.makedirs(OUT_DIR, exist_ok=True)

    t    = df["t"].values
    gt_x = df["gt_x"].values
    gt_y = df["gt_y"].values

    for exp, res in zip(EXPERIMENTS, results):
        slug = _slug(exp["name"])
        col  = COLORS[exp["name"]]

        _plot_trajectory(
            exp, res, col, gt_x, gt_y, od_x, od_y,
            path=f"{OUT_DIR}/{slug}_trajectory.png")

        _plot_error(
            exp, res, col, t, gt_x, gt_y, od_x, od_y,
            path=f"{OUT_DIR}/{slug}_error.png")

        _plot_covariance(
            exp, res, col, gt_x, gt_y,
            path=f"{OUT_DIR}/{slug}_covariance.png")

        _plot_sigma(
            exp, res, col, t,
            path=f"{OUT_DIR}/{slug}_sigma.png")

        _plot_consistency(
            exp, res, col, t,
            path=f"{OUT_DIR}/{slug}_nis_nees.png")


# ---------------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------------
if __name__ == "__main__":
    df = pd.read_csv(CSV_PATH)
    print(f"[Data] Loaded {len(df)} steps from {CSV_PATH}")

    # Compute dt_sim from GT displacement
    dt_sim = compute_dt_sim(df)
    print(f"[dt  ] dt_sim: min={dt_sim.min():.4f}  max={dt_sim.max():.4f}  mean={dt_sim.mean():.4f} s")

    # Reconstruct odometry with correct dt_sim
    od_x, od_y, od_th = compute_odometry(df, dt_sim)
    od_err = np.sqrt((df["gt_x"].values - od_x)**2 + (df["gt_y"].values - od_y)**2)
    print(f"[Odom] Reconstructed odometry RMSE = {np.sqrt(np.mean(od_err**2)):.4f} m")

    results = []
    for exp in EXPERIMENTS:
        print(f"[Run ] {exp['name']} ...")
        res  = replay_ekf(df, dt_sim, exp["Q"], exp["R"])
        rmse = np.sqrt(np.mean(
            (df["gt_x"].values - res["ekf_x"])**2 +
            (df["gt_y"].values - res["ekf_y"])**2
        ))
        print(f"       RMSE = {rmse:.4f} m")
        results.append(res)

    plot_all(df, dt_sim, od_x, od_y, results)
    print(f"\nDone! 25 individual plots saved in: {OUT_DIR}")
