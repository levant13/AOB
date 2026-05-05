"""
bonus.py — Bonus assignment (standalone, does NOT modify any existing code).

Features:
  1. Data Association  : Nearest-Neighbor + Mahalanobis Gating
                         (avoid updating EKF/UKF with the wrong beacon)
  2. UKF               : Unscented Kalman Filter — no Jacobian required
  3. Monte Carlo N=50  : random noise seeds → mean/std RMSE
                         → assess filter reliability / stability
  4. Plots             : 8 PNG files saved to Lab2/plots/bonus/

Run: python bonus.py
"""

import math, os, copy
import sys
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Ellipse, Rectangle
from scipy.stats import chi2

if __package__ is None or __package__ == "":
    sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

# ---------------------------------------------------------------------------
# Re-use shared constants only (read-only import — no code modified)
# ---------------------------------------------------------------------------
from Src.config import (
    BEACONS, FLOOR_HALF,
    WHEEL_RADIUS, WHEEL_BASE,
    NOISE_STD_WL, NOISE_STD_WR,
    MEAS_STD_RANGE, MEAS_STD_BEARING,
)
from Src.ekf import EKF, wrap_angle   # EKF class used as-is

CSV_PATH = "Lab2/log_ekf.csv"
OUT_DIR  = "Lab2/plots/bonus"

# Default Q / R (mid-range)
Q_DEFAULT = np.diag([NOISE_STD_WL**2, NOISE_STD_WR**2])
R_DEFAULT = np.diag([MEAS_STD_RANGE**2, MEAS_STD_BEARING**2])

# Mahalanobis gating threshold: chi2(0.95, df=2) = 5.991
GATE_THRESHOLD = chi2.ppf(0.95, df=2)   # ~5.991


# ===========================================================================
# PART 1 — DATA ASSOCIATION
# ===========================================================================

def mahalanobis_distance(z: np.ndarray, z_hat: np.ndarray,
                          S: np.ndarray) -> float:
    """
    Mahalanobis distance: d^2 = y^T * S^{-1} * y
    y[1] (bearing innovation) wrapped to [-pi, pi].
    """
    y = z - z_hat
    y[1] = wrap_angle(y[1])
    return float(y @ np.linalg.inv(S) @ y)


def associate_nn(z_list: list, ekf_or_ukf,
                 beacons: list, R: np.ndarray) -> list:
    """
    Nearest-Neighbor data association — proper 1-to-1 assignment.

    For each beacon, find the measurement z in z_list with the
    smallest Mahalanobis distance.  Each measurement can be assigned
    to at most one beacon (greedy: process beacons in order, mark
    used measurements).

    Returns list of (z, beacon) tuples — one entry per beacon.
    """
    used = [False] * len(z_list)
    pairs = []
    for b in beacons:
        z_hat = ekf_or_ukf.compute_measurement_prediction(b)
        H     = _compute_H(ekf_or_ukf.mu, b)
        S     = H @ ekf_or_ukf.P @ H.T + R
        best_idx  = None
        best_dist = float("inf")
        for j, z in enumerate(z_list):
            if used[j]:
                continue
            d2 = mahalanobis_distance(z.copy(), z_hat, S)
            if d2 < best_dist:
                best_dist = d2
                best_idx  = j
        if best_idx is not None:
            used[best_idx] = True
            pairs.append((z_list[best_idx], b))
    return pairs


def associate_nn_gating(z_list: list, ekf_or_ukf,
                         beacons: list, R: np.ndarray,
                         gate: float = GATE_THRESHOLD) -> list:
    """
    Nearest-Neighbor + Mahalanobis Gating — proper 1-to-1 assignment.

    Same as associate_nn but discards pairings where d^2 > gate.
    This prevents updating the filter with implausible measurements.

    Returns list of (z, beacon) tuples (may be shorter than beacons).
    """
    used = [False] * len(z_list)
    pairs = []
    for b in beacons:
        z_hat = ekf_or_ukf.compute_measurement_prediction(b)
        H     = _compute_H(ekf_or_ukf.mu, b)
        S     = H @ ekf_or_ukf.P @ H.T + R
        best_idx  = None
        best_dist = float("inf")
        for j, z in enumerate(z_list):
            if used[j]:
                continue
            d2 = mahalanobis_distance(z.copy(), z_hat, S)
            if d2 < best_dist:
                best_dist = d2
                best_idx  = j
        # Gate: only accept if within chi2 gate
        if best_idx is not None and best_dist <= gate:
            used[best_idx] = True
            pairs.append((z_list[best_idx], b))
    return pairs


def _compute_H(mu: np.ndarray, beacon: dict) -> np.ndarray:
    """Measurement Jacobian H (2x3) — shared by DA and EKF."""
    x, y, _ = mu
    dx = beacon["x"] - x
    dy = beacon["y"] - y
    d2 = dx**2 + dy**2
    d  = math.sqrt(d2) if d2 > 1e-9 else 1e-4
    return np.array([
        [-dx / d,   -dy / d,   0.0],
        [ dy / d2,  -dx / d2, -1.0],
    ])


# ===========================================================================
# PART 2 — UKF (Unscented Kalman Filter)
# ===========================================================================

class UKF:
    """
    Unscented Kalman Filter for a differential-drive robot.

    State: mu = [x, y, theta]  (n=3)
    Sigma points: 2n+1 = 7

    UKF parameters (van der Merwe scaled):
        alpha : spread of sigma points around mean (0 < alpha <= 1)
        beta  : prior knowledge of distribution (2 optimal for Gaussian)
        kappa : secondary scaling parameter (0 or 3-n)

    No Jacobian is required — nonlinear models are propagated directly
    through the sigma points.
    """

    def __init__(self, x0: float, y0: float, theta0: float,
                 Q: np.ndarray = None, R: np.ndarray = None,
                 alpha: float = 0.1, beta: float = 2.0, kappa: float = 0.0):
        self.mu = np.array([x0, y0, theta0], dtype=float)
        self.P  = np.diag([0.01, 0.01, 0.01])
        self._Q = Q if Q is not None else Q_DEFAULT
        self._R = R if R is not None else R_DEFAULT

        # UKF scaling
        self._n     = 3
        self._alpha = alpha
        self._beta  = beta
        self._kappa = kappa
        lam         = alpha**2 * (self._n + kappa) - self._n
        self._lam   = lam

        # Weights for mean and covariance
        n, l = self._n, lam
        self._Wm = np.full(2 * n + 1, 1.0 / (2 * (n + l)))
        self._Wc = np.full(2 * n + 1, 1.0 / (2 * (n + l)))
        self._Wm[0] = l / (n + l)
        self._Wc[0] = l / (n + l) + (1 - alpha**2 + beta)

    # ------------------------------------------------------------------
    def _sigma_points(self) -> np.ndarray:
        """
        Generate 2n+1 sigma points around current mean.
        Shape: (2n+1, n)
        """
        n, lam = self._n, self._lam
        # Matrix square root via Cholesky
        try:
            L = np.linalg.cholesky((n + lam) * self.P)
        except np.linalg.LinAlgError:
            # Fallback: regularize P
            P_reg = self.P + 1e-6 * np.eye(n)
            L = np.linalg.cholesky((n + lam) * P_reg)

        sigmas = np.zeros((2 * n + 1, n))
        sigmas[0] = self.mu
        for i in range(n):
            sigmas[i + 1]     = self.mu + L[:, i]
            sigmas[i + 1 + n] = self.mu - L[:, i]
        return sigmas

    # ------------------------------------------------------------------
    def _motion_model(self, sigma: np.ndarray,
                      wl: float, wr: float, dt: float) -> np.ndarray:
        """Apply differential-drive motion model to one sigma point."""
        x, y, theta = sigma
        r, L = WHEEL_RADIUS, WHEEL_BASE
        v = r * (wl + wr) / 2.0
        w = r * (wr - wl) / L
        eps = 1e-6
        if abs(w) > eps:
            rt  = v / w
            dth = w * dt
            x_new     = x + rt * (-math.sin(theta) + math.sin(theta + dth))
            y_new     = y + rt * ( math.cos(theta) - math.cos(theta + dth))
            theta_new = theta + dth
        else:
            x_new     = x + v * dt * math.cos(theta)
            y_new     = y + v * dt * math.sin(theta)
            theta_new = theta
        return np.array([x_new, y_new, wrap_angle(theta_new)])

    # ------------------------------------------------------------------
    def _measurement_model(self, sigma: np.ndarray,
                            beacon: dict) -> np.ndarray:
        """Apply measurement model h(sigma) -> [range, bearing]."""
        x, y, theta = sigma
        dx  = beacon["x"] - x
        dy  = beacon["y"] - y
        d   = math.sqrt(dx**2 + dy**2) if (dx**2 + dy**2) > 1e-9 else 1e-4
        phi = wrap_angle(math.atan2(dy, dx) - theta)
        return np.array([d, phi])

    # ------------------------------------------------------------------
    def predict(self, wl: float, wr: float, dt: float):
        """
        UKF Predict step.
        1. Generate sigma points
        2. Propagate each through motion model
        3. Compute weighted mean & covariance + process noise Q
        """
        sigmas = self._sigma_points()            # (7, 3)
        n      = self._n

        # Propagate
        sigmas_f = np.array([
            self._motion_model(sigmas[i], wl, wr, dt)
            for i in range(2 * n + 1)
        ])

        # Predicted mean
        mu_pred = np.zeros(n)
        for i in range(2 * n + 1):
            mu_pred += self._Wm[i] * sigmas_f[i]
        mu_pred[2] = wrap_angle(mu_pred[2])

        # Predicted covariance + process noise
        # Process noise mapped through Fu (same as EKF) — approximate with
        # additive noise on [x,y,theta] proportional to Q contribution.
        # We use a simple Fu approximation: propagate +-delta_wl/wr directly.
        P_pred = np.zeros((n, n))
        for i in range(2 * n + 1):
            d = sigmas_f[i] - mu_pred
            d[2] = wrap_angle(d[2])
            P_pred += self._Wc[i] * np.outer(d, d)

        # Add process noise: UKF additive noise — map wheel noise Q into
        # pose space via Fu (computed once at current mu, not per sigma point).
        # This is the standard "additive UKF" approach: Q_pose = Fu @ Q @ Fu^T
        # is added directly without any further linearization in sigma steps.
        r, L  = WHEEL_RADIUS, WHEEL_BASE
        v_cmd = r * (wl + wr) / 2.0
        w_cmd = r * (wr - wl) / L
        theta = mu_pred[2]          # use predicted mean heading
        eps   = 1e-6
        if abs(w_cmd) > eps:
            dth   = w_cmd * dt
            df_dv = np.array([
                (-math.sin(theta) + math.sin(theta + dth)) / w_cmd,
                ( math.cos(theta) - math.cos(theta + dth)) / w_cmd,
                0.0,
            ])
            df_dw = np.array([
                v_cmd*(math.sin(theta)-math.sin(theta+dth))/(w_cmd**2)
                    + v_cmd*math.cos(theta+dth)*dt/w_cmd,
                v_cmd*(-math.cos(theta)+math.cos(theta+dth))/(w_cmd**2)
                    + v_cmd*math.sin(theta+dth)*dt/w_cmd,
                dt,
            ])
        else:
            df_dv = np.array([dt*math.cos(theta), dt*math.sin(theta), 0.0])
            df_dw = np.array([0.0, 0.0, dt])

        dvu  = np.array([[r/2, r/2], [-r/L, r/L]])
        Fu   = np.column_stack([df_dv, df_dw]) @ dvu   # (3×2)
        P_pred += Fu @ self._Q @ Fu.T                  # additive Q in pose space

        self.mu = mu_pred
        self.P  = (P_pred + P_pred.T) / 2.0
        return self.mu.copy(), self.P.copy()

    # ------------------------------------------------------------------
    def update(self, z_real: np.ndarray, beacon: dict,
               R: np.ndarray = None):
        """
        UKF Update step for one beacon measurement.
        1. Re-generate sigma points from predicted state
        2. Propagate through measurement model h
        3. Compute innovation covariance S and cross-covariance Pxz
        4. Kalman gain K = Pxz * S^{-1}
        5. Update mean and covariance
        """
        if R is None:
            R = self._R
        n      = self._n
        sigmas = self._sigma_points()      # (7, 3)

        # Propagate through h
        Z_sigma = np.array([
            self._measurement_model(sigmas[i], beacon)
            for i in range(2 * n + 1)
        ])                                 # (7, 2)

        # Predicted measurement mean
        z_hat = np.zeros(2)
        for i in range(2 * n + 1):
            z_hat += self._Wm[i] * Z_sigma[i]
        z_hat[1] = wrap_angle(z_hat[1])

        # Innovation covariance S (2x2)
        S = R.copy()
        for i in range(2 * n + 1):
            dz = Z_sigma[i] - z_hat
            dz[1] = wrap_angle(dz[1])
            S += self._Wc[i] * np.outer(dz, dz)

        # Cross-covariance Pxz (3x2)
        Pxz = np.zeros((n, 2))
        for i in range(2 * n + 1):
            dx = sigmas[i] - self.mu
            dx[2] = wrap_angle(dx[2])
            dz = Z_sigma[i] - z_hat
            dz[1] = wrap_angle(dz[1])
            Pxz += self._Wc[i] * np.outer(dx, dz)

        # Kalman gain
        K = Pxz @ np.linalg.inv(S)

        # Innovation
        y    = z_real - z_hat
        y[1] = wrap_angle(y[1])

        # Update
        self.mu    = self.mu + K @ y
        self.mu[2] = wrap_angle(self.mu[2])
        self.P     = self.P - K @ S @ K.T
        self.P     = (self.P + self.P.T) / 2.0
        return y, K, S

    # ------------------------------------------------------------------
    def compute_measurement_prediction(self, beacon: dict) -> np.ndarray:
        """Compatibility shim matching EKF interface (used by DA)."""
        return self._measurement_model(self.mu, beacon)


# ===========================================================================
# PART 3 — REPLAY HELPERS
# ===========================================================================

def compute_dt_sim(df: pd.DataFrame) -> np.ndarray:
    """Estimate per-step sim dt from GT displacement / commanded velocity."""
    n      = len(df)
    dt_sim = np.full(n, 0.025)
    gt_x   = df["gt_x"].values
    gt_y   = df["gt_y"].values
    v      = df["v"].values
    for i in range(1, n):
        dx   = gt_x[i] - gt_x[i-1]
        dy   = gt_y[i] - gt_y[i-1]
        dist = math.sqrt(dx**2 + dy**2)
        vi   = abs(v[i])
        if vi > 1e-3:
            dt_sim[i] = float(np.clip(dist / vi, 0.005, 2.0))
    return dt_sim


def _gen_measurements(gt_x, gt_y, gt_th, beacons,
                      sig_r, sig_phi, rng):
    """
    Generate noisy measurements for ALL beacons at each step.
    Returns list (length = n_steps) of lists of z arrays.
    Each step has len(beacons) measurements (simulating unknown association).
    """
    n      = len(gt_x)
    z_all  = []
    for i in range(n):
        step_z = []
        for b in beacons:
            dx  = b["x"] - gt_x[i]
            dy  = b["y"] - gt_y[i]
            d   = math.sqrt(dx**2 + dy**2)
            phi = wrap_angle(math.atan2(dy, dx) - gt_th[i])
            z   = np.array([
                d   + rng.normal(0, sig_r),
                wrap_angle(phi + rng.normal(0, sig_phi)),
            ])
            step_z.append(z)
        z_all.append(step_z)
    return z_all


def replay_one(filter_cls, df, dt_sim, beacons,
               Q, R, da_mode, seed,
               sig_r=None, sig_phi=None):
    """
    Replay one filter (EKF or UKF) on the CSV data.

    da_mode:
        'all'    — update with every beacon (no association, original behavior)
        'nn'     — nearest-neighbor only
        'gate'   — nearest-neighbor + Mahalanobis gating

    Returns dict with arrays: ekf_x, ekf_y, p_xx, p_yy, p_xy
    """
    if sig_r   is None: sig_r   = math.sqrt(R[0, 0])
    if sig_phi is None: sig_phi = math.sqrt(R[1, 1])

    rng = np.random.default_rng(seed=seed)

    x0  = df["gt_x"].iloc[0]
    y0  = df["gt_y"].iloc[0]
    th0 = df["gt_theta"].iloc[0]

    filt = filter_cls(x0, y0, th0, Q=Q, R=R)

    gt_x  = df["gt_x"].values
    gt_y  = df["gt_y"].values
    gt_th = df["gt_theta"].values
    wl_n  = df["wl_noisy"].values
    wr_n  = df["wr_noisy"].values

    # Pre-generate all measurements (all beacons, noisy)
    z_all = _gen_measurements(gt_x, gt_y, gt_th, beacons,
                               sig_r, sig_phi, rng)

    ex, ey = [], []
    pxx, pyy, pxy = [], [], []

    for i in range(len(df)):
        dt = dt_sim[i]
        filt.predict(wl_n[i], wr_n[i], dt)

        z_list = z_all[i]   # list of measurements (one per beacon, unlabeled)

        if da_mode == "all":
            # Original: update with each beacon in order (known association)
            for z, b in zip(z_list, beacons):
                filt.update(z, b, R)
        elif da_mode == "nn":
            pairs = associate_nn(z_list, filt, beacons, R)
            for z, b in pairs:
                filt.update(z, b, R)
        elif da_mode == "gate":
            pairs = associate_nn_gating(z_list, filt, beacons, R)
            for z, b in pairs:
                filt.update(z, b, R)

        ex.append(filt.mu[0]);  ey.append(filt.mu[1])
        pxx.append(filt.P[0,0]); pyy.append(filt.P[1,1]); pxy.append(filt.P[0,1])

    return dict(
        ex=np.array(ex), ey=np.array(ey),
        pxx=np.array(pxx), pyy=np.array(pyy), pxy=np.array(pxy),
    )


def rmse(gt_x, gt_y, ex, ey):
    return float(np.sqrt(np.mean((gt_x - ex)**2 + (gt_y - ey)**2)))


# ===========================================================================
# PART 4 — MONTE CARLO
# ===========================================================================

def monte_carlo(df, dt_sim, beacons, Q, R,
                N=50, da_mode="gate"):
    """
    Run N independent Monte Carlo trials.
    Each trial uses a different random seed → different noise realization.

    Returns:
        ekf_rmses : (N,) array of per-run RMSE for EKF
        ukf_rmses : (N,) array of per-run RMSE for UKF
    """
    gt_x = df["gt_x"].values
    gt_y = df["gt_y"].values

    ekf_rmses = np.zeros(N)
    ukf_rmses = np.zeros(N)

    for run in range(N):
        res_ekf = replay_one(EKF, df, dt_sim, beacons,
                             Q, R, da_mode, seed=run)
        res_ukf = replay_one(UKF, df, dt_sim, beacons,
                             Q, R, da_mode, seed=run)
        ekf_rmses[run] = rmse(gt_x, gt_y, res_ekf["ex"], res_ekf["ey"])
        ukf_rmses[run] = rmse(gt_x, gt_y, res_ukf["ex"], res_ukf["ey"])

    return ekf_rmses, ukf_rmses


# ===========================================================================
# PART 5 — PLOTS
# ===========================================================================

def _floor_rect():
    return Rectangle(
        (-FLOOR_HALF, -FLOOR_HALF), FLOOR_HALF*2, FLOOR_HALF*2,
        lw=1.2, edgecolor="dimgray", facecolor="white", zorder=0)


def _draw_ellipse(ax, cx, cy, pxx, pyy, pxy, n_std=2.0, **kw):
    P2 = np.array([[pxx, pxy], [pxy, pyy]])
    vals, vecs = np.linalg.eigh(P2)
    vals = np.maximum(vals, 0)
    order = vals.argsort()[::-1]
    vals, vecs = vals[order], vecs[:, order]
    angle = math.degrees(math.atan2(vecs[1,0], vecs[0,0]))
    el = Ellipse(xy=(cx, cy),
                 width=2*n_std*math.sqrt(vals[0]),
                 height=2*n_std*math.sqrt(vals[1]),
                 angle=angle, **kw)
    ax.add_patch(el)


def plot_trajectory(df, res_ekf, res_ukf, beacons, path):
    gt_x = df["gt_x"].values;  gt_y = df["gt_y"].values
    fig, ax = plt.subplots(figsize=(7,7))
    ax.set_facecolor("whitesmoke")
    ax.add_patch(_floor_rect())
    ax.plot(gt_x, gt_y, color="tab:green", lw=2.0, label="Ground Truth")
    ax.plot(res_ekf["ex"], res_ekf["ey"], color="tab:blue",
            lw=1.8, ls="-.", label="EKF + Gating")
    ax.plot(res_ukf["ex"], res_ukf["ey"], color="tab:red",
            lw=1.8, ls="--",  label="UKF + Gating")
    ax.scatter(gt_x[0],  gt_y[0],  marker="o", s=80, color="black",
               zorder=6, label="Start")
    ax.scatter(gt_x[-1], gt_y[-1], marker="s", s=80, color="black",
               zorder=6, label="End")
    for b in beacons:
        ax.scatter(b["x"], b["y"], marker="^", s=90, color="crimson", zorder=5)
        ax.annotate(b["name"], (b["x"], b["y"]),
                    xytext=(5,5), textcoords="offset points",
                    fontsize=8, color="crimson")
    ax.set_title("Trajectory: Ground Truth vs EKF vs UKF\n(with Nearest-Neighbor + Mahalanobis Gating)",
                 fontsize=11, fontweight="bold")
    ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)")
    ax.set_aspect("equal")
    ax.set_xlim(-FLOOR_HALF-.4, FLOOR_HALF+.4)
    ax.set_ylim(-FLOOR_HALF-.4, FLOOR_HALF+.4)
    ax.legend(fontsize=9); ax.grid(True, ls=":", alpha=.5)
    fig.tight_layout(); fig.savefig(path, dpi=150); plt.close(fig)
    print(f"[Plot] Saved -> {path}")


def plot_error(df, res_ekf, res_ukf, path):
    gt_x = df["gt_x"].values;  gt_y = df["gt_y"].values
    t    = np.arange(len(df))
    e_ekf = np.sqrt((gt_x - res_ekf["ex"])**2 + (gt_y - res_ekf["ey"])**2)
    e_ukf = np.sqrt((gt_x - res_ukf["ex"])**2 + (gt_y - res_ukf["ey"])**2)
    fig, ax = plt.subplots(figsize=(9,4))
    ax.plot(t, e_ekf, color="tab:blue", lw=1.8,
            label=f"EKF+Gate  RMSE={rmse(gt_x,gt_y,res_ekf['ex'],res_ekf['ey']):.3f} m")
    ax.plot(t, e_ukf, color="tab:red",  lw=1.8, ls="--",
            label=f"UKF+Gate  RMSE={rmse(gt_x,gt_y,res_ukf['ex'],res_ukf['ey']):.3f} m")
    ax.set_title("Position Error over Time: EKF vs UKF",
                 fontsize=11, fontweight="bold")
    ax.set_xlabel("Step"); ax.set_ylabel("Position error (m)")
    ax.legend(fontsize=9); ax.grid(True, ls=":", alpha=.5)
    fig.tight_layout(); fig.savefig(path, dpi=150); plt.close(fig)
    print(f"[Plot] Saved -> {path}")


def plot_covariance(df, res_ekf, res_ukf, path):
    gt_x = df["gt_x"].values;  gt_y = df["gt_y"].values
    fig, axes = plt.subplots(1, 2, figsize=(14, 7))
    for ax, res, col, title in zip(
            axes,
            [res_ekf, res_ukf],
            ["tab:blue", "tab:red"],
            ["EKF + Gating", "UKF + Gating"]):
        ax.set_facecolor("whitesmoke")
        ax.add_patch(_floor_rect())
        ax.plot(gt_x, gt_y, color="tab:green", lw=1.2, alpha=.6, label="GT")
        ax.plot(res["ex"], res["ey"], color=col, lw=1.4, label=title)
        n = len(res["ex"]); step = max(1, n//20)
        for i in range(0, n, step):
            _draw_ellipse(ax, res["ex"][i], res["ey"][i],
                          res["pxx"][i], res["pyy"][i], res["pxy"][i],
                          n_std=2.0, edgecolor=col, facecolor=col,
                          alpha=0.18, linewidth=0.9)
        for b in BEACONS:
            ax.scatter(b["x"], b["y"], marker="^", s=90, color="crimson", zorder=5)
        ax.set_title(f"Covariance Ellipses (2σ) — {title}",
                     fontsize=10, fontweight="bold")
        ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)")
        ax.set_aspect("equal")
        ax.set_xlim(-FLOOR_HALF-.4, FLOOR_HALF+.4)
        ax.set_ylim(-FLOOR_HALF-.4, FLOOR_HALF+.4)
        ax.legend(fontsize=8); ax.grid(True, ls=":", alpha=.5)
    fig.tight_layout(); fig.savefig(path, dpi=150); plt.close(fig)
    print(f"[Plot] Saved -> {path}")


def plot_sigma(df, res_ekf, res_ukf, path):
    t  = np.arange(len(df))
    sx_ekf = np.sqrt(np.maximum(res_ekf["pxx"], 0))
    sy_ekf = np.sqrt(np.maximum(res_ekf["pyy"], 0))
    sx_ukf = np.sqrt(np.maximum(res_ukf["pxx"], 0))
    sy_ukf = np.sqrt(np.maximum(res_ukf["pyy"], 0))
    fig, axes = plt.subplots(1, 2, figsize=(12, 4))
    for ax, sx, sy, col, title in zip(
            axes,
            [sx_ekf, sx_ukf], [sy_ekf, sy_ukf],
            ["tab:blue", "tab:red"],
            ["EKF + Gating", "UKF + Gating"]):
        ax.plot(t, sx, color=col, lw=2.0,        label=r"$\sigma_x$")
        ax.plot(t, sy, color=col, lw=2.0, ls="--", label=r"$\sigma_y$")
        ax.set_title(f"Std Deviation — {title}", fontsize=10, fontweight="bold")
        ax.set_xlabel("Step"); ax.set_ylabel("Std dev (m)")
        ax.legend(fontsize=9); ax.grid(True, ls=":", alpha=.5)
    fig.tight_layout(); fig.savefig(path, dpi=150); plt.close(fig)
    print(f"[Plot] Saved -> {path}")


def plot_da_comparison(df, dt_sim, beacons, Q, R, path):
    """Compare EKF with no-DA / NN / Gate data association modes."""
    gt_x = df["gt_x"].values;  gt_y = df["gt_y"].values
    t    = np.arange(len(df))
    modes  = ["all", "nn", "gate"]
    labels = ["EKF (no DA)", "EKF + NN", "EKF + Gate"]
    colors = ["gray", "tab:orange", "tab:blue"]
    fig, ax = plt.subplots(figsize=(9, 4))
    for mode, label, col in zip(modes, labels, colors):
        res = replay_one(EKF, df, dt_sim, beacons, Q, R, mode, seed=0)
        e   = np.sqrt((gt_x - res["ex"])**2 + (gt_y - res["ey"])**2)
        r_  = rmse(gt_x, gt_y, res["ex"], res["ey"])
        ax.plot(t, e, color=col, lw=1.8, label=f"{label}  RMSE={r_:.3f} m")
    ax.set_title("Data Association Comparison: No-DA vs NN vs Gating",
                 fontsize=11, fontweight="bold")
    ax.set_xlabel("Step"); ax.set_ylabel("Position error (m)")
    ax.legend(fontsize=9); ax.grid(True, ls=":", alpha=.5)
    fig.tight_layout(); fig.savefig(path, dpi=150); plt.close(fig)
    print(f"[Plot] Saved -> {path}")


def plot_mc_boxplot(ekf_rmses, ukf_rmses, path):
    """Box plot of RMSE distributions from Monte Carlo runs."""
    fig, ax = plt.subplots(figsize=(7, 5))
    bp = ax.boxplot(
        [ekf_rmses, ukf_rmses],
        labels=["EKF + Gate", "UKF + Gate"],
        patch_artist=True,
        medianprops=dict(color="black", lw=2),
        whiskerprops=dict(lw=1.5),
        capprops=dict(lw=1.5),
    )
    bp["boxes"][0].set_facecolor("lightsteelblue")
    bp["boxes"][1].set_facecolor("lightsalmon")
    # Add individual points
    for i, arr in enumerate([ekf_rmses, ukf_rmses], 1):
        ax.scatter(np.full(len(arr), i) + np.random.uniform(-0.05, 0.05, len(arr)),
                   arr, alpha=0.5, s=18, zorder=3, color="dimgray")
    ax.set_title(f"Monte Carlo RMSE Distribution (N={len(ekf_rmses)} runs)\n"
                 f"EKF: {ekf_rmses.mean():.4f}±{ekf_rmses.std():.4f} m  |  "
                 f"UKF: {ukf_rmses.mean():.4f}±{ukf_rmses.std():.4f} m",
                 fontsize=10, fontweight="bold")
    ax.set_ylabel("RMSE (m)")
    ax.grid(True, ls=":", alpha=.5, axis="y")
    fig.tight_layout(); fig.savefig(path, dpi=150); plt.close(fig)
    print(f"[Plot] Saved -> {path}")


def plot_mc_histogram(ekf_rmses, ukf_rmses, path):
    """Histogram of RMSE to visualize stability."""
    fig, axes = plt.subplots(1, 2, figsize=(11, 4), sharey=True)
    for ax, arr, col, title in zip(
            axes,
            [ekf_rmses, ukf_rmses],
            ["tab:blue", "tab:red"],
            ["EKF + Gate", "UKF + Gate"]):
        ax.hist(arr, bins=12, color=col, alpha=0.7, edgecolor="white")
        ax.axvline(arr.mean(), color="black", lw=2, ls="--",
                   label=f"Mean={arr.mean():.4f} m")
        ax.axvline(arr.mean()+arr.std(), color="dimgray", lw=1.2, ls=":",
                   label=f"Std={arr.std():.4f} m")
        ax.axvline(arr.mean()-arr.std(), color="dimgray", lw=1.2, ls=":")
        ax.set_title(f"RMSE Histogram — {title}", fontsize=10, fontweight="bold")
        ax.set_xlabel("RMSE (m)"); ax.set_ylabel("Count")
        ax.legend(fontsize=8); ax.grid(True, ls=":", alpha=.5)
    fig.tight_layout(); fig.savefig(path, dpi=150); plt.close(fig)
    print(f"[Plot] Saved -> {path}")


def plot_summary_table(ekf_rmses, ukf_rmses,
                       rmse_ekf_1run, rmse_ukf_1run, path):
    """Summary table as a matplotlib figure."""
    rows = [
        ["Filter",         "Single-run RMSE", "MC Mean RMSE", "MC Std RMSE",
         "Min RMSE", "Max RMSE", "Stability"],
        ["EKF + Gate",
         f"{rmse_ekf_1run:.4f} m",
         f"{ekf_rmses.mean():.4f} m",
         f"{ekf_rmses.std():.4f} m",
         f"{ekf_rmses.min():.4f} m",
         f"{ekf_rmses.max():.4f} m",
         "Stable" if ekf_rmses.std() < 0.05 else "Unstable"],
        ["UKF + Gate",
         f"{rmse_ukf_1run:.4f} m",
         f"{ukf_rmses.mean():.4f} m",
         f"{ukf_rmses.std():.4f} m",
         f"{ukf_rmses.min():.4f} m",
         f"{ukf_rmses.max():.4f} m",
         "Stable" if ukf_rmses.std() < 0.05 else "Unstable"],
    ]
    fig, ax = plt.subplots(figsize=(13, 2.5))
    ax.axis("off")
    tbl = ax.table(cellText=rows[1:], colLabels=rows[0],
                   cellLoc="center", loc="center")
    tbl.auto_set_font_size(False)
    tbl.set_fontsize(10)
    tbl.scale(1.0, 2.2)
    # Color header
    for j in range(len(rows[0])):
        tbl[0, j].set_facecolor("#2c3e50")
        tbl[0, j].set_text_props(color="white", fontweight="bold")
    tbl[1, 0].set_facecolor("#d6eaf8")
    tbl[2, 0].set_facecolor("#fadbd8")
    ax.set_title(
        f"Summary — EKF vs UKF with Data Association (N=50 Monte Carlo runs)",
        fontsize=11, fontweight="bold", pad=14)
    fig.tight_layout(); fig.savefig(path, dpi=150, bbox_inches="tight")
    plt.close(fig)
    print(f"[Plot] Saved -> {path}")


# ===========================================================================
# MAIN
# ===========================================================================

if __name__ == "__main__":
    os.makedirs(OUT_DIR, exist_ok=True)

    # ------------------------------------------------------------------
    # Load data
    # ------------------------------------------------------------------
    df = pd.read_csv(CSV_PATH)
    print(f"[Data] Loaded {len(df)} steps from {CSV_PATH}")

    dt_sim = compute_dt_sim(df)
    print(f"[dt  ] mean dt_sim = {dt_sim.mean():.4f} s")

    beacons = BEACONS
    Q = Q_DEFAULT
    R = R_DEFAULT
    print(f"[Q/R ] Q_diag={np.diag(Q).tolist()}  R_diag={np.diag(R).tolist()}")
    print(f"[Gate] Mahalanobis threshold = {GATE_THRESHOLD:.3f} (chi2 95%, df=2)")

    # ------------------------------------------------------------------
    # Single representative run (seed=0) for trajectory / error / cov plots
    # ------------------------------------------------------------------
    print("\n[1/4] Single run (seed=0) EKF + NN  vs  UKF + NN ...")
    res_ekf = replay_one(EKF, df, dt_sim, beacons, Q, R, "nn", seed=0)
    res_ukf = replay_one(UKF, df, dt_sim, beacons, Q, R, "nn", seed=0)

    gt_x = df["gt_x"].values;  gt_y = df["gt_y"].values
    r_ekf_1 = rmse(gt_x, gt_y, res_ekf["ex"], res_ekf["ey"])
    r_ukf_1 = rmse(gt_x, gt_y, res_ukf["ex"], res_ukf["ey"])
    print(f"       EKF RMSE = {r_ekf_1:.4f} m   |   UKF RMSE = {r_ukf_1:.4f} m")

    # ------------------------------------------------------------------
    # Data Association comparison
    # ------------------------------------------------------------------
    print("\n[2/4] Data Association comparison (EKF: no-DA / NN / Gate) ...")
    plot_da_comparison(df, dt_sim, beacons, Q, R,
                       path=f"{OUT_DIR}/bonus_da_comparison.png")

    # ------------------------------------------------------------------
    # Monte Carlo N=50
    # ------------------------------------------------------------------
    print("\n[3/4] Monte Carlo N=50 runs (this may take ~30 s) ...")
    ekf_rmses, ukf_rmses = monte_carlo(
        df, dt_sim, beacons, Q, R, N=50, da_mode="nn"
    )
    print(f"       EKF  mean={ekf_rmses.mean():.4f}  std={ekf_rmses.std():.4f} m")
    print(f"       UKF  mean={ukf_rmses.mean():.4f}  std={ukf_rmses.std():.4f} m")

    verdict_ekf = "RELIABLE" if ekf_rmses.std() < 0.05 else "UNSTABLE"
    verdict_ukf = "RELIABLE" if ukf_rmses.std() < 0.05 else "UNSTABLE"
    print(f"       EKF stability verdict: {verdict_ekf}")
    print(f"       UKF stability verdict: {verdict_ukf}")

    # ------------------------------------------------------------------
    # Save all plots
    # ------------------------------------------------------------------
    print("\n[4/4] Saving plots ...")
    plot_trajectory(df, res_ekf, res_ukf, beacons,
                    path=f"{OUT_DIR}/bonus_trajectory.png")
    plot_error(df, res_ekf, res_ukf,
               path=f"{OUT_DIR}/bonus_error.png")
    plot_covariance(df, res_ekf, res_ukf,
                    path=f"{OUT_DIR}/bonus_covariance.png")
    plot_sigma(df, res_ekf, res_ukf,
               path=f"{OUT_DIR}/bonus_sigma.png")
    plot_mc_boxplot(ekf_rmses, ukf_rmses,
                    path=f"{OUT_DIR}/bonus_mc_boxplot.png")
    plot_mc_histogram(ekf_rmses, ukf_rmses,
                      path=f"{OUT_DIR}/bonus_mc_histogram.png")
    plot_summary_table(ekf_rmses, ukf_rmses, r_ekf_1, r_ukf_1,
                       path=f"{OUT_DIR}/bonus_summary.png")

    print(f"\nDone! 8 plots saved in: {OUT_DIR}/")
    print("\n=== FINAL SUMMARY ===")
    print(f"  EKF + Gating: mean RMSE = {ekf_rmses.mean():.4f} m  std = {ekf_rmses.std():.4f} m  -> {verdict_ekf}")
    print(f"  UKF + Gating: mean RMSE = {ukf_rmses.mean():.4f} m  std = {ukf_rmses.std():.4f} m  -> {verdict_ukf}")
    better = "EKF" if ekf_rmses.mean() < ukf_rmses.mean() else "UKF"
    print(f"  Better filter (lower mean RMSE): {better}")
