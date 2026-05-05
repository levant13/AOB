"""
qr_three_cases.py

Offline EKF localization experiment for a differential-drive robot.

Lab model used here:
  state       x = [x, y, theta]^T
  control     u = [v, omega]^T
  measurement z = [range, bearing]^T

The script reads one logged CoppeliaSim trajectory from Lab2/log_ekf.csv and
replays EKF three times with identical:
  - ground-truth trajectory,
  - odometry controls,
  - initial condition,
  - generated beacon measurements.

Only the EKF tuning matrices Q and R are changed between the three runs.

Outputs:
  Lab2/plots/qr_three_cases/case_1_q_equal_r_error.png
  Lab2/plots/qr_three_cases/case_2_q_greater_r_error.png
  Lab2/plots/qr_three_cases/case_3_q_less_r_error.png
  Lab2/plots/qr_three_cases/sigma_x_comparison.png
  Lab2/plots/qr_three_cases/sigma_y_comparison.png
  Lab2/plots/qr_three_cases/sigma_theta_comparison.png
  Lab2/plots/qr_three_cases/nis_plot.png
  Lab2/plots/qr_three_cases/nees_plot.png
  Lab2/plots/qr_three_cases/summary.csv
  Lab2/plots/qr_three_cases/sigma_summary.csv
  Lab2/plots/qr_three_cases/consistency_summary.csv
  Lab2/plots/qr_three_cases/comparison_table.csv
  Lab2/plots/qr_three_cases/comparison_table.md
"""

from __future__ import annotations

import csv
import math
import os
import sys
from dataclasses import dataclass

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

if __package__ is None or __package__ == "":
    sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from Src.config import BEACONS, R_MEAS
from Src.ekf import compute_nees, compute_nis, wrap_angle


CSV_PATH = "Lab2/log_ekf.csv"
OUT_DIR = "Lab2/plots/qr_three_cases"
MEASUREMENT_SEED = 7
EPS_OMEGA = 1e-6


@dataclass(frozen=True)
class ExperimentCase:
    """One Q/R setting for the EKF comparison."""

    slug: str
    title: str
    title_ru: str
    Q: np.ndarray  # 3x3 process noise covariance in state space [x, y, theta]
    R: np.ndarray  # 2x2 measurement noise covariance [range, bearing]


# Q is 3x3 because process uncertainty is added to state [x, y, theta].
# R is 2x2 because one beacon measurement is z = [range, bearing].
#
# Case 1 is written as "Q = R / balanced" in the report sense: position/range
# and angle/bearing uncertainty scales are comparable. The matrices cannot be
# literally identical because Q and R have different dimensions.

CASES = [
    ExperimentCase(
        slug="case_1_q_equal_r",
        title="Q ~= R / balanced noise",
        title_ru="Случай 1: Q ~= R, сбалансированный шум",
        Q=np.diag([
            0.05**2,
            0.05**2,
            np.deg2rad(3)**2
        ]),
        R=np.diag([
            0.05**2,
            np.deg2rad(3)**2
        ]),
    ),

    ExperimentCase(
        slug="case_2_q_greater_r",
        title="Q > R / trust measurements more",
        title_ru="Случай 2: Q > R, больше доверие измерениям",
        Q=np.diag([
            0.20**2,
            0.20**2,
            np.deg2rad(10)**2
        ]),
        R=np.diag([
            0.02**2,
            np.deg2rad(1)**2
        ]),
    ),

    ExperimentCase(
        slug="case_3_q_less_r",
        title="Q < R / trust motion model more",
        title_ru="Случай 3: Q < R, больше доверие модели движения",
        Q=np.diag([
            0.01**2,
            0.01**2,
            np.deg2rad(0.5)**2
        ]),
        R=np.diag([
            0.40**2,
            np.deg2rad(15)**2
        ]),
    ),
]


def validate_covariances(Q: np.ndarray, R: np.ndarray) -> None:
    """Fail early if EKF covariance dimensions do not match the lab model."""
    if Q.shape != (3, 3):
        raise ValueError(f"Q must be 3x3 for state [x, y, theta], got {Q.shape}")
    if R.shape != (2, 2):
        raise ValueError(f"R must be 2x2 for measurement [range, bearing], got {R.shape}")
    if not np.allclose(Q, Q.T):
        raise ValueError("Q must be symmetric")
    if not np.allclose(R, R.T):
        raise ValueError("R must be symmetric")
    if np.any(np.linalg.eigvalsh(Q) < -1e-12):
        raise ValueError("Q must be positive semi-definite")
    if np.any(np.linalg.eigvalsh(R) < -1e-12):
        raise ValueError("R must be positive semi-definite")


def differential_drive_motion(mu: np.ndarray, v: float, omega: float,
                              dt: float) -> np.ndarray:
    """
    Exact discrete-time differential-drive motion model.

    If omega != 0, the robot follows a circular arc. If omega ~= 0, the model
    is evaluated by the straight-line limit to avoid numerical division by zero.
    """
    x, y, theta = mu

    if abs(omega) > EPS_OMEGA:
        dtheta = omega * dt
        radius = v / omega
        x_new = x + radius * (-math.sin(theta) + math.sin(theta + dtheta))
        y_new = y + radius * (math.cos(theta) - math.cos(theta + dtheta))
        theta_new = theta + dtheta
    else:
        x_new = x + v * dt * math.cos(theta)
        y_new = y + v * dt * math.sin(theta)
        theta_new = theta

    return np.array([x_new, y_new, wrap_angle(theta_new)], dtype=float)


def jacobian_F(mu: np.ndarray, v: float, omega: float, dt: float) -> np.ndarray:
    """
    Motion Jacobian F = df/dx for state x = [x, y, theta].

    The derivatives are taken with respect to the previous state, while the
    control u = [v, omega] is treated as known for this EKF formulation.
    """
    _, _, theta = mu

    if abs(omega) > EPS_OMEGA:
        dtheta = omega * dt
        radius = v / omega
        return np.array([
            [1.0, 0.0, radius * (-math.cos(theta) + math.cos(theta + dtheta))],
            [0.0, 1.0, radius * (-math.sin(theta) + math.sin(theta + dtheta))],
            [0.0, 0.0, 1.0],
        ], dtype=float)

    return np.array([
        [1.0, 0.0, -v * dt * math.sin(theta)],
        [0.0, 1.0, v * dt * math.cos(theta)],
        [0.0, 0.0, 1.0],
    ], dtype=float)


def measurement_model(mu: np.ndarray, beacon: dict) -> np.ndarray:
    """Range-bearing model h(x) for one fixed beacon."""
    x, y, theta = mu
    dx = beacon["x"] - x
    dy = beacon["y"] - y
    rho = math.hypot(dx, dy)
    bearing = wrap_angle(math.atan2(dy, dx) - theta)
    return np.array([rho, bearing], dtype=float)


def jacobian_H(mu: np.ndarray, beacon: dict) -> np.ndarray:
    """Measurement Jacobian H = dh/dx for z = [range, bearing]."""
    x, y, _ = mu
    dx = beacon["x"] - x
    dy = beacon["y"] - y
    q = dx**2 + dy**2

    if q < 1e-12:
        q = 1e-12
    rho = math.sqrt(q)

    return np.array([
        [-dx / rho, -dy / rho, 0.0],
        [dy / q, -dx / q, -1.0],
    ], dtype=float)


class StateSpaceEKF:
    """
    EKF for the lab formulation:
      x = [x, y, theta]
      u = [v, omega]
      z = [range, bearing]
    """

    def __init__(self, x0: float, y0: float, theta0: float,
                 Q: np.ndarray, R: np.ndarray):
        validate_covariances(Q, R)
        self.mu = np.array([x0, y0, theta0], dtype=float)
        self.P = np.diag([0.01, 0.01, 0.01])
        self.Q = Q.astype(float)
        self.R = R.astype(float)

    def predict(self, v: float, omega: float, dt: float) -> None:
        """EKF prediction: propagate mean and covariance through f(x, u)."""
        F = jacobian_F(self.mu, v, omega, dt)
        self.mu = differential_drive_motion(self.mu, v, omega, dt)
        self.P = F @ self.P @ F.T + self.Q
        self.P = (self.P + self.P.T) / 2.0

    def update(self, z: np.ndarray, beacon: dict) -> tuple[np.ndarray, np.ndarray]:
        """EKF correction for one beacon measurement."""
        z_hat = measurement_model(self.mu, beacon)
        H = jacobian_H(self.mu, beacon)

        innovation = z - z_hat
        innovation[1] = wrap_angle(innovation[1])

        S = H @ self.P @ H.T + self.R
        K = self.P @ H.T @ np.linalg.inv(S)

        self.mu = self.mu + K @ innovation
        self.mu[2] = wrap_angle(self.mu[2])

        # Joseph form is numerically safer than P = (I - KH)P.
        I = np.eye(3)
        IKH = I - K @ H
        self.P = IKH @ self.P @ IKH.T + K @ self.R @ K.T
        self.P = (self.P + self.P.T) / 2.0
        return innovation.copy(), S.copy()


def compute_dt_sim(df: pd.DataFrame) -> np.ndarray:
    """
    Estimate per-step dt for offline replay.

    The original log stores the timestamp of each sample. The first sample uses
    the median logged interval; later samples use the measured time difference.
    This avoids using ground truth to reconstruct the replay time step.
    """
    t = df["t"].to_numpy(dtype=float)
    if len(t) < 2:
        return np.full(len(df), 0.025)

    diffs = np.diff(t)
    valid_diffs = diffs[np.isfinite(diffs) & (diffs > 0.0)]
    nominal_dt = float(np.median(valid_diffs)) if len(valid_diffs) else 0.025

    dt = np.empty(len(df), dtype=float)
    dt[0] = nominal_dt
    dt[1:] = diffs
    return np.clip(dt, 0.005, 1.0)


def load_logged_odometry(df: pd.DataFrame) -> dict:
    """
    Load odometry already recorded during the live simulation.

    The controller used the actual simulator time step when logging odometry.
    Since that exact per-step dt was not saved as a separate CSV column, the
    logged odometry is the fairest odometry baseline for the plots.
    """
    return {
        "odom_x": df["odom_x"].values,
        "odom_y": df["odom_y"].values,
        "odom_theta": df["odom_theta"].values,
    }


def generate_measurements(df: pd.DataFrame, seed: int = MEASUREMENT_SEED) -> list:
    """
    Generate a fixed noisy measurement sequence for all experiments.

    The synthetic sensor noise uses the baseline measurement covariance from
    config.R_MEAS. The same generated sequence is replayed for every Q/R case,
    so the only EKF parameters being compared are Q and R.
    """
    rng = np.random.default_rng(seed)
    sigma_range = math.sqrt(R_MEAS[0, 0])
    sigma_bearing = math.sqrt(R_MEAS[1, 1])

    all_measurements = []
    for row in df.itertuples(index=False):
        step_measurements = []
        for beacon in BEACONS:
            z_true = measurement_model(
                np.array([row.gt_x, row.gt_y, row.gt_theta], dtype=float),
                beacon,
            )
            z = np.array([
                z_true[0] + rng.normal(0.0, sigma_range),
                wrap_angle(z_true[1] + rng.normal(0.0, sigma_bearing)),
            ])
            step_measurements.append(z)
        all_measurements.append(step_measurements)
    return all_measurements


def replay_ekf(df: pd.DataFrame, dt_sim: np.ndarray,
               measurements: list, Q: np.ndarray, R: np.ndarray) -> dict:
    """Replay EKF with the same controls and measurements."""
    ekf = StateSpaceEKF(
        x0=float(df["gt_x"].iloc[0]),
        y0=float(df["gt_y"].iloc[0]),
        theta0=float(df["gt_theta"].iloc[0]),
        Q=Q,
        R=R,
    )

    estimate = np.zeros((len(df), 3))
    covariance_diag = np.zeros((len(df), 3))
    covariance_xy = np.zeros(len(df))
    nis_mean = np.full(len(df), np.nan)
    nis_max = np.full(len(df), np.nan)
    nis_count = np.zeros(len(df), dtype=int)
    nees = np.full(len(df), np.nan)
    v_values = df["v"].values
    omega_values = df["omega"].values
    gt_values = df[["gt_x", "gt_y", "gt_theta"]].to_numpy(dtype=float)

    for i in range(len(df)):
        ekf.predict(v_values[i], omega_values[i], dt_sim[i])

        # Known association: measurement j corresponds to beacon j.
        nis_step = []
        for z, beacon in zip(measurements[i], BEACONS):
            # Each beacon update has measurement z = [range, bearing], so NIS has 2 dof.
            innovation, S = ekf.update(z.copy(), beacon)
            nis_step.append(compute_nis(innovation, S))

        estimate[i] = ekf.mu
        covariance_diag[i] = np.diag(ekf.P)
        covariance_xy[i] = ekf.P[0, 1]

        # For one time step with several beacons, keep the mean NIS as in log_ekf.csv.
        nis_arr = np.asarray(nis_step, dtype=float)
        nis_mean[i] = float(np.nanmean(nis_arr))
        nis_max[i] = float(np.nanmax(nis_arr))
        nis_count[i] = int(nis_arr.size)

        # Full-state NEES uses x = [x, y, theta], therefore 3 dof.
        nees[i] = compute_nees(ekf.mu, ekf.P, gt_values[i])

    return {
        "ekf_x": estimate[:, 0],
        "ekf_y": estimate[:, 1],
        "ekf_theta": estimate[:, 2],
        "p_xx": covariance_diag[:, 0],
        "p_yy": covariance_diag[:, 1],
        "p_tt": covariance_diag[:, 2],
        "p_xy": covariance_xy,
        "nis_mean": nis_mean,
        "nis_max": nis_max,
        "nis_count": nis_count,
        "nees": nees,
    }


def diag_text(matrix: np.ndarray) -> str:
    """Compact text representation of a diagonal covariance matrix."""
    return "[" + ", ".join(f"{v:.4g}" for v in np.diag(matrix)) + "]"


def position_error(gt_x: np.ndarray, gt_y: np.ndarray,
                   est_x: np.ndarray, est_y: np.ndarray) -> np.ndarray:
    """Euclidean position error over time."""
    return np.hypot(gt_x - est_x, gt_y - est_y)


def plot_position_error(case: ExperimentCase, df: pd.DataFrame,
                        odom: dict, result: dict, out_path: str) -> dict:
    """Create one required plot: EKF and odometry position error vs time."""
    t = df["t"].values
    gt_x = df["gt_x"].values
    gt_y = df["gt_y"].values

    err_odom = position_error(gt_x, gt_y, odom["odom_x"], odom["odom_y"])
    err_ekf = position_error(gt_x, gt_y, result["ekf_x"], result["ekf_y"])

    rmse_odom = float(np.sqrt(np.mean(err_odom**2)))
    rmse_ekf = float(np.sqrt(np.mean(err_ekf**2)))

    fig, ax = plt.subplots(figsize=(10, 5))
    ax.plot(
        t, err_odom,
        color="tab:orange", linestyle="--", linewidth=1.6,
        label=f"Odometry, RMSE={rmse_odom:.4f} m",
    )
    ax.plot(
        t, err_ekf,
        color="tab:blue", linewidth=1.9,
        label=f"EKF, RMSE={rmse_ekf:.4f} m",
    )

    ax.set_title(
        "Ошибка позиции EKF и одометрии во времени\n"
        f"{case.title_ru} ({case.title})",
        fontsize=12,
        fontweight="bold",
    )
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Position error (m)")
    ax.grid(True, linestyle=":", alpha=0.6)
    ax.legend(loc="upper left")

    fig.tight_layout()
    fig.savefig(out_path, dpi=160)
    plt.close(fig)

    return {
        "case": case.title,
        "Q_diag_state": diag_text(case.Q),
        "R_diag_measurement": diag_text(case.R),
        "ekf_rmse_m": rmse_ekf,
        "odometry_rmse_m": rmse_odom,
        "ekf_max_error_m": float(np.max(err_ekf)),
        "odometry_max_error_m": float(np.max(err_odom)),
    }


def case_short_label(case: ExperimentCase) -> str:
    """Short legend label for plots comparing all Q/R cases."""
    if "equal" in case.slug:
        return "Q ≈ R"
    if "greater" in case.slug:
        return "Q > R"
    return "Q < R"


def sigma_from_variance(variance: np.ndarray) -> np.ndarray:
    """Convert covariance diagonal entries to standard deviation."""
    return np.sqrt(np.maximum(variance, 0.0))


def plot_sigma_comparisons(df: pd.DataFrame,
                           case_results: list[tuple[ExperimentCase, dict]],
                           out_dir: str) -> None:
    """Plot sigma_x, sigma_y, and sigma_theta for all three EKF cases."""
    t = df["t"].values
    specs = [
        {
            "key": "p_xx",
            "filename": "sigma_x_comparison.png",
            "title": "Стандартное отклонение EKF по координате x",
            "ylabel": r"$\sigma_x$ (m)",
            "transform": lambda values: values,
        },
        {
            "key": "p_yy",
            "filename": "sigma_y_comparison.png",
            "title": "Стандартное отклонение EKF по координате y",
            "ylabel": r"$\sigma_y$ (m)",
            "transform": lambda values: values,
        },
        {
            "key": "p_tt",
            "filename": "sigma_theta_comparison.png",
            "title": "Стандартное отклонение EKF по углу ориентации",
            "ylabel": r"$\sigma_\theta$ (deg)",
            "transform": np.rad2deg,
        },
    ]

    for spec in specs:
        fig, ax = plt.subplots(figsize=(10, 5))
        for case, result in case_results:
            sigma = sigma_from_variance(result[spec["key"]])
            sigma = spec["transform"](sigma)
            ax.plot(t, sigma, linewidth=1.8, label=case_short_label(case))

        ax.set_title(spec["title"], fontsize=12, fontweight="bold")
        ax.set_xlabel("Время (с)")
        ax.set_ylabel(spec["ylabel"])
        ax.grid(True, linestyle=":", alpha=0.6)
        ax.legend(loc="upper right")
        fig.tight_layout()
        fig.savefig(os.path.join(out_dir, spec["filename"]), dpi=160)
        plt.close(fig)


def sigma_summary_rows(case_results: list[tuple[ExperimentCase, dict]]) -> list[dict]:
    """Create numerical sigma statistics for the report."""
    rows = []
    for case, result in case_results:
        sigma_x = sigma_from_variance(result["p_xx"])
        sigma_y = sigma_from_variance(result["p_yy"])
        sigma_theta_deg = np.rad2deg(sigma_from_variance(result["p_tt"]))

        rows.append({
            "case": case.title,
            "Q_diag_state": diag_text(case.Q),
            "R_diag_measurement": diag_text(case.R),
            "sigma_x_mean_m": float(np.mean(sigma_x)),
            "sigma_x_max_m": float(np.max(sigma_x)),
            "sigma_y_mean_m": float(np.mean(sigma_y)),
            "sigma_y_max_m": float(np.max(sigma_y)),
            "sigma_theta_mean_deg": float(np.mean(sigma_theta_deg)),
            "sigma_theta_max_deg": float(np.max(sigma_theta_deg)),
        })
    return rows


def validate_metric_series(name: str, t: np.ndarray, values: np.ndarray) -> np.ndarray:
    """Validate one NIS/NEES vector before plotting."""
    arr = np.asarray(values, dtype=float)

    if arr.ndim != 1:
        raise ValueError(f"{name} must be a 1D vector, got shape {arr.shape}")
    if arr.shape[0] != t.shape[0]:
        raise ValueError(
            f"{name} length must match time length: {arr.shape[0]} != {t.shape[0]}"
        )

    finite = np.isfinite(arr)
    if not np.any(finite):
        raise ValueError(f"{name} has no finite values")
    if not np.all(finite):
        print(f"[Warn] {name}: {np.size(arr) - np.count_nonzero(finite)} invalid values")

    if np.nanmin(arr) < -1e-9:
        raise ValueError(f"{name} contains negative values; NIS/NEES must be non-negative")

    return arr


def case_consistency_label(case: ExperimentCase) -> str:
    """Russian legend label matching the three report experiments."""
    if "equal" in case.slug:
        return "Базовый (exp1)"
    if "greater" in case.slug:
        return "Большой Q (exp2)"
    return "Большой R (exp3)"


def case_consistency_color(case: ExperimentCase) -> str:
    """Fixed colors required for the NIS/NEES comparison."""
    if "equal" in case.slug:
        return "tab:blue"
    if "greater" in case.slug:
        return "tab:orange"
    return "tab:red"


def plot_consistency_comparisons(df: pd.DataFrame,
                                 case_results: list[tuple[ExperimentCase, dict]],
                                 out_dir: str) -> None:
    """Plot NIS and NEES comparison for the three Q/R cases."""
    t = df["t"].to_numpy(dtype=float)
    if t.ndim != 1:
        raise ValueError(f"time must be a 1D vector, got shape {t.shape}")
    if not np.all(np.isfinite(t)):
        raise ValueError("time contains NaN or Inf values")

    # 95% chi-square upper bounds:
    # NIS uses z = [range, bearing] -> 2 dof.
    # NEES uses x = [x, y, theta] -> 3 dof.
    nis_upper_95 = 5.991
    nees_upper_95 = 7.815

    plot_specs = [
        {
            "key": "nis_mean",
            "filename": "nis_plot.png",
            "title": "NIS (норма: chi-square, 2 dof)",
            "ylabel": "NIS",
            "threshold": nis_upper_95,
            "threshold_label": r"95% $\chi^2$, 2 dof = 5.99",
        },
        {
            "key": "nees",
            "filename": "nees_plot.png",
            "title": "NEES (норма: chi-square, 3 dof)",
            "ylabel": "NEES",
            "threshold": nees_upper_95,
            "threshold_label": r"95% $\chi^2$, 3 dof = 7.81",
        },
    ]

    for spec in plot_specs:
        fig, ax = plt.subplots(figsize=(10, 5))

        for case, result in case_results:
            values = validate_metric_series(
                f"{case.slug}:{spec['key']}", t, result[spec["key"]]
            )
            mean_value = float(np.nanmean(values))
            ax.plot(
                t,
                values,
                color=case_consistency_color(case),
                linewidth=1.7,
                alpha=0.9,
                label=f"{case_consistency_label(case)}, среднее={mean_value:.2f}",
            )

        ax.axhline(
            spec["threshold"],
            color="black",
            linestyle="--",
            linewidth=1.3,
            label=spec["threshold_label"],
        )
        ax.set_xlabel("Время, с")
        ax.set_ylabel(spec["ylabel"])
        ax.set_title(spec["title"], fontsize=12, fontweight="bold")
        ax.grid(True, linestyle=":", alpha=0.6)
        ax.legend(fontsize=9)

        fig.tight_layout()
        fig.savefig(os.path.join(out_dir, spec["filename"]), dpi=160)
        plt.close(fig)


def consistency_summary_rows(case_results: list[tuple[ExperimentCase, dict]]) -> list[dict]:
    """Save mean NIS/NEES values used in plot legends."""
    rows = []
    for case, result in case_results:
        nis = np.asarray(result["nis_mean"], dtype=float)
        nees = np.asarray(result["nees"], dtype=float)
        rows.append({
            "case": case.title,
            "Q_diag_state": diag_text(case.Q),
            "R_diag_measurement": diag_text(case.R),
            "mean_nis": float(np.nanmean(nis)),
            "max_nis": float(np.nanmax(nis)),
            "mean_nees": float(np.nanmean(nees)),
            "max_nees": float(np.nanmax(nees)),
        })
    return rows


def comparison_experiment_label(case: ExperimentCase) -> str:
    """Short experiment label used in the final report table."""
    if "equal" in case.slug:
        return "exp1: Q ≈ R"
    if "greater" in case.slug:
        return "exp2: Q > R"
    return "exp3: Q < R"


def comparison_table_rows(summary_rows: list[dict],
                          case_results: list[tuple[ExperimentCase, dict]]) -> list[dict]:
    """Merge RMSE, mean NIS, and mean NEES into one comparison table."""
    rows = []
    for summary_row, (case, result) in zip(summary_rows, case_results):
        nis = np.asarray(result["nis_mean"], dtype=float)
        nees = np.asarray(result["nees"], dtype=float)
        rows.append({
            "Experiment": comparison_experiment_label(case),
            "RMSE EKF": f"{summary_row['ekf_rmse_m']:.4f}",
            "RMSE Odom": f"{summary_row['odometry_rmse_m']:.4f}",
            "NIS (mean)": f"{np.nanmean(nis):.4f}",
            "NEES (mean)": f"{np.nanmean(nees):.4f}",
        })
    return rows


def save_markdown_table(rows: list[dict], path: str) -> None:
    """Save comparison rows as a Markdown table for quick report copy/paste."""
    headers = list(rows[0].keys())
    with open(path, "w", newline="") as f:
        f.write("| " + " | ".join(headers) + " |\n")
        f.write("| " + " | ".join(["---"] * len(headers)) + " |\n")
        for row in rows:
            f.write("| " + " | ".join(str(row[h]) for h in headers) + " |\n")


def save_summary(rows: list[dict], path: str) -> None:
    """Save numerical results for later use in the report."""
    with open(path, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)


def main() -> None:
    os.makedirs(OUT_DIR, exist_ok=True)

    df = pd.read_csv(CSV_PATH)
    dt_sim = compute_dt_sim(df)
    odom = load_logged_odometry(df)
    measurements = generate_measurements(df)

    summary = []
    case_results = []
    for case in CASES:
        validate_covariances(case.Q, case.R)
        print(
            f"[Run] {case.title}: "
            f"Q=diag({diag_text(case.Q)}), R=diag({diag_text(case.R)})"
        )

        result = replay_ekf(df, dt_sim, measurements, case.Q, case.R)
        case_results.append((case, result))
        out_path = os.path.join(OUT_DIR, f"{case.slug}_error.png")
        row = plot_position_error(case, df, odom, result, out_path)
        summary.append(row)

        print(f"      saved: {out_path}")
        print(
            f"      EKF RMSE={row['ekf_rmse_m']:.4f} m, "
            f"Odometry RMSE={row['odometry_rmse_m']:.4f} m"
        )

    summary_path = os.path.join(OUT_DIR, "summary.csv")
    save_summary(summary, summary_path)
    plot_sigma_comparisons(df, case_results, OUT_DIR)
    plot_consistency_comparisons(df, case_results, OUT_DIR)

    sigma_summary_path = os.path.join(OUT_DIR, "sigma_summary.csv")
    save_summary(sigma_summary_rows(case_results), sigma_summary_path)
    consistency_summary_path = os.path.join(OUT_DIR, "consistency_summary.csv")
    save_summary(consistency_summary_rows(case_results), consistency_summary_path)

    comparison_rows = comparison_table_rows(summary, case_results)
    comparison_csv_path = os.path.join(OUT_DIR, "comparison_table.csv")
    comparison_md_path = os.path.join(OUT_DIR, "comparison_table.md")
    save_summary(comparison_rows, comparison_csv_path)
    save_markdown_table(comparison_rows, comparison_md_path)

    print(f"\nDone. Summary saved to: {summary_path}")
    print(f"Sigma summary saved to: {sigma_summary_path}")
    print(f"Consistency summary saved to: {consistency_summary_path}")
    print(f"Comparison table saved to: {comparison_csv_path}")
    print(f"Markdown table saved to: {comparison_md_path}")


if __name__ == "__main__":
    main()
