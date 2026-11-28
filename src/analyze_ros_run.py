"""
analyze_ros_run.py - Score a recorded Gazebo run against ground truth (Session 10).

Usage:  python src/analyze_ros_run.py experiments/results/session10_run1.csv

Reads the CSV written by the ROS 2 gt_recorder node, moves the ground truth into the
robot's start frame (the frame /odom and the EKF use), trims the idle start, and
scores /odom and the EKF with the same metrics as Sessions 4-6.
"""
import sys
from pathlib import Path

import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from metrics import summary, errors_over_time

ROOT = Path(__file__).resolve().parents[1]
MOVE_THRESHOLD = 0.005     # m: the robot counts as "moving" once it is 5 mm from the start
LEAD_IN = 1.0              # s: keep this much time before the first movement


def to_start_frame(x, y, th):
    """Express a path relative to its first pose, so it starts at (0, 0) facing 0."""
    x0, y0, th0 = x[0], y[0], th[0]
    c, s = np.cos(-th0), np.sin(-th0)
    dx, dy = x - x0, y - y0
    return c * dx - s * dy, s * dx + c * dy, np.arctan2(np.sin(th - th0), np.cos(th - th0))


def main(csv_path):
    csv_path = Path(csv_path)
    d = pd.read_csv(csv_path)

    # 1. Ground truth in the start frame
    gx, gy, gth = to_start_frame(d.gt_x.to_numpy(), d.gt_y.to_numpy(), d.gt_theta.to_numpy())
    d["gx"], d["gy"], d["gth"] = gx, gy, gth

    # 2. Trim the idle start
    moving = np.hypot(gx, gy) > MOVE_THRESHOLD
    if moving.any():
        t_first = d.t[np.argmax(moving)]
        d = d[d.t >= t_first - LEAD_IN].reset_index(drop=True)

    gt = pd.DataFrame({"t": d.t, "x": d.gx, "y": d.gy, "theta": d.gth})
    estimates = {
        "/odom (wheels)": pd.DataFrame({"t": d.t, "x": d.odom_x, "y": d.odom_y, "theta": d.odom_theta}),
        "EKF (wheels + gyro)": pd.DataFrame({"t": d.t, "x": d.ekf_x, "y": d.ekf_y, "theta": d.ekf_theta}),
    }

    # 3. Score
    duration = d.t.iloc[-1] - d.t.iloc[0]
    distance = np.sum(np.hypot(np.diff(gt.x), np.diff(gt.y)))
    print(f"Run: {csv_path.name} | {len(d)} rows | {duration:.1f} s sim time | {distance:.2f} m driven")
    rows = []
    for name, est in estimates.items():
        rows.append({"method": name, **summary(est, gt)})
    table = pd.DataFrame(rows)
    print(table.round(4).to_string(index=False))
    out_csv = csv_path.with_name(csv_path.stem + "_summary.csv")
    table.to_csv(out_csv, index=False)
    print(f"Saved {out_csv}")

    # 4. Plot paths and error over time
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12, 5))
    ax1.plot(gt.x, gt.y, "k-", lw=2.5, label="Ground truth (Gazebo)")
    for name, est in estimates.items():
        ax1.plot(est.x, est.y, "--", lw=1.5, label=name)
        e = errors_over_time(est, gt)
        ax2.plot(e.t - e.t.iloc[0], e.pos_err * 100, label=name)
    ax1.set_xlabel("x (m)"); ax1.set_ylabel("y (m)"); ax1.set_title("Paths (start frame)")
    ax1.axis("equal"); ax1.grid(True); ax1.legend()
    ax2.set_xlabel("time (s, sim)"); ax2.set_ylabel("position error (cm)")
    ax2.set_title("Position error vs ground truth"); ax2.grid(True); ax2.legend()
    fig.tight_layout()
    out_png = ROOT / "evidence" / "screenshots" / f"{csv_path.stem}.png"
    fig.savefig(out_png, dpi=150)
    print(f"Saved {out_png}")


if __name__ == "__main__":
    if len(sys.argv) != 2:
        sys.exit("Usage: python src/analyze_ros_run.py <run.csv>")
    main(sys.argv[1])