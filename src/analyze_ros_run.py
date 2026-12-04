"""
analyze_ros_run.py - Score a recorded Gazebo run against ground truth (Session 10).

Usage:  python src/analyze_ros_run.py experiments/results/session10_run1.csv [--raw]

Reads the CSV written by the ROS 2 gt_recorder node, corrects the ground truth for
the offset between Gazebo's model point and the robot's turning centre (from
calibrate_gt_offset.py; skip with --raw), moves it into the robot's start frame,
trims the idle start, and scores /odom and the EKF with the Sessions 4-6 metrics.
Session 11: if the run has scan matching columns (scan_t, scan_x, ...), /scan_odom is
scored too, at its own scan times, against the ground truth interpolated to those times.
Session 12: if the run has fused EKF columns (fused_x, ...), /ekf_fused/odom is scored too.
Session 13: robot_localization columns (rl_x, ..., rlf_x, ...) are scored the same way.
Session 14: if the run has a fault_active column, the fault window is shaded in the plot and
each method also gets pos_rmse_fault_m (position RMSE inside the window only). /odom is then
labelled "Gazebo, no faults": faults are injected into the twist the estimators read, while
the /odom pose recorded here is Gazebo's own, unaffected one.
"""
import json
import sys
from pathlib import Path

import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from metrics import summary, errors_over_time

ROOT = Path(__file__).resolve().parents[1]
OFFSET_FILE = ROOT / "experiments" / "configs" / "gt_offset.json"
MOVE_THRESHOLD = 0.005     # m: the robot counts as "moving" once it is 5 mm from the start
LEAD_IN = 1.0              # s: keep this much time before the first movement


def load_offset():
    if OFFSET_FILE.exists():
        o = json.loads(OFFSET_FILE.read_text())
        return o["bx"], o["by"]
    return 0.0, 0.0


def to_start_frame(x, y, th):
    """Express a path relative to its first pose, so it starts at (0, 0) facing 0."""
    x0, y0, th0 = x[0], y[0], th[0]
    c, s = np.cos(-th0), np.sin(-th0)
    dx, dy = x - x0, y - y0
    return c * dx - s * dy, s * dx + c * dy, np.arctan2(np.sin(th - th0), np.cos(th - th0))


def gt_at(times, gt):
    """Ground truth interpolated to the given times (heading unwrapped first)."""
    th = np.unwrap(gt.theta.to_numpy())
    th_i = np.interp(times, gt.t, th)
    return pd.DataFrame({"t": times, "x": np.interp(times, gt.t, gt.x),
                         "y": np.interp(times, gt.t, gt.y),
                         "theta": np.arctan2(np.sin(th_i), np.cos(th_i))})


def scan_estimate(d, gt):
    """/scan_odom at its own scan times (one row per scan) and the matching ground truth."""
    if "scan_t" not in d.columns:
        return None, None
    s = d[np.isfinite(d.scan_t)].drop_duplicates("scan_t")
    s = s[(s.scan_t >= gt.t.iloc[0]) & (s.scan_t <= gt.t.iloc[-1])]
    if len(s) < 2:
        return None, None
    est = pd.DataFrame({"t": s.scan_t.to_numpy(), "x": s.scan_x.to_numpy(),
                        "y": s.scan_y.to_numpy(), "theta": s.scan_theta.to_numpy()})
    return est, gt_at(est.t.to_numpy(), gt)


def main(csv_path, raw=False):
    csv_path = Path(csv_path)
    d = pd.read_csv(csv_path)

    # 1. Correct the ground truth to the turning centre: p_centre = p_model - R(theta) b
    bx, by = (0.0, 0.0) if raw else load_offset()
    th = d.gt_theta.to_numpy()
    x = d.gt_x.to_numpy() - (np.cos(th) * bx - np.sin(th) * by)
    y = d.gt_y.to_numpy() - (np.sin(th) * bx + np.cos(th) * by)

    # 2. Ground truth in the start frame
    gx, gy, gth = to_start_frame(x, y, th)
    d["gx"], d["gy"], d["gth"] = gx, gy, gth

    # 3. Trim the idle start
    moving = (np.hypot(gx, gy) > MOVE_THRESHOLD) | (np.abs(gth) > np.radians(1))
    if moving.any():
        t_first = d.t[np.argmax(moving)]
        d = d[d.t >= t_first - LEAD_IN].reset_index(drop=True)

    gt = pd.DataFrame({"t": d.t, "x": d.gx, "y": d.gy, "theta": d.gth})
    estimates = {
        "/odom (wheels)": pd.DataFrame({"t": d.t, "x": d.odom_x, "y": d.odom_y, "theta": d.odom_theta}),
        "EKF (wheels + gyro)": pd.DataFrame({"t": d.t, "x": d.ekf_x, "y": d.ekf_y, "theta": d.ekf_theta}),
    }

    # 4. Score
    duration = d.t.iloc[-1] - d.t.iloc[0]
    distance = np.sum(np.hypot(np.diff(gt.x), np.diff(gt.y)))
    tag = "raw" if raw else "corrected"
    print(f"Run: {csv_path.name} | {len(d)} rows | {duration:.1f} s sim time | "
          f"{distance:.2f} m driven | GT offset {tag}: bx={bx*100:.2f} cm, by={by*100:.2f} cm")
    references = {name: gt for name in estimates}          # 50 Hz rows use the row-by-row truth
    scan_est, scan_gt = scan_estimate(d, gt)
    if scan_est is not None:
        name = "Scan matching (LiDAR)"
        estimates[name], references[name] = scan_est, scan_gt
        print(f"Scan matching: {len(scan_est)} scans scored at their own times")
    extra = {"fused": "EKF fused (wheels + gyro + LiDAR)",
             "rl": "robot_localization (wheels + gyro)",
             "rlf": "robot_localization fused (wheels + gyro + LiDAR)"}
    for prefix, name in extra.items():
        col = f"{prefix}_x"
        if col in d.columns and np.isfinite(d[col]).any():
            m = np.isfinite(d[col]).to_numpy()
            estimates[name] = pd.DataFrame({"t": d.t[m], "x": d[col][m], "y": d[f"{prefix}_y"][m],
                                            "theta": d[f"{prefix}_theta"][m]})
            references[name] = gt[m]
    has_faults = "fault_active" in d.columns and d.fault_active.max() > 0
    if has_faults:
        estimates = {("/odom (Gazebo, no faults)" if k == "/odom (wheels)" else k): v
                     for k, v in estimates.items()}
        references = {("/odom (Gazebo, no faults)" if k == "/odom (wheels)" else k): v
                      for k, v in references.items()}
        on = d.fault_active.to_numpy() > 0
        t_on, t_off = d.t[on].iloc[0], d.t[on].iloc[-1]
        print(f"Fault window: {t_on - d.t.iloc[0]:.1f}-{t_off - d.t.iloc[0]:.1f} s (sim, from scoring start)")
    rows = []
    for name, est in estimates.items():
        row = {"method": name, **summary(est, references[name])}
        if has_faults:
            e = errors_over_time(est, references[name])
            inside = (e.t >= t_on) & (e.t <= t_off)
            row["pos_rmse_fault_m"] = float(np.sqrt(np.mean(e.pos_err[inside] ** 2)))
        rows.append(row)
    table = pd.DataFrame(rows)
    print(table.round(4).to_string(index=False))
    suffix = "_raw" if raw else ""
    out_csv = csv_path.with_name(csv_path.stem + f"_summary{suffix}.csv")
    table.to_csv(out_csv, index=False)
    print(f"Saved {out_csv}")

    # 5. Plot paths and error over time
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12, 5))
    ax1.plot(gt.x, gt.y, "k-", lw=2.5, label="Ground truth (Gazebo)")
    for name, est in estimates.items():
        ax1.plot(est.x, est.y, "--", lw=1.5, label=name)
        e = errors_over_time(est, references[name])
        ax2.plot(e.t - gt.t.iloc[0], e.pos_err * 100, label=name)
    ax1.set_xlabel("x (m)"); ax1.set_ylabel("y (m)"); ax1.set_title(f"Paths (start frame, GT {tag})")
    ax1.axis("equal"); ax1.grid(True); ax1.legend()
    if has_faults:
        ax2.axvspan(t_on - gt.t.iloc[0], t_off - gt.t.iloc[0], color="red", alpha=0.1, label="fault window")
    ax2.set_xlabel("time (s, sim)"); ax2.set_ylabel("position error (cm)")
    ax2.set_title("Position error vs ground truth"); ax2.grid(True); ax2.legend()
    fig.tight_layout()
    out_png = ROOT / "evidence" / "screenshots" / f"{csv_path.stem}{suffix}.png"
    fig.savefig(out_png, dpi=150)
    print(f"Saved {out_png}")


if __name__ == "__main__":
    args = [a for a in sys.argv[1:] if a != "--raw"]
    if len(args) != 1:
        sys.exit("Usage: python src/analyze_ros_run.py <run.csv> [--raw]")
    main(args[0], raw="--raw" in sys.argv)