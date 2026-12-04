"""
summarize_runs.py - Averages repeated runs into one table and one chart (Session 16).

Usage:  python src/summarize_runs.py session16

Finds experiments/results/<prefix>_<scenario>_r<N>.csv, scores any run that has not been
scored yet (analyze_ros_run.py), then combines the per-run results:
  - <prefix>_aggregate.csv   mean and standard deviation over the repeats, for every
                             scenario x estimator x measure
  - <prefix>_detection.csv   for the fault-aware EKFs: in how many runs each fault was
                             detected, mean delay, and false alarms
  - evidence/screenshots/<prefix>_summary.png   bar chart (mean +- std)
Session 17: any scenario name is accepted (combined faults, the wall drive); a scenario can
expect several flags; runs without a fault window (wall) count a flag as detected if it
appears at all.
"""
import contextlib
import io
import re
import sys
from pathlib import Path

import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

import analyze_ros_run

ROOT = Path(__file__).resolve().parents[1]
RESULTS = ROOT / "experiments" / "results"
KNOWN_ORDER = ["clean", "wheel_slip", "gyro_bias", "scan_dropout", "outliers",
               "gyro_outliers", "gyro_dropout", "slip_dropout", "clean_reverse_wall"]
# What each scenario should make the fault-aware EKFs report
EXPECTED = {"wheel_slip": ["wheel slip"], "gyro_bias": ["gyro bias"],
            "scan_dropout": ["scan missing"], "outliers": ["gyro outlier"],
            "gyro_outliers": ["gyro bias", "gyro outlier"],
            "gyro_dropout": ["gyro bias", "scan missing"],
            "slip_dropout": ["scan missing", "wheel slip"],
            "clean_reverse_wall": ["wheel slip"]}
SHORT = {
    "/odom (wheels)": "/odom", "/odom (Gazebo, no faults)": "/odom",
    "EKF (wheels + gyro)": "EKF",
    "robot_localization (wheels + gyro)": "RL",
    "Fault-aware EKF (wheels + gyro)": "FA EKF",
    "Scan matching (LiDAR)": "Scan",
    "EKF fused (wheels + gyro + LiDAR)": "EKF fused",
    "robot_localization fused (wheels + gyro + LiDAR)": "RL fused",
    "Fault-aware EKF fused (wheels + gyro + LiDAR)": "FA fused",
}
ORDER = ["EKF", "RL", "FA EKF", "Scan", "EKF fused", "RL fused", "FA fused"]
MEASURES = ["final_pos_err_m", "pos_rmse_m", "head_rmse_deg", "pos_rmse_fault_m"]


def find_runs(prefix):
    pat = re.compile(rf"^{re.escape(prefix)}_(?P<scenario>.+)_r(?P<rep>\d+)\.csv$")
    runs = []
    for f in sorted(RESULTS.glob(f"{prefix}_*_r*.csv")):
        m = pat.match(f.name)
        if m:
            runs.append((m["scenario"], int(m["rep"]), f))
    return runs


def score(csv):
    """Run analyze_ros_run on one CSV unless its summary already exists (output hidden)."""
    summary = csv.with_name(csv.stem + "_summary.csv")
    if not summary.exists():
        with contextlib.redirect_stdout(io.StringIO()):
            analyze_ros_run.main(csv)
    detection = csv.with_name(csv.stem + "_detection.csv")
    return pd.read_csv(summary), (pd.read_csv(detection) if detection.exists() else None)


def main(prefix):
    runs = find_runs(prefix)
    if not runs:
        sys.exit(f"No runs called {prefix}_<scenario>_r<N>.csv in {RESULTS}")
    global SCENARIOS
    found = {r[0] for r in runs}
    SCENARIOS = [s for s in KNOWN_ORDER if s in found] + sorted(found - set(KNOWN_ORDER))
    per_run, det_rows = [], []
    for scenario, rep, csv in runs:
        summ, det = score(csv)
        summ["method"] = summ["method"].map(SHORT).fillna(summ["method"])
        summ["scenario"], summ["rep"] = scenario, rep
        per_run.append(summ)
        windowed = det is not None and "delay_s" in det.columns
        for est in ("Fault-aware EKF", "Fault-aware EKF fused"):
            d = det[det.estimator == est] if det is not None else pd.DataFrame()
            for exp in EXPECTED.get(scenario, [None]):
                row = {"scenario": scenario, "rep": rep, "estimator": est, "flag": exp or "none"}
                hit = d[d.flag == exp] if exp and len(d) else pd.DataFrame()
                if windowed:
                    row["detected"] = bool(len(hit)) and pd.notna(hit.delay_s.iloc[0])
                    row["delay_s"] = hit.delay_s.iloc[0] if row["detected"] else np.nan
                else:                       # no fault window (clean, wall): reported at all?
                    row["detected"] = bool(len(hit))
                    row["delay_s"] = np.nan
                # false alarm: anything reported in a clean run, or before the fault started
                if scenario == "clean":
                    row["false_alarm_s"] = d.flagged_s.sum() if len(d) else 0.0
                elif windowed:
                    row["false_alarm_s"] = d.false_alarm_s.sum() if len(d) else 0.0
                else:
                    row["false_alarm_s"] = np.nan
                det_rows.append(row)
    allruns = pd.concat(per_run, ignore_index=True)
    n_rep = allruns.groupby("scenario").rep.nunique()
    print(f"Runs found: {len(runs)} | repeats per scenario: "
          + ", ".join(f"{s} {n_rep.get(s, 0)}" for s in SCENARIOS))

    # 1. Mean and standard deviation over the repeats
    measures = [m for m in MEASURES if m in allruns.columns]
    agg = (allruns.groupby(["scenario", "method"])[measures]
           .agg(["mean", "std", "count"]).reset_index())
    agg.columns = ["_".join(c).strip("_") for c in agg.columns]
    out = RESULTS / f"{prefix}_aggregate.csv"
    agg.to_csv(out, index=False)

    def table(measure, scale, unit):
        print(f"\n{measure} ({unit}), mean +- std over repeats:")
        rows = []
        for s in SCENARIOS:
            r = {"scenario": s}
            for m in ORDER:
                sel = agg[(agg.scenario == s) & (agg.method == m)]
                if len(sel):
                    mu, sd = sel[f"{measure}_mean"].iloc[0] * scale, sel[f"{measure}_std"].iloc[0] * scale
                    r[m] = f"{mu:.2f} +- {0 if np.isnan(sd) else sd:.2f}"
            rows.append(r)
        print(pd.DataFrame(rows).to_string(index=False))

    table("final_pos_err_m", 100, "cm")
    table("pos_rmse_m", 100, "cm")
    table("head_rmse_deg", 1, "deg")
    print(f"\nSaved {out}")

    # 2. Detection
    det = pd.DataFrame(det_rows)
    dsum = (det.groupby(["scenario", "estimator", "flag"])
            .agg(runs=("rep", "count"), detected=("detected", "sum"),
                 delay_mean_s=("delay_s", "mean"), delay_std_s=("delay_s", "std"),
                 false_alarm_total_s=("false_alarm_s", lambda x: x.sum(min_count=1)))
            .reset_index())
    dsum["scenario"] = pd.Categorical(dsum.scenario, SCENARIOS)
    dsum = dsum.sort_values(["scenario", "estimator", "flag"])
    out = RESULTS / f"{prefix}_detection.csv"
    dsum.to_csv(out, index=False)
    print("\nFault detection (expected flag per scenario; clean: anything reported is a false alarm):")
    print(dsum.round(2).to_string(index=False))
    print(f"Saved {out}")

    # 3. Bar chart: position RMSE, mean +- std, log scale
    fig, ax = plt.subplots(figsize=(max(12, 2.4 * len(SCENARIOS)), 5))
    methods = [m for m in ORDER if m in set(agg.method)]
    width = 0.8 / len(methods)
    x = np.arange(len(SCENARIOS))
    for i, m in enumerate(methods):
        mu, sd = [], []
        for s in SCENARIOS:
            sel = agg[(agg.scenario == s) & (agg.method == m)]
            mu.append(sel.pos_rmse_m_mean.iloc[0] * 100 if len(sel) else np.nan)
            sd.append(sel.pos_rmse_m_std.iloc[0] * 100 if len(sel) else 0)
        ax.bar(x + (i - (len(methods) - 1) / 2) * width, mu, width, yerr=np.nan_to_num(sd),
               capsize=2, label=m)
    ax.set_xticks(x, [s.replace("_", "\n", 1) if len(s) > 12 else s for s in SCENARIOS])
    ax.set_yscale("log")
    ax.set_ylabel("position RMSE (cm, log scale)")
    ax.set_title(f"{prefix}: position RMSE per scenario (mean +- std over repeats)")
    ax.grid(True, axis="y", which="both", alpha=0.3)
    ax.legend(ncol=4, fontsize=8)
    fig.tight_layout()
    png = ROOT / "evidence" / "screenshots" / f"{prefix}_summary.png"
    fig.savefig(png, dpi=150)
    print(f"Saved {png}")


if __name__ == "__main__":
    if len(sys.argv) != 2:
        sys.exit("Usage: python src/summarize_runs.py <prefix, e.g. session16>")
    main(sys.argv[1])
