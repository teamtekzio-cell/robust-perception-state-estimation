"""
make_report_figures.py - Final tables and figures for the report (Session 18).

Usage:  python src/make_report_figures.py

Reads the summaries already saved by summarize_runs.py (Sessions 16-17) and one recorded run,
and writes everything into report/:
  report/tables/table1_final_error.md / .csv     final position error, mean +- std
  report/tables/table2_heading.md / .csv         heading RMSE, mean +- std
  report/tables/table3_detection.md / .csv       detection rate, delay, false alarms
  report/tables/headline.md                      the key numbers in a few lines
  report/figures/fig1_final_error.png            without / with LiDAR, all scenarios
  report/figures/fig2_heading_fused.png          heading of the three LiDAR filters
  report/figures/fig3_detection_delay.png        detection delay per fault type
  report/figures/fig4_gyro_bias_timeline.png     one gyro-bias run over time

Which runs are used for each scenario (the latest version of the system for that case):
  Session 16 (weave, 3 repeats): clean, wheel_slip, gyro_bias, outliers
  Session 17 (weave, 3 repeats): scan_dropout (after the wheel-slip reset), gyro_outliers,
                                 slip_dropout
  Session 17g (3 repeats): gyro_dropout (scan-matcher guess from the fault-aware EKF)
"""
import json
from pathlib import Path

import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parents[1]
RESULTS = ROOT / "experiments" / "results"
OUT_T = ROOT / "report" / "tables"
OUT_F = ROOT / "report" / "figures"

# scenario -> (summary prefix, label in the report)
SOURCES = {
    "clean": ("session16", "No fault"),
    "wheel_slip": ("session16", "Wheel slip"),
    "gyro_bias": ("session16", "Gyro bias"),
    "scan_dropout": ("session17", "LiDAR dropout"),
    "outliers": ("session16", "Outliers"),
    "gyro_outliers": ("session17", "Gyro bias + outliers"),
    "gyro_dropout": ("session17g", "Gyro bias + LiDAR dropout"),
    "slip_dropout": ("session17", "Wheel slip + LiDAR dropout"),
}
# shorter labels for the figure axes
AXIS = {"clean": "No fault", "wheel_slip": "Wheel\nslip", "gyro_bias": "Gyro\nbias",
        "scan_dropout": "LiDAR\ndropout", "outliers": "Outliers", "gyro_outliers": "Gyro bias\n+ outliers",
        "gyro_dropout": "Gyro bias\n+ LiDAR gap", "slip_dropout": "Wheel slip\n+ LiDAR gap"}
NO_LIDAR = ["EKF", "RL", "FA EKF"]
WITH_LIDAR = ["EKF fused", "RL fused", "FA fused"]
NAMES = {"EKF": "EKF", "RL": "robot_localization", "FA EKF": "Fault-aware EKF",
         "EKF fused": "EKF fused", "RL fused": "robot_localization fused",
         "FA fused": "Fault-aware EKF fused"}
# Flags the fault-aware EKFs should raise, and which filter can observe them
EXPECTED = {
    "wheel_slip": [("wheel slip", "fused")],
    "gyro_bias": [("gyro bias", "both")],
    "scan_dropout": [("scan missing", "fused")],
    "outliers": [("gyro outlier", "both")],
    "gyro_outliers": [("gyro bias", "both"), ("gyro outlier", "both")],
    "gyro_dropout": [("gyro bias", "both"), ("scan missing", "fused")],
    "slip_dropout": [("scan missing", "fused")],
}
FILTERS = {"Fault-aware EKF": "plain", "Fault-aware EKF fused": "fused"}


def load(prefix, kind):
    f = RESULTS / f"{prefix}_{kind}.csv"
    if not f.exists():
        raise SystemExit(f"Missing {f} - run summarize_runs.py {prefix} first")
    return pd.read_csv(f)


def cell(agg, scenario, method, measure, scale):
    r = agg[(agg.scenario == scenario) & (agg.method == method)]
    if not len(r):
        return np.nan, np.nan
    return r[f"{measure}_mean"].iloc[0] * scale, r[f"{measure}_std"].iloc[0] * scale


def build_table(measure, scale):
    rows, nums = [], {}
    for scen, (prefix, label) in SOURCES.items():
        agg = load(prefix, "aggregate")
        row = {"Scenario": label, "Runs": prefix}
        for m in NO_LIDAR + WITH_LIDAR:
            mu, sd = cell(agg, scen, m, measure, scale)
            nums[(scen, m)] = (mu, sd)
            row[m] = "-" if np.isnan(mu) else f"{mu:.2f} ± {0 if np.isnan(sd) else sd:.2f}"
        rows.append(row)
    return pd.DataFrame(rows), nums


def detection_table():
    rows = []
    for scen, (prefix, label) in SOURCES.items():
        if scen not in EXPECTED:
            continue
        det = load(prefix, "detection")
        det = det[det.scenario == scen]
        for flag, who in EXPECTED[scen]:
            for est, kind in FILTERS.items():
                if who == "fused" and kind == "plain":
                    continue
                d = det[det.estimator == est]
                if "flag" in d.columns:            # Session 17 summaries: one row per flag
                    d = d[d.flag == flag]
                if not len(d):
                    continue
                r = d.iloc[0]
                rows.append({"Scenario": label, "Fault reported": flag, "Filter": est,
                             "Detected": f"{int(r.detected)}/{int(r.runs)}",
                             "detected": int(r.detected), "runs": int(r.runs),
                             "Delay (s)": "-" if pd.isna(r.delay_mean_s) else
                             f"{r.delay_mean_s:.2f} ± {0 if pd.isna(r.delay_std_s) else r.delay_std_s:.2f}",
                             "delay": r.delay_mean_s, "delay_sd": r.delay_std_s,
                             "False alarms (s)": f"{r.false_alarm_total_s:.1f}",
                             "false_alarm": r.false_alarm_total_s})
    # false alarms in the clean runs (all flags count)
    det = load("session16", "detection")
    for est in FILTERS:
        d = det[(det.scenario == "clean") & (det.estimator == est)]
        if len(d):
            rows.append({"Scenario": "No fault", "Fault reported": "(anything)", "Filter": est,
                         "Detected": "-", "detected": 0, "runs": int(d.runs.iloc[0]),
                         "Delay (s)": "-", "delay": np.nan, "delay_sd": np.nan,
                         "False alarms (s)": f"{d.false_alarm_total_s.iloc[0]:.1f}",
                         "false_alarm": d.false_alarm_total_s.iloc[0]})
    return pd.DataFrame(rows)


def save_table(df, name, cols):
    df[cols].to_csv(OUT_T / f"{name}.csv", index=False)
    try:
        md = df[cols].to_markdown(index=False)
    except ImportError:                     # 'tabulate' not installed: plain text instead
        md = df[cols].to_string(index=False)
    (OUT_T / f"{name}.md").write_text(md)
    print(f"\n{name}:")
    print(df[cols].to_string(index=False))


def fig_final_error(nums):
    scen = list(SOURCES)
    labels = [AXIS[s] for s in scen]
    fig, axes = plt.subplots(1, 2, figsize=(15, 5.2), sharey=True)
    for ax, group, title in ((axes[0], NO_LIDAR, "(a) Wheels + gyro (no LiDAR)"),
                             (axes[1], WITH_LIDAR, "(b) Wheels + gyro + LiDAR")):
        x = np.arange(len(scen))
        w = 0.8 / len(group)
        for i, m in enumerate(group):
            mu = [max(nums[(s, m)][0], 1e-2) for s in scen]
            sd = [0 if np.isnan(nums[(s, m)][1]) else nums[(s, m)][1] for s in scen]
            ax.bar(x + (i - 1) * w, mu, w, yerr=sd, capsize=2, label=NAMES[m])
        ax.set_xticks(x, labels, fontsize=8)
        ax.set_yscale("log")
        ax.set_title(title)
        ax.grid(True, axis="y", which="both", alpha=0.3)
        ax.legend(fontsize=8)
    axes[0].set_ylabel("final position error (cm, log scale)")
    fig.suptitle("Final position error per scenario (mean ± std over 3 runs)")
    fig.tight_layout()
    fig.savefig(OUT_F / "fig1_final_error.png", dpi=150)


def fig_heading(nums_h):
    scen = list(SOURCES)
    labels = [AXIS[s] for s in scen]
    fig, ax = plt.subplots(figsize=(12, 4.8))
    x = np.arange(len(scen))
    w = 0.8 / 3
    for i, m in enumerate(WITH_LIDAR):
        mu = [nums_h[(s, m)][0] for s in scen]
        sd = [0 if np.isnan(nums_h[(s, m)][1]) else nums_h[(s, m)][1] for s in scen]
        ax.bar(x + (i - 1) * w, mu, w, yerr=sd, capsize=2, label=NAMES[m])
    ax.set_xticks(x, labels, fontsize=8)
    ax.set_ylabel("heading RMSE (deg)")
    ax.set_title("Heading error of the three LiDAR filters (mean ± std over 3 runs)")
    ax.grid(True, axis="y", alpha=0.3)
    ax.legend()
    fig.tight_layout()
    fig.savefig(OUT_F / "fig2_heading_fused.png", dpi=150)


def fig_delay(det):
    d = det[det["Fault reported"] != "(anything)"].copy()
    # one bar per fault type: pool the scenarios and filters (delay: mean of the means)
    g = d.groupby("Fault reported").agg(delay=("delay", "mean"), sd=("delay_sd", "max"),
                                        detected=("detected", "sum"), runs=("runs", "sum"))
    g = g[g.delay.notna()]
    order = [k for k in ["gyro outlier", "scan missing", "gyro bias", "wheel slip"] if k in g.index]
    g = g.loc[order]
    fig, ax = plt.subplots(figsize=(8, 4.2))
    bars = ax.bar(g.index, g.delay, yerr=g.sd.fillna(0), capsize=4, color="#4C72B0")
    for b, (_, r) in zip(bars, g.iterrows()):
        ax.text(b.get_x() + b.get_width() / 2, b.get_height() + 0.15,
                f"{int(r.detected)}/{int(r.runs)} detected", ha="center", fontsize=9)
    ax.set_ylabel("delay after the fault starts (s)")
    ax.set_title("Fault detection delay (mean, largest std; all runs and filters pooled)")
    ax.set_ylim(0, max(g.delay + g.sd.fillna(0)) * 1.35)
    ax.grid(True, axis="y", alpha=0.3)
    fig.tight_layout()
    fig.savefig(OUT_F / "fig3_detection_delay.png", dpi=150)


def fig_timeline(run="session16_gyro_bias_r1"):
    """Heading and position error over time for one gyro-bias run: EKF vs fault-aware EKF."""
    f = RESULTS / f"{run}.csv"
    if not f.exists():
        print(f"(skipped fig4: {f.name} not found)")
        return
    d = pd.read_csv(f)
    o = ROOT / "experiments" / "configs" / "gt_offset.json"
    bx, by = (json.loads(o.read_text())[k] for k in ("bx", "by")) if o.exists() else (0.0, 0.0)
    th = d.gt_theta.to_numpy()
    gx = d.gt_x - (np.cos(th) * bx - np.sin(th) * by)
    gy = d.gt_y - (np.sin(th) * bx + np.cos(th) * by)
    c, s = np.cos(-th[0]), np.sin(-th[0])
    dx, dy = gx - gx.iloc[0], gy - gy.iloc[0]
    x, y = c * dx - s * dy, s * dx + c * dy
    gth = np.arctan2(np.sin(th - th[0]), np.cos(th - th[0]))
    t = d.t - d.t.iloc[0]
    on = d.fault_active > 0
    t_on, t_off = t[on].iloc[0], t[on].iloc[-1]
    fig, axes = plt.subplots(1, 2, figsize=(13, 4.3))
    for prefix, name, col in (("ekf", "EKF (wheels + gyro)", "#DD8452"),
                              ("fa", "Fault-aware EKF (wheels + gyro)", "#55A868")):
        he = np.degrees(np.abs(np.arctan2(np.sin(d[f"{prefix}_theta"] - gth),
                                          np.cos(d[f"{prefix}_theta"] - gth))))
        pe = 100 * np.hypot(d[f"{prefix}_x"] - x, d[f"{prefix}_y"] - y)
        axes[0].plot(t, np.maximum(he, 0.01), color=col, label=name)
        axes[1].plot(t, np.maximum(pe, 0.01), color=col, label=name)
    if "fa_flags" in d.columns:
        flagged = (d.fa_flags.fillna(0).astype(int) & 8) > 0
        if flagged.any():
            t_flag = t[flagged].iloc[0]
            for ax in axes:
                ax.axvline(t_flag, color="green", ls="--", lw=1,
                           label=f"gyro bias reported (+{t_flag - t_on:.2f} s)")
    for ax in axes:
        ax.axvspan(t_on, t_off, color="red", alpha=0.1, label="fault window")
        ax.set_xlabel("time since recording started (s, sim)")
        ax.grid(True, alpha=0.3)
    axes[0].set_ylabel("heading error (deg)")
    axes[1].set_ylabel("position error (cm)")
    for ax in axes:
        ax.set_yscale("log")
        ax.set_ylim(bottom=0.01)
    axes[0].legend(fontsize=8)
    fig.suptitle(f"Gyro bias of 0.05 rad/s, 10-30 s after motion ({run})")
    fig.tight_layout()
    fig.savefig(OUT_F / "fig4_gyro_bias_timeline.png", dpi=150)


def headline(nf, nh, det):
    lines = ["# Headline results (Sessions 16-17, weave drive, 3 runs per scenario)", ""]
    for scen in ("gyro_bias", "outliers", "gyro_outliers", "gyro_dropout"):
        lab = SOURCES[scen][1]
        e, fa = nf[(scen, "EKF")][0], nf[(scen, "FA EKF")][0]
        lines.append(f"- {lab}, filters without LiDAR: EKF {e:.1f} cm -> fault-aware EKF {fa:.2f} cm final error "
                     f"({e / fa:.0f}x smaller)")
    for scen in ("gyro_bias", "outliers", "gyro_dropout"):
        lab = SOURCES[scen][1]
        lines.append(f"- {lab}, filters with LiDAR: heading RMSE EKF fused {nh[(scen, 'EKF fused')][0]:.2f} deg, "
                     f"robot_localization fused {nh[(scen, 'RL fused')][0]:.2f} deg, "
                     f"fault-aware fused {nh[(scen, 'FA fused')][0]:.2f} deg")
    exp = det[det["Fault reported"] != "(anything)"]
    lines.append(f"- Detection: {exp.detected.sum()}/{exp.runs.sum()} expected fault reports "
                 f"(observable faults, both fault-aware filters)")
    lines.append(f"- False alarms: {det.false_alarm.sum():.1f} s in total over all scenarios")
    e, fa = nf[("clean", "EKF")][0], nf[("clean", "FA EKF")][0]
    lines.append(f"- No fault: EKF {e:.2f} cm, fault-aware EKF {fa:.2f} cm (no cost when nothing is wrong)")
    sd = [nf[("slip_dropout", m)][0] for m in NO_LIDAR + WITH_LIDAR]
    lines.append(f"- Limitation: wheel slip during a LiDAR dropout: every estimator ends "
                 f"{min(sd):.0f}-{max(sd):.0f} cm off (no sensor can observe it)")
    text = "\n".join(lines) + "\n"
    (OUT_T / "headline.md").write_text(text)
    print("\n" + text)


def main():
    OUT_T.mkdir(parents=True, exist_ok=True)
    OUT_F.mkdir(parents=True, exist_ok=True)
    t1, nf = build_table("final_pos_err_m", 100)
    t2, nh = build_table("head_rmse_deg", 1)
    cols = ["Scenario"] + NO_LIDAR + WITH_LIDAR + ["Runs"]
    save_table(t1, "table1_final_error", cols)
    save_table(t2, "table2_heading", cols)
    det = detection_table()
    save_table(det, "table3_detection",
               ["Scenario", "Fault reported", "Filter", "Detected", "Delay (s)", "False alarms (s)"])
    headline(nf, nh, det)
    fig_final_error(nf)
    fig_heading(nh)
    fig_delay(det)
    fig_timeline()
    print(f"Saved tables in {OUT_T}\nSaved figures in {OUT_F}")


if __name__ == "__main__":
    main()
