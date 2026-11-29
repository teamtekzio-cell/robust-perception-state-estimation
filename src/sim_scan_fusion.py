"""
sim_scan_fusion.py - Offline check of fusing scan-matching poses into the EKF (Session 12).

Two simple 20 s scenarios at the real sensor rates (wheels 50 Hz, gyro 200 Hz, scans 5 Hz):
  stuck  - the robot is pushed against an obstacle: wheels report 0.05 m/s (slip),
           scan matching reports that it has not moved.
  normal - the robot drives straight at 0.05 m/s: wheels are correct (small noise),
           scan matching drifts 2 % with 5 mm noise (like Session 11).
For several values of q_pos (process noise on position = how much unexplained motion,
such as slip, the EKF allows) it reports the final x error in each scenario.

Run from the project root:   python src/sim_scan_fusion.py
"""
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from ekf import EKF

DT = 0.005                     # 200 Hz loop (gyro rate)
DURATION = 20.0                # s
V = 0.05                       # m/s
R_ODOM = np.diag([1.25e-5, 1.95e-3])
R_GYRO = np.array([[1e-4]])
R_SCAN = np.diag([0.02 ** 2, 0.02 ** 2, np.radians(1) ** 2])
Q_POS_VALUES = [1e-6, 1e-4, 1e-3, 1e-2]


def run(scenario, q_pos, use_scan=True, seed=0):
    rng = np.random.default_rng(seed)
    ekf = EKF(q_pos=q_pos)
    x_true = 0.0
    times, errors = [], []
    for k in range(int(DURATION / DT)):
        if scenario == "normal":
            x_true += V * DT
        ekf.predict(DT)
        if k % 4 == 0:                                            # wheels, 50 Hz
            noise = rng.normal(0, 0.0035) if scenario == "normal" else 0.0
            ekf.update_odometry(V + noise, 0.0, R_ODOM)
        ekf.update_gyro(rng.normal(0, 0.01), R_GYRO)              # gyro, 200 Hz
        if use_scan and k % 40 == 0:                              # scan matching, 5 Hz
            if scenario == "normal":
                z = (1.02 * x_true + rng.normal(0, 0.005), rng.normal(0, 0.005), 0.0)
            else:
                z = (0.0, 0.0, 0.0)
            ekf.update_pose(*z, R_SCAN)
        times.append(k * DT)
        errors.append(abs(ekf.s[0] - x_true))
    return np.array(times), np.array(errors)


def main():
    rows = []
    fig, ax = plt.subplots(figsize=(7, 4.5))
    t, e = run("stuck", 1e-6, use_scan=False)
    ax.plot(t, e * 100, "k--", label="no scan fusion")
    rows.append({"q_pos": "n/a (no scan)", "stuck_error_m": e[-1],
                 "normal_error_m": run("normal", 1e-6, use_scan=False)[1][-1]})
    for q in Q_POS_VALUES:
        t, e_stuck = run("stuck", q)
        _, e_normal = run("normal", q)
        rows.append({"q_pos": f"{q:.0e}", "stuck_error_m": e_stuck[-1], "normal_error_m": e_normal[-1]})
        ax.plot(t, e_stuck * 100, label=f"scan fusion, q_pos = {q:.0e}")
    table = pd.DataFrame(rows)
    print(table.round(4).to_string(index=False))
    table.to_csv("experiments/results/session12_qpos_sweep.csv", index=False)

    ax.set_xlabel("time (s)"); ax.set_ylabel("position error (cm)")
    ax.set_title("Robot stuck, wheels slipping: EKF error with and without scan fusion")
    ax.set_yscale("log"); ax.set_ylim(0.1, 200); ax.grid(True, which="both"); ax.legend()
    fig.tight_layout()
    fig.savefig("evidence/screenshots/session12_qpos_sweep.png", dpi=150)
    print("Saved experiments/results/session12_qpos_sweep.csv and evidence/screenshots/session12_qpos_sweep.png")


if __name__ == "__main__":
    main()