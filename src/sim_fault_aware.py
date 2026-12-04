"""
sim_fault_aware.py - Offline check of the fault-aware EKF before ROS (Session 15).

Replays the Session 14 scenarios on a simulated TurtleBot3 drive with Gazebo-like sensors
(near-perfect wheels and gyro, LiDAR pose at 10 Hz with ~1 cm noise and ~2 cm/m drift)
and the same fault models (live_faults.py). Compares, for each scenario:
    EKF          (wheels + gyro)            ekf.py
    EKF fused    (wheels + gyro + LiDAR)    ekf.py, q_pos 1e-3
    FA           (wheels + gyro)            fault_aware_ekf.py
    FA fused     (wheels + gyro + LiDAR)    fault_aware_ekf.py, estimate_wheel_bias
Usage:  python src/sim_fault_aware.py [--turning]
"""
import sys

import numpy as np

from ekf import EKF
from fault_aware_ekf import FaultAwareEKF, describe
from live_faults import FaultConfig, FaultInjector
from robot_model import wrap_angle

R_ODOM = np.diag([1.25e-5, 1.95e-3])
R_GYRO = np.array([[1e-4]])
R_SCAN = np.diag([0.02 ** 2, 0.02 ** 2, np.radians(1.0) ** 2])

SCENARIOS = {
    "clean": FaultConfig(),
    "wheel_slip": FaultConfig(odom_v_bias=0.05),
    "gyro_bias": FaultConfig(gyro_bias=0.05),
    "scan_dropout": FaultConfig(scan_dropout=True),
    "outliers": FaultConfig(odom_outlier_prob=0.05, odom_outlier_size=0.5,
                            gyro_outlier_prob=0.05, gyro_outlier_size=2.0, seed=1),
    # Session 17: two faults at once
    "gyro_outliers": FaultConfig(gyro_bias=0.05, odom_outlier_prob=0.05, odom_outlier_size=0.5,
                                 gyro_outlier_prob=0.05, gyro_outlier_size=2.0, seed=1),
    "gyro_dropout": FaultConfig(gyro_bias=0.05, scan_dropout=True),
    "slip_dropout": FaultConfig(odom_v_bias=0.05, scan_dropout=True),
}


def commands(t, turning):
    """Teleop-like: idle 12 s, then 0.05 m/s straight (optionally with turns), stop at 50 s."""
    if t < 12.0 or t > 50.0:
        return 0.0, 0.0
    if turning and 25.0 < t < 32.0:
        return 0.05, 0.3
    return 0.05, 0.0


def run(name, cfg, turning=False, seed=0, T=55.0):
    rng = np.random.default_rng(seed)
    inj = FaultInjector(cfg)
    ekf, ekf_f = EKF(), EKF(q_pos=1e-3)
    fa, fa_f = FaultAwareEKF(), FaultAwareEKF(q_pos=1e-4, estimate_wheel_bias=True)
    filters = {"EKF": ekf, "EKF fused": ekf_f, "FA": fa, "FA fused": fa_f}
    fused = {"EKF fused", "FA fused"}
    true = np.zeros(3)
    scan_drift = np.zeros(3)
    dt = 0.005                                   # 200 Hz base clock (gyro rate)
    errs = {k: [] for k in filters}
    herrs = {k: [] for k in filters}
    first_flag = {}
    last = {k: 0.0 for k in filters}
    for i in range(int(T / dt)):
        t = i * dt
        v, w = commands(t, turning)
        true[0] += v * np.cos(true[2]) * dt
        true[1] += v * np.sin(true[2]) * dt
        true[2] = wrap_angle(true[2] + w * dt)
        meas = []
        meas.append(("gyro", inj.gyro(t, w + rng.normal(0, 2e-4))))
        if i % 4 == 0:                           # 50 Hz wheels
            meas.append(("odom", inj.odom(t, v + rng.normal(0, 2e-4), w + rng.normal(0, 1e-3))))
        if i % 20 == 0:                          # 10 Hz LiDAR pose
            scan_drift += np.array([abs(v) * dt * 20 * 0.02 * rng.normal(0.5, 0.5),
                                    abs(v) * dt * 20 * 0.01 * rng.normal(0, 1),
                                    np.radians(0.02) * rng.normal(0, 1)])
            ranges = inj.scan(t, np.ones(10), 0.0, 0.1)
            if ranges is not None:
                z = true + scan_drift + rng.normal(0, [0.005, 0.005, np.radians(0.2)])
                meas.append(("scan", z))
        for k, f in filters.items():
            if t > last[k]:
                f.predict(t - last[k]); last[k] = t
            for kind, m in meas:
                if m is None:
                    continue
                if kind == "gyro":
                    f.update_gyro(m, R_GYRO)
                elif kind == "odom":
                    f.update_odometry(m[0], m[1], R_ODOM)
                elif kind == "scan" and k in fused:
                    f.update_pose(m[0], m[1], m[2], R_SCAN)
            if i % 4 == 0:
                errs[k].append(np.hypot(*(f.s[:2] - true[:2])))
                herrs[k].append(abs(np.degrees(wrap_angle(f.s[2] - true[2]))))
                if isinstance(f, FaultAwareEKF):
                    fl = f.flags()
                    for bit in range(6):
                        if fl & (1 << bit) and (k, bit) not in first_flag:
                            first_flag[(k, bit)] = t - (inj.t_motion or 0)
    out = {}
    for k in filters:
        e, h = np.array(errs[k]), np.array(herrs[k])
        out[k] = (100 * np.sqrt(np.mean(e ** 2)), 100 * e[-1], h.max())
    return out, first_flag, fa, fa_f


def main():
    turning = "--turning" in sys.argv
    print(f"Trajectory: {'straight with a 7 s turn' if turning else 'straight'}; "
          "pos RMSE cm / final cm / max heading err deg")
    for name, cfg in SCENARIOS.items():
        out, ff, fa, fa_f = run(name, cfg, turning)
        cells = " | ".join(f"{k}: {r:6.2f} {f:6.2f} {h:5.1f}" for k, (r, f, h) in out.items())
        print(f"{name:13s} {cells}")
        names = ["wheel outlier", "gyro outlier", "scan rejected", "GYRO BIAS", "WHEEL SLIP",
                 "scan missing"]
        det = ", ".join(f"{k}:{names[b]}@{t:.1f}s" for (k, b), t in sorted(ff.items(), key=lambda x: x[1]))
        print(f"{'':13s} first flags (s after motion): {det or 'none'}")
        print(f"{'':13s} FA fused b_g={fa_f.s[5]:+.4f} b_v={fa_f.s[6]:+.4f} rejected={fa_f.n_rejected} "
              f"resync={fa_f.n_resync} | FA b_g={fa.s[5]:+.4f} rejected={fa.n_rejected}")


if __name__ == "__main__":
    main()
