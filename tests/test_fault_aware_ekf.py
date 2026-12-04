"""Tests for fault_aware_ekf.py (Session 15)."""
import numpy as np
import pytest

from fault_aware_ekf import (FaultAwareEKF, X, TH, W, BG, BV, F_GYRO_BIAS, F_WHEEL_BIAS,
                             F_GYRO_OUTLIER, F_SCAN_MISSING)

R_ODOM = np.diag([1.25e-5, 1.95e-3])
R_GYRO = np.array([[1e-4]])
R_SCAN = np.diag([0.02 ** 2, 0.02 ** 2, np.radians(1.0) ** 2])


def drive(f, seconds, v=0.05, w_wheels=0.0, w_gyro=0.0, poses=None):
    """200 Hz gyro, 50 Hz wheels, optional 10 Hz pose(t) function."""
    for i in range(int(seconds / 0.005)):
        f.predict(0.005)
        f.update_gyro(w_gyro, R_GYRO)
        if i % 4 == 0:
            f.update_odometry(v, w_wheels, R_ODOM)
        if poses is not None and i % 20 == 0:
            f.update_pose(*poses(f.t), R_SCAN)


def test_no_faults_tracks_a_straight_line_like_the_normal_ekf():
    f = FaultAwareEKF()
    drive(f, 10.0, v=0.2)
    assert f.s[X] == pytest.approx(2.0, abs=0.01)
    assert f.s[TH] == pytest.approx(0.0, abs=1e-3)
    assert f.flags() == 0


def test_single_gyro_outlier_is_rejected_and_reported():
    f = FaultAwareEKF()
    drive(f, 2.0)
    f.predict(0.005)
    assert f.update_gyro(2.0, R_GYRO) is False         # 2 rad/s spike: rejected
    drive(f, 0.1)                                       # back to normal readings
    assert f.n_rejected["gyro"] == 1
    assert f.flags() & F_GYRO_OUTLIER
    assert abs(f.s[W]) < 0.01                           # the spike did not reach the state


def test_real_turn_seen_by_both_sensors_is_not_an_outlier():
    f = FaultAwareEKF()
    drive(f, 2.0)
    drive(f, 1.0, w_wheels=0.3, w_gyro=0.3)             # sudden turn, both sensors agree
    assert f.s[W] == pytest.approx(0.3, abs=0.01)
    assert sum(f.n_rejected.values()) == 0
    assert f.flags() == 0


def test_gyro_bias_is_estimated_and_reported():
    f = FaultAwareEKF()
    drive(f, 2.0)
    drive(f, 5.0, w_gyro=0.05)                          # gyro reads 0.05 rad/s, wheels 0
    assert f.s[BG] == pytest.approx(0.05, abs=0.005)
    assert abs(np.degrees(f.s[TH])) < 3.0               # normal EKF: about 14 deg
    assert f.flags() & F_GYRO_BIAS


def test_wheel_slip_is_estimated_with_lidar_poses():
    f = FaultAwareEKF(q_pos=1e-4, estimate_wheel_bias=True)
    pose = lambda t: (0.05 * t, 0.0, 0.0)               # truly moving at 0.05 m/s
    drive(f, 10.0, v=0.10, poses=pose)                  # wheels claim 0.10 m/s
    assert f.s[BV] == pytest.approx(0.05, abs=0.01)
    assert f.s[X] == pytest.approx(0.05 * f.t, abs=0.03)
    assert f.flags() & F_WHEEL_BIAS


def test_persistent_disagreement_resyncs_instead_of_locking_out():
    f = FaultAwareEKF(q_pos=1e-4, estimate_wheel_bias=True)
    drive(f, 2.0, v=0.0, poses=lambda t: (0.0, 0.0, 0.0))
    drive(f, 1.0, v=0.0, poses=lambda t: (0.5, 0.0, 0.0))   # LiDAR jumps 0.5 m and stays
    assert f.n_resync["scan"] >= 1
    assert f.s[X] == pytest.approx(0.5, abs=0.05)


def test_missing_scans_are_reported():
    f = FaultAwareEKF(estimate_wheel_bias=True)
    drive(f, 1.0, v=0.0, poses=lambda t: (0.0, 0.0, 0.0))
    assert not f.flags() & F_SCAN_MISSING
    drive(f, 1.5, v=0.0)                                # no poses for 1.5 s
    assert f.flags() & F_SCAN_MISSING


def test_short_bias_blip_is_not_reported():
    """Session 16: a bias must last bias_hold (0.5 s) before it is called a fault."""
    f = FaultAwareEKF()
    f.s[BG], f.P[BG, BG] = 0.02, 1e-6                  # clearly non-zero bias ...
    assert not f.flags() & F_GYRO_BIAS                  # ... but only just started
    for _ in range(40):                                 # 0.2 s later: still not reported
        f.predict(0.005)
    assert not f.flags() & F_GYRO_BIAS
    for _ in range(80):                                 # 0.6 s in total: now it is a fault
        f.predict(0.005)
    assert f.flags() & F_GYRO_BIAS


def test_unconfirmed_wheel_slip_estimate_is_dropped_when_lidar_goes_missing():
    """Session 17: a small, unreported b_v must not be applied during a LiDAR gap."""
    f = FaultAwareEKF(q_pos=1e-4, estimate_wheel_bias=True)
    drive(f, 2.0, v=0.05, poses=lambda t: (0.05 * t, 0.0, 0.0))
    f.s[BV] = 0.004                                     # small, never reported as a fault
    drive(f, 1.5, v=0.05)                               # LiDAR missing for 1.5 s
    assert abs(f.s[BV]) < 0.001 and f.n_bv_resets == 1


def test_confirmed_wheel_slip_is_kept_when_lidar_goes_missing():
    f = FaultAwareEKF(q_pos=1e-4, estimate_wheel_bias=True)
    drive(f, 10.0, v=0.10, poses=lambda t: (0.05 * t, 0.0, 0.0))   # real slip, reported
    assert f.flags() & F_WHEEL_BIAS
    drive(f, 1.5, v=0.10)                               # LiDAR missing
    assert f.s[BV] == pytest.approx(0.05, abs=0.01) and f.n_bv_resets == 0
