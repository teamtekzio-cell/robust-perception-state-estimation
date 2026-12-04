"""Tests for live_faults.py (Session 14)."""
import numpy as np

from live_faults import FaultConfig, FaultInjector


def started(cfg, t0=100.0):
    """An injector whose clock has started: the robot first moved at t0."""
    inj = FaultInjector(cfg)
    inj.odom(t0, 0.05, 0.0)
    return inj


def test_no_faults_before_the_robot_moves():
    inj = FaultInjector(FaultConfig(start=0.0, end=100.0, gyro_bias=0.1))
    assert inj.gyro(5.0, 0.0) == 0.0                 # clock not started yet
    assert inj.odom(5.0, 0.0, 0.0) == (0.0, 0.0)     # standing still does not start it


def test_window_is_relative_to_first_motion():
    inj = started(FaultConfig(start=10.0, end=30.0, gyro_bias=0.1), t0=100.0)
    assert inj.gyro(105.0, 0.0) == 0.0               # 5 s after motion: before the window
    assert abs(inj.gyro(115.0, 0.0) - 0.1) < 1e-12   # 15 s: inside
    assert inj.gyro(135.0, 0.0) == 0.0               # 35 s: after


def test_wheel_bias_and_dropout():
    inj = started(FaultConfig(start=0.0, end=50.0, odom_v_bias=0.05))
    v, w = inj.odom(110.0, 0.05, 0.2)
    assert abs(v - 0.10) < 1e-12 and abs(w - 0.2) < 1e-12
    inj2 = started(FaultConfig(start=0.0, end=50.0, odom_dropout=True))
    assert inj2.odom(110.0, 0.05, 0.0) is None
    assert inj2.counts["odom_dropped"] == 2      # the first-motion message is also in the window


def test_outliers_have_the_configured_size():
    inj = started(FaultConfig(start=0.0, end=50.0, gyro_outlier_prob=1.0, gyro_outlier_size=2.0))
    values = [inj.gyro(110.0 + k * 0.01, 0.3) for k in range(50)]
    assert all(abs(abs(w - 0.3) - 2.0) < 1e-12 for w in values)
    assert inj.counts["gyro_outliers"] == 50


def test_extra_noise_has_the_configured_std():
    inj = started(FaultConfig(start=0.0, end=1e6, gyro_noise=0.05, seed=1))
    values = np.array([inj.gyro(110.0 + k * 0.005, 0.0) for k in range(20000)])
    assert abs(values.std() - 0.05) < 0.002 and abs(values.mean()) < 0.002


def test_scan_blind_sector_and_dropout():
    inj = started(FaultConfig(start=0.0, end=50.0, scan_blind_from_deg=90.0, scan_blind_to_deg=180.0))
    ranges = np.full(360, 1.0)
    out = inj.scan(110.0, ranges, 0.0, np.radians(1.0))
    assert np.isinf(out[90:180]).all() and np.isfinite(out[:90]).all() and np.isfinite(out[180:]).all()
    assert np.isfinite(ranges).all()                 # the input is not changed
    inj2 = started(FaultConfig(start=0.0, end=50.0, scan_dropout=True))
    assert inj2.scan(110.0, ranges, 0.0, np.radians(1.0)) is None