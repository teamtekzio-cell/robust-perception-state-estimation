"""
test_ekf.py - Checks that the EKF behaves as the theory says.
"""
import numpy as np
import pytest
from ekf import EKF, X, Y, TH, W


def test_predict_moves_robot_and_grows_uncertainty():
    ekf = EKF()
    ekf.s[3] = 0.2                       # v = 0.2 m/s
    p_before = ekf.P[X, X]
    ekf.predict(1.0)
    assert ekf.s[X] == pytest.approx(0.2)   # moved 0.2 m forward
    assert ekf.P[X, X] > p_before           # less certain after predicting


def test_update_shrinks_uncertainty():
    ekf = EKF()
    ekf.predict(1.0)
    p_before = ekf.P[W, W]
    ekf.update_gyro(0.5, np.array([[0.01 ** 2]]))
    assert ekf.P[W, W] < p_before           # more certain after measuring


def test_fusion_trusts_the_more_precise_sensor():
    ekf = EKF()
    ekf.predict(1.0)
    # Noisy odometry says omega = 0.6, precise gyro says 0.5
    ekf.update_odometry(0.0, 0.6, np.diag([1e-4, 0.1 ** 2]))
    ekf.update_gyro(0.5, np.array([[0.01 ** 2]]))
    assert 0.5 < ekf.s[W] < 0.55            # between the two, much closer to the gyro


def test_perfect_measurements_track_a_straight_line():
    ekf = EKF()
    R_odom, R_gyro = np.diag([1e-6, 1e-6]), np.array([[1e-6]])
    for _ in range(500):                    # 10 s at 50 Hz
        ekf.predict(0.02)
        ekf.update_odometry(0.2, 0.0, R_odom)
        ekf.update_gyro(0.0, R_gyro)
    assert ekf.s[X] == pytest.approx(2.0, abs=0.01)
    assert ekf.s[Y] == pytest.approx(0.0, abs=1e-6)
    assert ekf.s[TH] == pytest.approx(0.0, abs=1e-6)

# ---------------- Session 12: pose measurement (LiDAR scan matching) ----------------

def test_pose_update_pulls_state_towards_measurement():
    ekf = EKF(q_pos=1e-3)
    ekf.predict(1.0)                                  # uncertainty grows
    R = np.diag([0.02 ** 2, 0.02 ** 2, np.radians(1) ** 2])
    ekf.update_pose(0.10, -0.05, 0.0, R)
    assert 0.0 < ekf.s[X] <= 0.10                     # moved towards x = 0.10
    assert -0.05 <= ekf.s[Y] < 0.0                    # moved towards y = -0.05


def test_pose_update_wraps_heading():
    ekf = EKF()
    ekf.s[TH] = np.radians(179)
    ekf.P[TH, TH] = 1.0                               # very unsure of heading
    R = np.diag([1.0, 1.0, np.radians(1) ** 2])
    ekf.update_pose(0.0, 0.0, np.radians(-179), R)
    assert abs(abs(ekf.s[TH]) - np.pi) < np.radians(2)   # near +-180 deg, not pulled through 0


def test_scan_fusion_limits_drift_when_wheels_slip():
    """Robot stuck: wheels say 0.05 m/s, scan matching says it is still at (0, 0)."""
    ekf = EKF(q_pos=1e-3)
    R_odom = np.diag([1.25e-5, 1.95e-3])
    R_scan = np.diag([0.02 ** 2, 0.02 ** 2, np.radians(1) ** 2])
    dt = 0.005
    for k in range(int(20 / dt)):                     # 20 s
        ekf.predict(dt)
        if k % 4 == 0:
            ekf.update_odometry(0.05, 0.0, R_odom)    # wheels at 50 Hz (slipping)
        if k % 40 == 0:
            ekf.update_pose(0.0, 0.0, 0.0, R_scan)    # scan matching at 5 Hz
    assert abs(ekf.s[X]) < 0.05                       # wheels alone would give 1.0 m