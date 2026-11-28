"""Tests for icp.py (Session 11)."""
import numpy as np

from icp import scan_to_points, estimate_normals, icp, compose, relative, rot


def room():
    """An L-shaped room with a pillar (not symmetric, so the match is unique)."""
    walls = [((-1.5, -1.0), (2.0, -1.0)), ((2.0, -1.0), (2.0, 0.5)),
             ((2.0, 0.5), (0.5, 0.5)), ((0.5, 0.5), (0.5, 1.5)),
             ((0.5, 1.5), (-1.5, 1.5)), ((-1.5, 1.5), (-1.5, -1.0))]
    pts = [np.linspace(a, b, int(np.hypot(b[0] - a[0], b[1] - a[1]) / 0.02))
           for a, b in walls]
    ang = np.linspace(0, 2 * np.pi, 40, endpoint=False)
    pts.append(np.column_stack((1.0 + 0.1 * np.cos(ang), 0.1 * np.sin(ang))))   # pillar
    return np.vstack(pts)


def seen_after(points, motion):
    """The same points as seen by the robot after it moves by `motion`."""
    dx, dy, dth = motion
    return (points - [dx, dy]) @ rot(dth)        # inverse of R p + t


def test_scan_to_points_skips_invalid():
    pts = scan_to_points([1.0, np.inf, 2.0, 0.05, 5.0], angle_min=0.0,
                         angle_increment=np.pi / 2, range_min=0.12, range_max=3.5)
    assert pts.shape == (2, 2)                   # only 1.0 m at 0 deg and 2.0 m at 180 deg
    assert np.allclose(pts, [[1.0, 0.0], [-2.0, 0.0]], atol=1e-9)


def test_normals_of_a_straight_wall():
    wall = np.column_stack((np.linspace(-1, 1, 50), np.full(50, 0.7)))   # horizontal wall y = 0.7
    normals, ok = estimate_normals(wall)
    assert ok.all()
    assert np.allclose(np.abs(normals[:, 1]), 1.0, atol=1e-6)          # normal points along y


def test_icp_small_motion_no_guess():
    target = room()
    motion = (0.05, 0.02, np.radians(3))
    est, info = icp(seen_after(target, motion), target)
    assert info["converged"]
    assert np.allclose(est[:2], motion[:2], atol=1e-3)          # within 1 mm
    assert abs(est[2] - motion[2]) < np.radians(0.1)            # within 0.1 deg


def test_icp_large_motion_with_guess():
    target = room()
    motion = (0.20, -0.05, np.radians(15))
    guess = (0.17, -0.03, np.radians(12))                        # rough guess, like wheel odometry
    est, info = icp(seen_after(target, motion), target, init=guess)
    assert info["converged"]
    assert np.allclose(est[:2], motion[:2], atol=1e-3)
    assert abs(est[2] - motion[2]) < np.radians(0.1)


def test_icp_with_sensor_noise():
    target = room()
    motion = (0.10, 0.03, np.radians(8))
    rng = np.random.default_rng(1)
    source = seen_after(target, motion) + rng.normal(0, 0.01, target.shape)   # 1 cm noise
    noisy_target = target + rng.normal(0, 0.01, target.shape)                # both scans noisy
    est, info = icp(source, noisy_target, init=(0.08, 0.02, np.radians(6)))
    assert info["converged"]
    assert np.allclose(est[:2], motion[:2], atol=1e-2)          # within 1 cm
    assert abs(est[2] - motion[2]) < np.radians(0.5)            # within 0.5 deg


def test_icp_too_few_points_returns_guess():
    few = room()[:10]
    est, info = icp(few, few, init=(0.1, 0.0, 0.0))
    assert not info["converged"]
    assert np.allclose(est, [0.1, 0.0, 0.0])


def test_compose_and_relative_are_inverses():
    a = np.array([1.0, 2.0, np.radians(30)])
    d = np.array([0.3, -0.1, np.radians(-20)])
    b = compose(a, d)
    assert np.allclose(relative(a, b), d, atol=1e-12)