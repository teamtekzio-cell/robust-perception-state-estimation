"""
icp.py - 2D LiDAR scan matching with point-to-line ICP (Session 11).

Pure NumPy (no ROS), so it can be unit-tested and reused by the ROS node.

Convention: a motion (dx, dy, dtheta) is the NEW robot pose expressed in the
PREVIOUS robot frame. A point p seen in the new scan lies at R(dtheta) p + (dx, dy)
in the previous scan's frame.

Point-to-line: instead of pulling each new point onto the nearest old POINT, it is
pulled onto the old WALL LINE through that point (distance measured along the wall's
normal). Points on a wall may slide along it freely, which removes the bias caused by
the gaps between LiDAR dots.
"""
import numpy as np


def rot(theta):
    """2x2 rotation matrix."""
    c, s = np.cos(theta), np.sin(theta)
    return np.array([[c, -s], [s, c]])


def scan_to_points(ranges, angle_min, angle_increment, range_min, range_max, lidar_x=0.0):
    """Convert LiDAR ranges to (N, 2) points in the robot frame, skipping invalid readings.

    lidar_x: forward offset of the LiDAR from the robot's turning centre (m).
    """
    r = np.asarray(ranges, dtype=float)
    angles = angle_min + angle_increment * np.arange(len(r))
    ok = np.isfinite(r) & (r > range_min) & (r < range_max)
    return np.column_stack((r[ok] * np.cos(angles[ok]) + lidar_x,
                            r[ok] * np.sin(angles[ok])))


def pair_distances2(A, B):
    """Squared distance between every point of A and every point of B, shape (len(A), len(B))."""
    return ((A[:, None, :] - B[None, :, :]) ** 2).sum(axis=2)


def estimate_normals(points, k=5, max_spread=0.03):
    """Unit normal of the local wall line at each point, from its k nearest neighbours.

    Returns (normals, ok): ok is False where the neighbourhood is not line-like
    (corners, isolated points), so those points are not used as targets.
    """
    near = np.argsort(pair_distances2(points, points), axis=1)[:, :k]
    normals = np.zeros_like(points)
    ok = np.zeros(len(points), dtype=bool)
    for i, idx in enumerate(near):
        nb = points[idx] - points[idx].mean(axis=0)
        evals, evecs = np.linalg.eigh(nb.T @ nb / k)     # evals ascending
        normals[i] = evecs[:, 0]                          # direction of least spread
        ok[i] = evals[0] < max_spread ** 2
    return normals, ok


def icp(source, target, init=(0.0, 0.0, 0.0), max_iter=30, tol=1e-6,
        max_pair_dist=0.3, min_pairs=20):
    """Align source points (new scan) to target points (previous scan).

    Returns (dx, dy, dtheta) and an info dict:
      converged, iterations, pairs (number of matched points), rmse (m, point-to-line).
    """
    info = {"converged": False, "iterations": 0, "pairs": 0, "rmse": np.inf}
    est = np.array(init, dtype=float)
    if len(source) < min_pairs or len(target) < min_pairs:
        return est, info

    normals, line_ok = estimate_normals(target)
    for i in range(1, max_iter + 1):
        moved = source @ rot(est[2]).T + est[:2]
        d2 = pair_distances2(moved, target)
        nearest = d2.argmin(axis=1)
        keep = (np.sqrt(d2[np.arange(len(moved)), nearest]) < max_pair_dist) & line_ok[nearest]
        info.update(iterations=i, pairs=int(keep.sum()))
        if keep.sum() < min_pairs:
            return est, info

        p, q, n = moved[keep], target[nearest[keep]], normals[nearest[keep]]
        r = ((p - q) * n).sum(axis=1)                    # signed distance to each wall line
        # Linearised: a small extra turn w and shift (tx, ty) change r by n.(t + w * perp(p))
        J = np.column_stack((n[:, 0], n[:, 1], n[:, 1] * p[:, 0] - n[:, 0] * p[:, 1]))
        tx, ty, w = np.linalg.lstsq(J, -r, rcond=None)[0]
        # Apply the correction: rotate about the origin of the previous frame, then shift
        est[:2] = rot(w) @ est[:2] + [tx, ty]
        est[2] = np.arctan2(np.sin(est[2] + w), np.cos(est[2] + w))
        info["rmse"] = float(np.sqrt(np.mean(r ** 2)))
        if np.hypot(tx, ty) < tol and abs(w) < tol:
            info["converged"] = True
            break
    return est, info


def compose(pose, delta):
    """Apply a motion (expressed in the robot frame) to a pose (x, y, theta)."""
    x, y, th = pose
    dx, dy, dth = delta
    return np.array([x + np.cos(th) * dx - np.sin(th) * dy,
                     y + np.sin(th) * dx + np.cos(th) * dy,
                     np.arctan2(np.sin(th + dth), np.cos(th + dth))])


def relative(pose_a, pose_b):
    """Motion from pose_a to pose_b, expressed in pose_a's frame (inverse of compose)."""
    xa, ya, tha = pose_a
    xb, yb, thb = pose_b
    c, s = np.cos(tha), np.sin(tha)
    dx, dy = xb - xa, yb - ya
    return np.array([c * dx + s * dy, -s * dx + c * dy,
                     np.arctan2(np.sin(thb - tha), np.cos(thb - tha))])