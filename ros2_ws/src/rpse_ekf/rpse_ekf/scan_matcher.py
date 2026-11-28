"""
scan_matcher.py - LiDAR scan matching as a ROS 2 node (Session 11).

For every new /scan:
  1. turn the ranges into points in the robot frame (LiDAR offset applied),
  2. match them to the current KEYFRAME (a stored reference scan) with point-to-line
     ICP (src/icp.py), starting from the movement since that keyframe reported by the
     guess source (default /ekf/odom: wheel speed + gyro heading),
  3. pose = keyframe pose + matched movement; publish it on /scan_odom (nav_msgs/Odometry).
A new keyframe is taken only once the robot has moved more than kf_dist or turned more
than kf_angle. Matching against a fixed keyframe (instead of every previous scan) stops
small per-match errors from piling up, so the pose does not drift while standing still.
If a match is poor (too few matched points, a large fit error, or a turn that disagrees
with the guess by more than max_turn_diff), the guess is used for that step instead,
the failure is counted, and a new keyframe is taken.
Why the EKF as the guess (Session 11 finding): when the wheels slip in a collision, raw
/odom can be wrong by 40 deg in heading; starting ICP there made it lock onto a wrong match.
The EKF's heading comes from the gyro, which measures the real rotation.
"""
import math
import os
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan

# Reuse the tested ICP from the main project (src/icp.py) instead of copying it
RPSE_SRC = os.environ.get(
    'RPSE_SRC',
    os.path.expanduser('~/projects/robust-perception-state-estimation/src'))
sys.path.insert(0, RPSE_SRC)
from icp import scan_to_points, icp, compose, relative  # noqa: E402


def yaw_from_quat(q):
    """Heading angle (rad) from a quaternion."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class ScanMatcher(Node):
    def __init__(self):
        super().__init__('scan_matcher')
        self.declare_parameter('lidar_x', -0.032)        # LiDAR 3.2 cm behind the turning centre
        self.declare_parameter('max_pair_dist', 0.3)     # m: ignore pairs further apart than this
        self.declare_parameter('min_pairs', 50)          # a good match needs at least this many pairs
        self.declare_parameter('max_rmse', 0.05)         # m: and a fit error below this
        self.declare_parameter('use_odom_guess', True)   # start ICP from the guess source's movement
        self.declare_parameter('guess_topic', '/ekf/odom')   # or '/odom' for raw wheels
        self.declare_parameter('max_turn_diff_deg', 15.0)    # reject matches that turn this much more than the guess
        self.declare_parameter('kf_dist', 0.10)          # m: new keyframe after moving this far
        self.declare_parameter('kf_angle_deg', 10.0)     # deg: or after turning this much
        self.lidar_x = self.get_parameter('lidar_x').value
        self.max_pair_dist = self.get_parameter('max_pair_dist').value
        self.min_pairs = self.get_parameter('min_pairs').value
        self.max_rmse = self.get_parameter('max_rmse').value
        self.use_guess = self.get_parameter('use_odom_guess').value
        self.guess_topic = self.get_parameter('guess_topic').value
        self.max_turn_diff = math.radians(self.get_parameter('max_turn_diff_deg').value)
        self.kf_dist = self.get_parameter('kf_dist').value
        self.kf_angle = math.radians(self.get_parameter('kf_angle_deg').value)

        self.pose = np.zeros(3)          # current scan-matching pose (x, y, theta)
        self.kf_points = None            # keyframe scan as points
        self.kf_pose = None              # scan-matching pose at the keyframe
        self.kf_odom = None              # guess-source pose at the keyframe
        self.odom = None                 # latest pose from the guess source
        self.n_kf = 0
        self.n_ok = 0
        self.n_fail = 0
        self.pairs_sum = 0
        self.ms_sum = 0.0

        self.create_subscription(Odometry, self.guess_topic, self.on_odom, 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.pub = self.create_publisher(Odometry, '/scan_odom', 10)
        self.create_timer(2.0, self.report)
        self.get_logger().info(f'Scan matcher started (lidar_x={self.lidar_x} m, guess from '
                               f'{self.guess_topic}), ICP from {RPSE_SRC}')

    def on_odom(self, msg):
        p = msg.pose.pose
        self.odom = np.array([p.position.x, p.position.y, yaw_from_quat(p.orientation)])

    def on_scan(self, msg):
        points = scan_to_points(msg.ranges, msg.angle_min, msg.angle_increment,
                                msg.range_min, msg.range_max, self.lidar_x)
        odom_now = None if self.odom is None else self.odom.copy()

        if self.kf_points is None:                        # first scan: it becomes the first keyframe
            self.kf_points, self.kf_pose, self.kf_odom = points, self.pose.copy(), odom_now
            self.n_kf = 1
            self.publish(msg.header.stamp)
            return

        # Initial guess: how far the guess source says the robot moved since the keyframe
        if self.use_guess and odom_now is not None and self.kf_odom is not None:
            guess = relative(self.kf_odom, odom_now)
        else:
            guess = relative(self.kf_pose, self.pose)     # no wheels: assume no new motion

        t0 = time.perf_counter()
        delta, info = icp(points, self.kf_points, init=guess, max_pair_dist=self.max_pair_dist)
        self.ms_sum += 1000 * (time.perf_counter() - t0)

        turn_diff = abs(math.remainder(delta[2] - guess[2], 2 * math.pi))
        good = (info['pairs'] >= self.min_pairs and info['rmse'] < self.max_rmse
                and turn_diff < self.max_turn_diff)
        if good:
            self.n_ok += 1
            self.pairs_sum += info['pairs']
        else:                                             # poor match: fall back to the guess
            delta = guess
            self.n_fail += 1

        self.pose = compose(self.kf_pose, delta)

        # New keyframe once the robot has moved or turned enough (or after a poor match)
        if (not good or math.hypot(delta[0], delta[1]) > self.kf_dist
                or abs(delta[2]) > self.kf_angle):
            self.kf_points, self.kf_pose, self.kf_odom = points, self.pose.copy(), odom_now
            self.n_kf += 1
        self.publish(msg.header.stamp)

    def publish(self, stamp):
        x, y, th = self.pose
        out = Odometry()
        out.header.stamp = stamp
        out.header.frame_id = 'odom'
        out.child_frame_id = 'base_footprint'
        out.pose.pose.position.x = float(x)
        out.pose.pose.position.y = float(y)
        out.pose.pose.orientation.z = math.sin(th / 2)
        out.pose.pose.orientation.w = math.cos(th / 2)
        self.pub.publish(out)

    def report(self):
        n = self.n_ok + self.n_fail
        if n == 0:
            self.get_logger().info('waiting for scans ...')
            return
        x, y, th = self.pose
        self.get_logger().info(
            f'matches ok={self.n_ok} failed={self.n_fail} keyframes={self.n_kf} | '
            f'avg pairs={self.pairs_sum / max(self.n_ok, 1):.0f} avg time={self.ms_sum / n:.0f} ms | '
            f'x={x:.3f} y={y:.3f} theta={math.degrees(th):.1f} deg')


def main(args=None):
    rclpy.init(args=args)
    node = ScanMatcher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()