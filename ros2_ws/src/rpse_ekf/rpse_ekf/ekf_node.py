"""
ekf_node.py - ROS 2 wrapper around the Session 5 EKF (Session 9, scan fusion Session 12).

Subscribes:  /odom (nav_msgs/Odometry) -> wheel speed v and turn rate omega
             /imu  (sensor_msgs/Imu)   -> gyroscope turn rate omega
             /scan_odom (nav_msgs/Odometry, only if use_scan:=true) -> LiDAR scan-matching pose
Publishes:   output_topic (default /ekf/odom, nav_msgs/Odometry) -> fused pose estimate

Two copies run side by side in Session 12:
  ekf_node   (wheels + gyro)          -> /ekf/odom        (also the scan matcher's guess)
  ekf_fused  (wheels + gyro + LiDAR)  -> /ekf_fused/odom  (use_scan:=true, q_pos:=0.001)
Keeping the guess from the copy WITHOUT the LiDAR avoids a loop in which the scan matcher
would be started from an estimate that already contains its own earlier output.
"""
import math
import os
import sys

import numpy as np
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu

# Reuse the tested EKF from the main project (src/ekf.py) instead of copying it
RPSE_SRC = os.environ.get(
    'RPSE_SRC',
    os.path.expanduser('~/projects/robust-perception-state-estimation/src'))
sys.path.insert(0, RPSE_SRC)
from ekf import EKF  # noqa: E402


def stamp_to_sec(stamp):
    """Convert a ROS timestamp to seconds."""
    return stamp.sec + stamp.nanosec * 1e-9


class EkfNode(Node):
    def __init__(self):
        super().__init__('ekf_node')

        # Measurement noise variances - same values as Session 5
        self.declare_parameter('var_v', 1.25e-5)       # sigma_wheel^2 / 2
        self.declare_parameter('var_w_odom', 1.95e-3)  # 2 sigma_wheel^2 / L^2
        self.declare_parameter('var_w_gyro', 1.0e-4)   # sigma_gyro^2
        self.declare_parameter('use_gyro', True)
        # Session 12: LiDAR scan-matching pose
        self.declare_parameter('use_scan', False)
        self.declare_parameter('scan_topic', '/scan_odom')
        self.declare_parameter('var_scan_xy', 0.02 ** 2)               # (2 cm)^2
        self.declare_parameter('var_scan_theta', math.radians(1.0) ** 2)  # (1 deg)^2
        self.declare_parameter('q_pos', 1e-6)     # unexplained motion (slip); 1e-3 when fusing scans
        self.declare_parameter('output_topic', '/ekf/odom')

        self.R_odom = np.diag([self.get_parameter('var_v').value,
                               self.get_parameter('var_w_odom').value])
        self.R_gyro = np.array([[self.get_parameter('var_w_gyro').value]])
        self.use_gyro = self.get_parameter('use_gyro').value
        self.use_scan = self.get_parameter('use_scan').value
        self.R_scan = np.diag([self.get_parameter('var_scan_xy').value,
                               self.get_parameter('var_scan_xy').value,
                               self.get_parameter('var_scan_theta').value])
        q_pos = self.get_parameter('q_pos').value
        output_topic = self.get_parameter('output_topic').value

        self.ekf = EKF(q_pos=q_pos)
        self.last_t = None      # time of the last predict step (s)
        self.n_odom = 0         # counters, shown in the log
        self.n_imu = 0
        self.n_scan = 0

        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(Imu, '/imu', self.on_imu, 50)
        if self.use_scan:
            self.create_subscription(Odometry, self.get_parameter('scan_topic').value,
                                     self.on_scan, 10)
        self.pub = self.create_publisher(Odometry, output_topic, 10)
        self.create_timer(2.0, self.report)
        self.get_logger().info(
            f'EKF node started -> {output_topic} (scan fusion {"ON" if self.use_scan else "off"}, '
            f'q_pos={q_pos}), using EKF from {RPSE_SRC}')

    # ---------- PREDICT up to the time of the new message ----------
    def predict_to(self, t):
        """Move the EKF forward to time t. Returns False if the message is too old to use."""
        if self.last_t is None:          # first message: just start the clock
            self.last_t = t
            return True
        dt = t - self.last_t
        if dt < -0.05:                   # much older than what we already used: skip
            return False
        if dt > 0:
            if dt > 0.5:
                self.get_logger().warn(f'Large time gap {dt:.2f} s, capping at 0.5 s')
                dt = 0.5
            self.ekf.predict(dt)
            self.last_t = t
        return True                      # slightly late messages are used without predicting

    # ---------- UPDATE with each sensor ----------
    def on_odom(self, msg):
        if not self.predict_to(stamp_to_sec(msg.header.stamp)):
            return
        v = msg.twist.twist.linear.x
        w = msg.twist.twist.angular.z
        if math.isfinite(v) and math.isfinite(w):     # ignore broken readings
            self.ekf.update_odometry(v, w, self.R_odom)
            self.n_odom += 1
        self.publish(msg.header.stamp)

    def on_imu(self, msg):
        if not self.use_gyro:
            return
        if not self.predict_to(stamp_to_sec(msg.header.stamp)):
            return
        w = msg.angular_velocity.z
        if math.isfinite(w):
            self.ekf.update_gyro(w, self.R_gyro)
            self.n_imu += 1

    def on_scan(self, msg):
        """LiDAR pose. It arrives late (ICP takes 0.1-0.25 s), so it is never rejected as
        too old: if it is older than the filter's time it is applied without predicting."""
        t = stamp_to_sec(msg.header.stamp)
        if self.last_t is not None and t > self.last_t:
            self.predict_to(t)
        p = msg.pose.pose
        x, y = p.position.x, p.position.y
        q = p.orientation
        th = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        if math.isfinite(x) and math.isfinite(y) and math.isfinite(th):
            self.ekf.update_pose(x, y, th, self.R_scan)
            self.n_scan += 1

    # ---------- PUBLISH the estimate ----------
    def publish(self, stamp):
        x, y, th, v, w = self.ekf.s
        P = self.ekf.P
        out = Odometry()
        out.header.stamp = stamp
        out.header.frame_id = 'odom'
        out.child_frame_id = 'base_footprint'
        out.pose.pose.position.x = float(x)
        out.pose.pose.position.y = float(y)
        out.pose.pose.orientation.z = math.sin(th / 2)   # heading as a quaternion
        out.pose.pose.orientation.w = math.cos(th / 2)
        cov = [0.0] * 36                                 # 6x6: x, y, z, roll, pitch, yaw
        cov[0], cov[1], cov[6], cov[7] = P[0, 0], P[0, 1], P[1, 0], P[1, 1]
        cov[35] = P[2, 2]
        out.pose.covariance = [float(c) for c in cov]
        out.twist.twist.linear.x = float(v)
        out.twist.twist.angular.z = float(w)
        self.pub.publish(out)

    def report(self):
        x, y, th, _, _ = self.ekf.s
        self.get_logger().info(
            f'odom updates={self.n_odom} gyro updates={self.n_imu} scan updates={self.n_scan} | '
            f'x={x:.3f} y={y:.3f} theta={math.degrees(th):.1f} deg')


def main(args=None):
    rclpy.init(args=args)
    node = EkfNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()