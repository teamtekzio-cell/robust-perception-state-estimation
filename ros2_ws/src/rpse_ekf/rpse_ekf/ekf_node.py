"""
ekf_node.py - ROS 2 wrapper around the Session 5 EKF (Session 9).

Subscribes:  /odom (nav_msgs/Odometry) -> wheel speed v and turn rate omega
             /imu  (sensor_msgs/Imu)   -> gyroscope turn rate omega
Publishes:   /ekf/odom (nav_msgs/Odometry) -> fused pose estimate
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

        self.R_odom = np.diag([self.get_parameter('var_v').value,
                               self.get_parameter('var_w_odom').value])
        self.R_gyro = np.array([[self.get_parameter('var_w_gyro').value]])
        self.use_gyro = self.get_parameter('use_gyro').value

        self.ekf = EKF()
        self.last_t = None      # time of the last predict step (s)
        self.n_odom = 0         # counters, shown in the log
        self.n_imu = 0

        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(Imu, '/imu', self.on_imu, 50)
        self.pub = self.create_publisher(Odometry, '/ekf/odom', 10)
        self.create_timer(2.0, self.report)
        self.get_logger().info(f'EKF node started, using EKF from {RPSE_SRC}')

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
            f'odom updates={self.n_odom} gyro updates={self.n_imu} | '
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