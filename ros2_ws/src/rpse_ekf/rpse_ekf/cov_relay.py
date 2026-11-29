"""
cov_relay.py - Gives robot_localization the same sensor uncertainties as our EKF (Session 13).

robot_localization takes its measurement noise (R) from the covariance inside each message.
Gazebo's messages are not suitable for a fair comparison:
  /odom      twist covariance is all zeros (would mean "perfect wheels")
  /imu       covariance 4e-8 and frame 'burger/imu_link/tb3_imu', which is not in the TF tree
  /scan_odom our scan matcher publishes no covariance
This node republishes them with the SAME variances our EKF uses (Sessions 5 and 12):
  /odom      -> /odom_cov       vx (0.0035 m/s)^2 = 1.25e-5, vyaw 1.95e-3
  /imu       -> /imu_cov        frame 'imu_link', yaw rate 1e-4
  /scan_odom -> /scan_odom_cov  x, y (2 cm)^2, yaw (1 deg)^2
"""
import math

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu

UNUSED = 1e3     # very large variance for values robot_localization should not rely on


class CovRelay(Node):
    def __init__(self):
        super().__init__('cov_relay')
        self.declare_parameter('var_v', 1.25e-5)
        self.declare_parameter('var_w_odom', 1.95e-3)
        self.declare_parameter('var_w_gyro', 1.0e-4)
        self.declare_parameter('var_scan_xy', 0.02 ** 2)
        self.declare_parameter('var_scan_theta', math.radians(1.0) ** 2)
        self.declare_parameter('imu_frame', 'imu_link')
        g = lambda n: self.get_parameter(n).value
        self.var_v, self.var_w_odom, self.var_w_gyro = g('var_v'), g('var_w_odom'), g('var_w_gyro')
        self.var_scan_xy, self.var_scan_theta = g('var_scan_xy'), g('var_scan_theta')
        self.imu_frame = g('imu_frame')

        self.pub_odom = self.create_publisher(Odometry, '/odom_cov', 10)
        self.pub_imu = self.create_publisher(Imu, '/imu_cov', 50)
        self.pub_scan = self.create_publisher(Odometry, '/scan_odom_cov', 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(Imu, '/imu', self.on_imu, 50)
        self.create_subscription(Odometry, '/scan_odom', self.on_scan, 10)
        self.get_logger().info('cov_relay: /odom, /imu, /scan_odom -> *_cov with our EKF variances')

    @staticmethod
    def diag6(values):
        """6x6 covariance (row-major list of 36) with the given diagonal."""
        cov = [0.0] * 36
        for i, v in enumerate(values):
            cov[i * 7] = float(v)
        return cov

    def on_odom(self, msg):
        msg.twist.covariance = self.diag6([self.var_v, UNUSED, UNUSED, UNUSED, UNUSED, self.var_w_odom])
        msg.pose.covariance = self.diag6([UNUSED] * 6)
        self.pub_odom.publish(msg)

    def on_imu(self, msg):
        msg.header.frame_id = self.imu_frame
        msg.angular_velocity_covariance = [UNUSED, 0.0, 0.0, 0.0, UNUSED, 0.0, 0.0, 0.0, self.var_w_gyro]
        self.pub_imu.publish(msg)

    def on_scan(self, msg):
        msg.pose.covariance = self.diag6([self.var_scan_xy, self.var_scan_xy, UNUSED,
                                          UNUSED, UNUSED, self.var_scan_theta])
        self.pub_scan.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = CovRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()