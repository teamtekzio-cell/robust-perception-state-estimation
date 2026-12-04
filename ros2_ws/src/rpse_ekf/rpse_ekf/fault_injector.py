"""
fault_injector.py - Injects controlled sensor faults into the live topics (Session 14).

  /odom -> /odom_f    wheels: bias, noise, dropout, outliers (twist only; the pose is copied)
  /imu  -> /imu_f     gyro:   bias, noise, dropout, outliers (angular_velocity.z)
  /scan -> /scan_f    LiDAR:  dropout, blind sector, noise
  /fault_active       std_msgs/Bool, True while the fault window is on (for the recorder)

The fault models live in src/live_faults.py (unit-tested). The window is measured from the
moment the robot first moves. Scenario parameters come from config/faults_<name>.yaml.
"""
import os
import sys

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Bool

RPSE_SRC = os.environ.get(
    'RPSE_SRC',
    os.path.expanduser('~/projects/robust-perception-state-estimation/src'))
sys.path.insert(0, RPSE_SRC)
from live_faults import FaultConfig, FaultInjector  # noqa: E402


def stamp_to_sec(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class FaultInjectorNode(Node):
    def __init__(self):
        super().__init__('fault_injector')
        defaults = FaultConfig()
        self.declare_parameter('scenario', 'none')
        for name, value in vars(defaults).items():
            self.declare_parameter(name, value)
        cfg = FaultConfig(**{n: self.get_parameter(n).value for n in vars(defaults)})
        self.scenario = self.get_parameter('scenario').value
        self.inj = FaultInjector(cfg)

        self.pub_odom = self.create_publisher(Odometry, '/odom_f', 10)
        self.pub_imu = self.create_publisher(Imu, '/imu_f', 50)
        self.pub_scan = self.create_publisher(LaserScan, '/scan_f', qos_profile_sensor_data)
        self.pub_active = self.create_publisher(Bool, '/fault_active', 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(Imu, '/imu', self.on_imu, 50)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_timer(2.0, self.report)
        self.last_t = None
        self.get_logger().info(f'Fault injector: scenario "{self.scenario}", window '
                               f'{cfg.start}-{cfg.end} s after the robot first moves')

    def on_odom(self, msg):
        t = stamp_to_sec(msg.header.stamp)
        self.last_t = t
        out = self.inj.odom(t, msg.twist.twist.linear.x, msg.twist.twist.angular.z)
        active = Bool()
        active.data = self.inj.active(t)
        self.pub_active.publish(active)
        if out is None:
            return
        msg.twist.twist.linear.x, msg.twist.twist.angular.z = float(out[0]), float(out[1])
        self.pub_odom.publish(msg)

    def on_imu(self, msg):
        out = self.inj.gyro(stamp_to_sec(msg.header.stamp), msg.angular_velocity.z)
        if out is None:
            return
        msg.angular_velocity.z = float(out)
        self.pub_imu.publish(msg)

    def on_scan(self, msg):
        out = self.inj.scan(stamp_to_sec(msg.header.stamp), msg.ranges,
                            msg.angle_min, msg.angle_increment)
        if out is None:
            return
        msg.ranges = [float(r) for r in out]
        self.pub_scan.publish(msg)

    def report(self):
        if self.inj.t_motion is None:
            self.get_logger().info(f'[{self.scenario}] waiting for the robot to move ...')
            return
        since = (self.last_t or self.inj.t_motion) - self.inj.t_motion
        state = 'ACTIVE' if self.inj.active(self.last_t or 0.0) else 'off'
        c = self.inj.counts
        self.get_logger().info(
            f'[{self.scenario}] {since:5.1f} s since motion, faults {state} | '
            f'odom changed={c["odom_changed"]} dropped={c["odom_dropped"]} outliers={c["odom_outliers"]} | '
            f'gyro changed={c["gyro_changed"]} dropped={c["gyro_dropped"]} outliers={c["gyro_outliers"]} | '
            f'scan changed={c["scan_changed"]} dropped={c["scan_dropped"]}')


def main(args=None):
    rclpy.init(args=args)
    node = FaultInjectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()