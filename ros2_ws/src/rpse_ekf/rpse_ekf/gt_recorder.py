"""
gt_recorder.py - Records ground truth, /odom and /ekf/odom together (Session 10).

Ground truth comes from Gazebo via ros_gz_bridge on /ground_truth/poses
(tf2_msgs/TFMessage). The bridge drops the model names and timestamps, so:
  - the robot is the first entry (index 0 = 'burger', checked with gz topic echo)
  - the latest true pose is used whenever the EKF publishes (sim time).
One CSV row is written for every /ekf/odom message (50 Hz in sim time).
"""
import csv
import math
import os
from datetime import datetime

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage
from std_msgs.msg import Bool


def yaw_from_quat(q):
    """Heading angle (rad) from a quaternion (rotation about the vertical axis)."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class GtRecorder(Node):
    def __init__(self):
        super().__init__('gt_recorder')
        default_dir = os.path.expanduser(
            '~/projects/robust-perception-state-estimation/experiments/results')
        self.declare_parameter('out_dir', default_dir)
        self.declare_parameter('run_name', datetime.now().strftime('ros_run_%Y%m%d_%H%M%S'))
        self.declare_parameter('gt_index', 0)          # entry 0 = the robot ('burger')

        out_dir = self.get_parameter('out_dir').value
        run_name = self.get_parameter('run_name').value
        self.gt_index = self.get_parameter('gt_index').value

        os.makedirs(out_dir, exist_ok=True)
        self.path = os.path.join(out_dir, f'{run_name}.csv')
        self.file = open(self.path, 'w', newline='')
        self.writer = csv.writer(self.file)
        self.writer.writerow(['t', 'gt_x', 'gt_y', 'gt_theta',
                              'odom_x', 'odom_y', 'odom_theta',
                              'ekf_x', 'ekf_y', 'ekf_theta',
                              'scan_t', 'scan_x', 'scan_y', 'scan_theta',
                              'fused_x', 'fused_y', 'fused_theta',
                              'rl_x', 'rl_y', 'rl_theta', 'rlf_x', 'rlf_y', 'rlf_theta',
                              'fault_active'])
        self.gt = None          # latest (x, y, theta) of each source
        self.odom = None
        self.scan = (math.nan,) * 4  # (t, x, y, theta) of the latest /scan_odom
        self.fused = (math.nan,) * 3  # (x, y, theta) of the latest /ekf_fused/odom
        self.rl = (math.nan,) * 3     # latest /rl/odom (robot_localization, wheels + gyro)
        self.rlf = (math.nan,) * 3    # latest /rl_fused/odom (robot_localization + LiDAR)
        self.fault = 0                # 1 while the fault injector's window is on (Session 14)
        self.rows = 0

        self.create_subscription(TFMessage, '/ground_truth/poses', self.on_gt, 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(Odometry, '/ekf/odom', self.on_ekf, 10)
        self.create_subscription(Odometry, '/scan_odom', self.on_scan_odom, 10)
        self.create_subscription(Odometry, '/ekf_fused/odom', self.on_fused, 10)
        self.create_subscription(Odometry, '/rl/odom', self.on_rl, 10)
        self.create_subscription(Odometry, '/rl_fused/odom', self.on_rlf, 10)
        self.create_subscription(Bool, '/fault_active', self.on_fault, 10)
        self.create_timer(2.0, self.report)
        self.get_logger().info(f'Recording to {self.path}')

    def on_gt(self, msg):
        if len(msg.transforms) <= self.gt_index:
            return
        tr = msg.transforms[self.gt_index].transform
        self.gt = (tr.translation.x, tr.translation.y, yaw_from_quat(tr.rotation))

    def on_odom(self, msg):
        p = msg.pose.pose
        self.odom = (p.position.x, p.position.y, yaw_from_quat(p.orientation))

    def on_scan_odom(self, msg):
        p = msg.pose.pose
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.scan = (t, p.position.x, p.position.y, yaw_from_quat(p.orientation))

    def on_fused(self, msg):
        p = msg.pose.pose
        self.fused = (p.position.x, p.position.y, yaw_from_quat(p.orientation))

    def on_rl(self, msg):
        p = msg.pose.pose
        self.rl = (p.position.x, p.position.y, yaw_from_quat(p.orientation))

    def on_rlf(self, msg):
        p = msg.pose.pose
        self.rlf = (p.position.x, p.position.y, yaw_from_quat(p.orientation))

    def on_fault(self, msg):
        self.fault = int(msg.data)

    def on_ekf(self, msg):
        if self.gt is None or self.odom is None:      # wait until all three have arrived
            return
        p = msg.pose.pose
        ekf = (p.position.x, p.position.y, yaw_from_quat(p.orientation))
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.writer.writerow([f'{t:.3f}'] + [f'{v:.5f}' for v in self.gt + self.odom + ekf]
                             + [f'{self.scan[0]:.3f}'] + [f'{v:.5f}' for v in self.scan[1:]]
                             + [f'{v:.5f}' for v in self.fused + self.rl + self.rlf]
                             + [str(self.fault)])
        self.rows += 1
        if self.rows % 50 == 0:
            self.file.flush()                          # save to disk regularly

    def report(self):
        if self.gt is None:
            self.get_logger().info('waiting for /ground_truth/poses ...')
        else:
            self.get_logger().info(
                f'rows={self.rows} | true x={self.gt[0]:.3f} y={self.gt[1]:.3f} '
                f'theta={math.degrees(self.gt[2]):.1f} deg')

    def close(self):
        self.file.flush()
        self.file.close()
        print(f'Saved {self.rows} rows to {self.path}')


def main(args=None):
    rclpy.init(args=args)
    node = GtRecorder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()