"""
gt_recorder.py - Records ground truth and every estimate together in one CSV
(Session 10; scan Session 11; fused EKF Session 12; robot_localization Session 13;
fault_active Session 14; fault-aware EKFs and their fault flags Session 15).

Ground truth comes from Gazebo via ros_gz_bridge on /ground_truth/poses
(tf2_msgs/TFMessage). The bridge drops the model names and timestamps, so:
  - the robot is the first entry (index 0 = 'burger', checked with gz topic echo)
  - the latest true pose is used whenever the EKF publishes (sim time).
One CSV row is written for every /ekf/odom message (50 Hz in sim time); each other column
holds the latest value of its topic (nan / 0 until the topic has published).
/scan_odom arrives only ~4-10 times a second, so its own timestamp (scan_t) is stored too;
the analysis compares it with the ground truth at exactly that time.

Session 15 rewrite: the extra estimators are listed once in POSES, and Ctrl + C now exits
quietly (the data is saved first; the RuntimeError of earlier sessions is caught).
"""
import csv
import math
import os
from datetime import datetime

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Int32
from tf2_msgs.msg import TFMessage

# Extra pose estimates: CSV column prefix -> topic (columns <prefix>_x, _y, _theta)
POSES = {
    'fused': '/ekf_fused/odom',
    'rl': '/rl/odom',
    'rlf': '/rl_fused/odom',
    'fa': '/ekf_fa/odom',
    'faf': '/ekf_fa_fused/odom',
}
# Integer status topics: CSV column -> (message type, topic)
STATUS = {
    'fault_active': (Bool, '/fault_active'),          # Session 14: injected fault on/off
    'fa_flags': (Int32, '/ekf_fa/faults'),            # Session 15: what the FA EKF detected
    'faf_flags': (Int32, '/ekf_fa_fused/faults'),
}


def yaw_from_quat(q):
    """Heading angle (rad) from a quaternion (rotation about the vertical axis)."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def pose_of(msg):
    p = msg.pose.pose
    return (p.position.x, p.position.y, yaw_from_quat(p.orientation))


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
        header = ['t', 'gt_x', 'gt_y', 'gt_theta', 'odom_x', 'odom_y', 'odom_theta',
                  'ekf_x', 'ekf_y', 'ekf_theta', 'scan_t', 'scan_x', 'scan_y', 'scan_theta']
        for prefix in POSES:
            header += [f'{prefix}_x', f'{prefix}_y', f'{prefix}_theta']
        header += list(STATUS)
        self.writer.writerow(header)

        self.gt = None                                  # latest (x, y, theta)
        self.odom = None
        self.scan = (math.nan,) * 4                     # (t, x, y, theta) of the latest /scan_odom
        self.poses = {k: (math.nan,) * 3 for k in POSES}
        self.status = {k: 0 for k in STATUS}
        self.rows = 0

        self.create_subscription(TFMessage, '/ground_truth/poses', self.on_gt, 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(Odometry, '/ekf/odom', self.on_ekf, 10)
        self.create_subscription(Odometry, '/scan_odom', self.on_scan_odom, 10)
        for prefix, topic in POSES.items():
            self.create_subscription(Odometry, topic,
                                     lambda msg, k=prefix: self.poses.__setitem__(k, pose_of(msg)), 10)
        for col, (msg_type, topic) in STATUS.items():
            self.create_subscription(msg_type, topic,
                                     lambda msg, k=col: self.status.__setitem__(k, int(msg.data)), 10)
        self.create_timer(2.0, self.report)
        self.get_logger().info(f'Recording to {self.path}')

    def on_gt(self, msg):
        if len(msg.transforms) <= self.gt_index:
            return
        tr = msg.transforms[self.gt_index].transform
        self.gt = (tr.translation.x, tr.translation.y, yaw_from_quat(tr.rotation))

    def on_odom(self, msg):
        self.odom = pose_of(msg)

    def on_scan_odom(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.scan = (t,) + pose_of(msg)

    def on_ekf(self, msg):
        if self.gt is None or self.odom is None:      # wait until all three have arrived
            return
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        row = [f'{t:.3f}'] + [f'{v:.5f}' for v in self.gt + self.odom + pose_of(msg)]
        row += [f'{self.scan[0]:.3f}'] + [f'{v:.5f}' for v in self.scan[1:]]
        for prefix in POSES:
            row += [f'{v:.5f}' for v in self.poses[prefix]]
        row += [self.status[k] for k in STATUS]
        self.writer.writerow(row)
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
    except (KeyboardInterrupt, ExternalShutdownException, RuntimeError):
        pass       # Ctrl + C; the RuntimeError is a message arriving while ROS shuts down
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
