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

Delayed scans (Session 12 finding): a scan pose arrives 0.1-0.25 s after the scan was taken
(ICP time). Using it as if it were "now" pulls the estimate back to where the robot was.
With scan_delay_comp (default on) the node keeps a ~1.6 s history of its own poses, looks up
where it thought it was at the scan's time, and moves the measurement forward by the motion
since then: z_now = compose(z, relative(pose_at_scan_time, pose_now)).

Session 15: with fault_aware:=true the node uses the fault-aware EKF (fault_aware_ekf.py)
instead, and also publishes its fault flags (std_msgs/Int32) on fault_topic. Two more copies:
  ekf_fa        (wheels + gyro)          -> /ekf_fa/odom,       /ekf_fa/faults
  ekf_fa_fused  (wheels + gyro + LiDAR)  -> /ekf_fa_fused/odom, /ekf_fa_fused/faults
                (q_pos 1e-4: the wheel-slip state now explains what q_pos used to absorb)
"""
import collections
import math
import os
import sys

import numpy as np
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import Int32

# Reuse the tested EKF from the main project (src/ekf.py) instead of copying it
RPSE_SRC = os.environ.get(
    'RPSE_SRC',
    os.path.expanduser('~/projects/robust-perception-state-estimation/src'))
sys.path.insert(0, RPSE_SRC)
from ekf import EKF  # noqa: E402
from fault_aware_ekf import FaultAwareEKF, describe  # noqa: E402
from icp import compose, relative  # noqa: E402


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
        self.declare_parameter('scan_delay_comp', True)   # move late scan poses forward to "now"
        # Session 15: fault-aware EKF
        self.declare_parameter('fault_aware', False)
        self.declare_parameter('fault_topic', '')          # default: output_topic with odom -> faults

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
        self.delay_comp = self.get_parameter('scan_delay_comp').value

        self.fault_aware = self.get_parameter('fault_aware').value
        if self.fault_aware:
            # The wheel-slip state needs an independent position, so only with the LiDAR
            self.ekf = FaultAwareEKF(q_pos=q_pos, estimate_wheel_bias=self.use_scan)
            fault_topic = (self.get_parameter('fault_topic').value
                           or output_topic.rsplit('/', 1)[0] + '/faults')
            self.pub_faults = self.create_publisher(Int32, fault_topic, 10)
            self.last_flags = 0
        else:
            self.ekf = EKF(q_pos=q_pos)
        self.last_t = None      # time of the last predict step (s)
        self.n_odom = 0         # counters, shown in the log
        self.n_imu = 0
        self.n_scan = 0
        self.history = collections.deque(maxlen=400)   # (t, [x, y, theta]): about 1.6 s at 250 msgs/s
        self.delay_sum = 0.0

        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(Imu, '/imu', self.on_imu, 50)
        if self.use_scan:
            self.create_subscription(Odometry, self.get_parameter('scan_topic').value,
                                     self.on_scan, 10)
        self.pub = self.create_publisher(Odometry, output_topic, 10)
        self.create_timer(2.0, self.report)
        self.get_logger().info(
            f'{"Fault-aware EKF" if self.fault_aware else "EKF"} node started -> {output_topic} '
            f'(scan fusion {"ON" if self.use_scan else "off"}, q_pos={q_pos}), using {RPSE_SRC}')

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
        self.history.append((self.last_t, self.ekf.s[:3].copy()))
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
        self.history.append((self.last_t, self.ekf.s[:3].copy()))

    def on_scan(self, msg):
        """LiDAR pose, taken at msg time but arriving late (ICP takes 0.1-0.25 s)."""
        t = stamp_to_sec(msg.header.stamp)
        p = msg.pose.pose
        q = p.orientation
        z = np.array([p.position.x, p.position.y,
                      math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))])
        if not np.all(np.isfinite(z)):
            return
        if self.last_t is not None and t > self.last_t:
            self.predict_to(t)                            # not late: just predict up to it
        elif self.delay_comp and self.history:
            # Late: where did we think we were at time t, and how far have we moved since?
            t_old, pose_old = min(self.history, key=lambda h: abs(h[0] - t))
            z = compose(z, relative(pose_old, self.ekf.s[:3]))
            self.delay_sum += self.last_t - t
        self.ekf.update_pose(z[0], z[1], z[2], self.R_scan)
        self.n_scan += 1

    # ---------- PUBLISH the estimate ----------
    def publish(self, stamp):
        x, y, th, v, w = self.ekf.s[:5]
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
        if self.fault_aware:
            flags = self.ekf.flags()
            self.pub_faults.publish(Int32(data=flags))
            if flags != self.last_flags:                 # log every change of fault state
                self.get_logger().warn(f'faults: {describe(flags)}')
                self.last_flags = flags

    def report(self):
        x, y, th = self.ekf.s[:3]
        delay = f' avg scan delay={1000 * self.delay_sum / self.n_scan:.0f} ms' if self.n_scan else ''
        self.get_logger().info(
            f'odom updates={self.n_odom} gyro updates={self.n_imu} scan updates={self.n_scan}{delay} | '
            f'x={x:.3f} y={y:.3f} theta={math.degrees(th):.1f} deg')
        if self.fault_aware:
            e = self.ekf
            self.get_logger().info(
                f'  gyro bias={e.s[5]:+.4f} rad/s wheel bias={e.s[6]:+.4f} m/s | '
                f'rejected {e.n_rejected} re-sync {e.n_resync} | {describe(e.flags())}')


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
