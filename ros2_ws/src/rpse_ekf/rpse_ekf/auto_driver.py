"""
auto_driver.py - Drives the robot by itself, the same way every run (Session 16).

Replaces teleop for experiments. Sends /cmd_vel from a scripted profile (drive_profiles.py:
'straight' or 'weave') at 20 Hz in simulation time, then stops the robot and exits, so a
batch script knows the run is over.

/cmd_vel type: TurtleBot3 on Jazzy uses geometry_msgs/TwistStamped, older setups use
Twist. The node waits until Gazebo's bridge has created /cmd_vel and uses whichever type
it has, so it works in both cases.

Run (Gazebo already started):
  ros2 run rpse_ekf auto_driver --ros-args -p use_sim_time:=true -p profile:=weave
"""
import os
import sys

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TwistStamped

# Use the drive profiles from the main project's src/ folder
RPSE_SRC = os.path.expanduser('~/projects/robust-perception-state-estimation/src')
sys.path.insert(0, RPSE_SRC)
from drive_profiles import command, total_time  # noqa: E402


class AutoDriver(Node):
    def __init__(self):
        super().__init__('auto_driver')
        self.declare_parameter('profile', 'weave')
        self.profile = self.get_parameter('profile').value
        command(self.profile, 0.0)                    # stops at once if the name is wrong
        self.pub = None
        self.stamped = None
        self.t0 = None
        self.done = False
        self.last_report = -1
        self.create_timer(0.05, self.tick)            # 20 Hz (sim time)
        self.get_logger().info(f'Auto driver: profile "{self.profile}", {total_time():.0f} s; '
                               'waiting for /cmd_vel and the simulation clock ...')

    def find_cmd_vel(self):
        for name, types in self.get_topic_names_and_types():
            if name == '/cmd_vel' and types:
                return types[0]
        return None

    def send(self, v, w):
        if self.stamped:
            msg = TwistStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.twist.linear.x, msg.twist.angular.z = v, w
        else:
            msg = Twist()
            msg.linear.x, msg.angular.z = v, w
        self.pub.publish(msg)

    def tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now <= 0.0:                               # no /clock yet
            return
        if self.pub is None:
            kind = self.find_cmd_vel()
            if kind is None:
                return
            self.stamped = kind.endswith('TwistStamped')
            self.pub = self.create_publisher(TwistStamped if self.stamped else Twist, '/cmd_vel', 10)
            self.get_logger().info(f'/cmd_vel is {kind}; starting')
            return
        if self.t0 is None:
            self.t0 = now
        t = now - self.t0
        cmd = command(self.profile, t)
        if cmd is None:
            for _ in range(5):
                self.send(0.0, 0.0)                  # make sure the robot stops
            self.get_logger().info('Drive finished, robot stopped')
            self.done = True
            return
        self.send(*cmd)
        if int(t) % 5 == 0 and int(t) != self.last_report:
            self.last_report = int(t)
            self.get_logger().info(f't={t:4.1f} s  v={cmd[0]:.3f} m/s  omega={cmd[1]:+.3f} rad/s')


def main(args=None):
    rclpy.init(args=args)
    node = AutoDriver()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
