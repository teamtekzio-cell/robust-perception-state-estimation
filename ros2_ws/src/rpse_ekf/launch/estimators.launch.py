"""
estimators.launch.py - Starts every estimator and helper in one terminal (Session 13).

  bridge        Gazebo true pose -> /ground_truth/poses
  ekf_node      our EKF, wheels + gyro           -> /ekf/odom
  ekf_fused     our EKF, wheels + gyro + LiDAR   -> /ekf_fused/odom
  scan_matcher  LiDAR scan matching              -> /scan_odom
  cov_relay     same sensor variances for robot_localization -> /odom_cov, /imu_cov, /scan_odom_cov
  rl_ekf        robot_localization, wheels + gyro          -> /rl/odom
  rl_fused      robot_localization, wheels + gyro + LiDAR  -> /rl_fused/odom

Run (Gazebo already started):   ros2 launch rpse_ekf estimators.launch.py
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    rl_config = os.path.join(get_package_share_directory('rpse_ekf'), 'config',
                             'robot_localization.yaml')
    sim = {'use_sim_time': True}
    return LaunchDescription([
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='gt_bridge',
             arguments=['/world/default/dynamic_pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V'],
             remappings=[('/world/default/dynamic_pose/info', '/ground_truth/poses')],
             parameters=[sim]),
        Node(package='rpse_ekf', executable='ekf_node', name='ekf_node', parameters=[sim]),
        Node(package='rpse_ekf', executable='ekf_node', name='ekf_fused',
             parameters=[sim, {'use_scan': True, 'q_pos': 0.001, 'output_topic': '/ekf_fused/odom'}]),
        Node(package='rpse_ekf', executable='scan_matcher', name='scan_matcher', parameters=[sim]),
        Node(package='rpse_ekf', executable='cov_relay', name='cov_relay', parameters=[sim]),
        Node(package='robot_localization', executable='ekf_node', name='rl_ekf',
             parameters=[rl_config, sim], remappings=[('odometry/filtered', '/rl/odom')]),
        Node(package='robot_localization', executable='ekf_node', name='rl_fused',
             parameters=[rl_config, sim], remappings=[('odometry/filtered', '/rl_fused/odom')]),
    ])