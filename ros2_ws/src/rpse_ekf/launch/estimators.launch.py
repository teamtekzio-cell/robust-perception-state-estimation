"""
estimators.launch.py - Starts every estimator and helper in one terminal (Sessions 13-16).

  bridge          Gazebo true pose -> /ground_truth/poses
  ekf_node        our EKF, wheels + gyro           -> /ekf/odom
  ekf_fused       our EKF, wheels + gyro + LiDAR   -> /ekf_fused/odom
  ekf_fa          fault-aware EKF, wheels + gyro           -> /ekf_fa/odom, /ekf_fa/faults
  ekf_fa_fused    fault-aware EKF, wheels + gyro + LiDAR   -> /ekf_fa_fused/odom, /ekf_fa_fused/faults
  scan_matcher    LiDAR scan matching              -> /scan_odom
  cov_relay       same sensor variances for robot_localization
  rl_ekf          robot_localization, wheels + gyro          -> /rl/odom
  rl_fused        robot_localization, wheels + gyro + LiDAR  -> /rl_fused/odom
  fault_injector  (only with scenario:=<name>) /odom,/imu,/scan -> /odom_f,/imu_f,/scan_f;
                  every estimator then reads the faulty topics instead of the clean ones.

Run (Gazebo already started):
  ros2 launch rpse_ekf estimators.launch.py                         # no faults
  ros2 launch rpse_ekf estimators.launch.py scenario:=gyro_bias     # uses config/faults_gyro_bias.yaml
  ros2 launch rpse_ekf estimators.launch.py scenario:=outliers seed:=3   # Session 16: other random draw
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def make_nodes(context):
    share = get_package_share_directory('rpse_ekf')
    rl_config = os.path.join(share, 'config', 'robot_localization.yaml')
    scenario = LaunchConfiguration('scenario').perform(context)
    sim = {'use_sim_time': True}
    faulty = scenario != 'none'
    wheels_imu = [('/odom', '/odom_f'), ('/imu', '/imu_f')] if faulty else []
    lidar = [('/scan', '/scan_f')] if faulty else []

    nodes = [
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='gt_bridge',
             arguments=['/world/default/dynamic_pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V'],
             remappings=[('/world/default/dynamic_pose/info', '/ground_truth/poses')],
             parameters=[sim]),
        Node(package='rpse_ekf', executable='ekf_node', name='ekf_node',
             parameters=[sim], remappings=wheels_imu),
        Node(package='rpse_ekf', executable='ekf_node', name='ekf_fused',
             parameters=[sim, {'use_scan': True, 'q_pos': 0.001, 'output_topic': '/ekf_fused/odom'}],
             remappings=wheels_imu),
        # Session 15: fault-aware EKF, without and with the LiDAR
        Node(package='rpse_ekf', executable='ekf_node', name='ekf_fa',
             parameters=[sim, {'fault_aware': True, 'output_topic': '/ekf_fa/odom'}],
             remappings=wheels_imu),
        Node(package='rpse_ekf', executable='ekf_node', name='ekf_fa_fused',
             parameters=[sim, {'fault_aware': True, 'use_scan': True, 'q_pos': 0.0001,
                               'output_topic': '/ekf_fa_fused/odom'}],
             remappings=wheels_imu),
        Node(package='rpse_ekf', executable='scan_matcher', name='scan_matcher',
             parameters=[sim, {'guess_topic': '/ekf_fa/odom'}], remappings=lidar),
        Node(package='rpse_ekf', executable='cov_relay', name='cov_relay',
             parameters=[sim], remappings=wheels_imu),
        Node(package='robot_localization', executable='ekf_node', name='rl_ekf',
             parameters=[rl_config, sim], remappings=[('odometry/filtered', '/rl/odom')]),
        Node(package='robot_localization', executable='ekf_node', name='rl_fused',
             parameters=[rl_config, sim], remappings=[('odometry/filtered', '/rl_fused/odom')]),
    ]
    if faulty:
        fault_config = os.path.join(share, 'config', f'faults_{scenario}.yaml')
        params = [fault_config, sim]
        seed = int(LaunchConfiguration('seed').perform(context))
        if seed >= 0:                       # Session 16: repeats use different random draws
            params.append({'seed': seed})
        nodes.append(Node(package='rpse_ekf', executable='fault_injector', name='fault_injector',
                          parameters=params))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('scenario', default_value='none',
                              description='Fault scenario: none, wheel_slip, gyro_bias, scan_dropout, outliers'),
        DeclareLaunchArgument('seed', default_value='-1',
                              description='Random seed for the fault injector (-1: the one in the YAML)'),
        OpaqueFunction(function=make_nodes),
    ])
