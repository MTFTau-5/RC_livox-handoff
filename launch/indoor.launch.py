"""Start mapping from Livox driver topics, or replay precomputed FAST-LIO2 outputs."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = FindPackageShare('rc_lixvo')
    use_sim = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    switches = {'local_icp_regularization': 'false', 'btc_coarse_registration': 'false',
                'frontend_health': 'false', 'btc_adaptive_corners': 'true',
                'loop_adaptive_covariance': 'false', 'loop_long_baseline_guard': 'false',
                'btc_post_icp_inliers': 'true'}
    return LaunchDescription([
        *(DeclareLaunchArgument(name, default_value=value) for name, value in switches.items()),
        DeclareLaunchArgument('frontend', default_value='true'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('external_imu', default_value='false'),
        DeclareLaunchArgument('global_odom_source', default_value='eskf'),
        DeclareLaunchArgument('load_map', default_value=''),
        DeclareLaunchArgument('stable_map_path', default_value=''),
        DeclareLaunchArgument('save_path', default_value='lixvo.map'),
        Node(package='fast_lio', executable='fastlio_mapping', output='screen',
             condition=IfCondition(LaunchConfiguration('frontend')),
             parameters=[PathJoinSubstitution([config, 'config', 'mid360_indoor.yaml']),
                         {'use_sim_time': use_sim}]),
        Node(package='rc_lixvo', executable='lixvo_node', output='screen',
             parameters=[PathJoinSubstitution([config, 'config', 'indoor.yaml']),
                         {'use_sim_time': use_sim,
                          **{name: ParameterValue(LaunchConfiguration(name), value_type=bool)
                             for name in switches},
                          'use_external_imu': ParameterValue(LaunchConfiguration('external_imu'), value_type=bool),
                          'global_odom_source': ParameterValue(LaunchConfiguration('global_odom_source'),
                                                               value_type=str),
                          'load_map': ParameterValue(LaunchConfiguration('load_map'), value_type=str),
                          'stable_map_path': ParameterValue(LaunchConfiguration('stable_map_path'), value_type=str),
                          'save_path': ParameterValue(LaunchConfiguration('save_path'), value_type=str)}])
    ])
