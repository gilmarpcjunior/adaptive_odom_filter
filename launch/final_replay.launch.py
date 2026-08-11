"""Authoritative final replay graph.

The bag player is intentionally kept outside this launch file so the shell
entry point can exclude the recorded, incorrect ``/odom`` before playback.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    mode = LaunchConfiguration("mode")
    config = LaunchConfiguration("config_path")
    corrected_topic = LaunchConfiguration("corrected_wheel_topic")
    use_wheel = LaunchConfiguration("use_wheel")
    use_imu = LaunchConfiguration("use_imu")
    use_lidar = LaunchConfiguration("use_lidar")

    return LaunchDescription([
        DeclareLaunchArgument("mode", default_value="adaptive_fusion"),
        DeclareLaunchArgument(
            "config_path",
            default_value=PathJoinSubstitution([
                FindPackageShare("adaptive_odom_filter"),
                "config",
                "adaptive_odom_filter_espeleo_stage1_base.yaml",
            ]),
        ),
        DeclareLaunchArgument("corrected_wheel_topic", default_value="/corrected_wheel/odom"),
        DeclareLaunchArgument("imu_topic", default_value="/livox/imu"),
        DeclareLaunchArgument("lidar_topic", default_value="/Odometry"),
        DeclareLaunchArgument("filter_output_topic", default_value="/filter_odom"),
        DeclareLaunchArgument("use_wheel", default_value="true"),
        DeclareLaunchArgument("use_imu", default_value="true"),
        DeclareLaunchArgument("use_lidar", default_value="true"),
        DeclareLaunchArgument("diagnostics_path", default_value=""),
        DeclareLaunchArgument("diagnostics_configuration_hash", default_value=""),
        Node(
            condition=IfCondition(use_wheel),
            package="adaptive_odom_filter",
            executable="corrected_wheel_odometry.py",
            name="corrected_wheel_odometry",
            output="screen",
            parameters=[{"output_topic": corrected_topic}],
        ),
        Node(
            package="adaptive_odom_filter",
            executable="adaptive_odom_filter_node",
            name="adaptive_odom_filter",
            output="screen",
            parameters=[
                config,
                {
                    "enableImu": ParameterValue(use_imu, value_type=bool),
                    "enableWheel": ParameterValue(use_wheel, value_type=bool),
                    "enableLidar": ParameterValue(use_lidar, value_type=bool),
                    "imu_topic": LaunchConfiguration("imu_topic"),
                    "lidar_odom_topic": LaunchConfiguration("lidar_topic"),
                    "wheel_odom_topic": corrected_topic,
                    "filter_odom_topic": LaunchConfiguration("filter_output_topic"),
                    "diagnostics_enabled": True,
                    "diagnostics_path": LaunchConfiguration("diagnostics_path"),
                    "diagnostics_configuration_hash": LaunchConfiguration("diagnostics_configuration_hash"),
                    "use_sim_time": True,
                },
            ],
        ),
    ])
