"""Explicit v2 replay graph with one filter and optional corrected-wheel producer."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    mode=LaunchConfiguration("mode")
    return LaunchDescription([
        DeclareLaunchArgument("mode", default_value="v2_fixed_fusion"),
        DeclareLaunchArgument("config_path", default_value=PathJoinSubstitution([FindPackageShare("adaptive_odom_filter"),"config","final_indoor_filter_v2_development.yaml"])),
        DeclareLaunchArgument("corrected_wheel_topic", default_value="/corrected_wheel/odom"),
        DeclareLaunchArgument("imu_topic", default_value="/livox/imu"),
        DeclareLaunchArgument("lidar_topic", default_value="/Odometry"),
        DeclareLaunchArgument("filter_output_topic", default_value="/filter_odom"),
        DeclareLaunchArgument("use_wheel", default_value="true"),
        DeclareLaunchArgument("use_imu", default_value="false"),
        DeclareLaunchArgument("use_lidar", default_value="true"),
        DeclareLaunchArgument("source_anchored_mode", default_value="false"),
        DeclareLaunchArgument("source_anchor_on_conflict", default_value="true"),
        DeclareLaunchArgument("diagnostics_path", default_value=""),
        DeclareLaunchArgument("build_identity", default_value="unknown"),
        DeclareLaunchArgument("launch_override", default_value=""),
        DeclareLaunchArgument("wheel_grid_period_sec", default_value="0.05"),
        DeclareLaunchArgument("wheel_max_channel_skew_sec", default_value="0.01"),
        DeclareLaunchArgument("wheel_max_channel_age_sec", default_value="0.06"),
        Node(condition=IfCondition(LaunchConfiguration("use_wheel")),package="adaptive_odom_filter",executable="corrected_wheel_odometry.py",name="corrected_wheel_odometry",output="screen",parameters=[{"output_topic":LaunchConfiguration("corrected_wheel_topic"),"sync_period_sec":ParameterValue(LaunchConfiguration("wheel_grid_period_sec"),value_type=float),"max_channel_skew_sec":ParameterValue(LaunchConfiguration("wheel_max_channel_skew_sec"),value_type=float),"max_channel_age_sec":ParameterValue(LaunchConfiguration("wheel_max_channel_age_sec"),value_type=float)}]),
        Node(package="adaptive_odom_filter",executable="adaptive_odom_filter_node",name="adaptive_odom_filter",output="screen",parameters=[LaunchConfiguration("config_path"),{"mode":mode,"enableWheel":ParameterValue(LaunchConfiguration("use_wheel"),value_type=bool),"enableLidar":ParameterValue(LaunchConfiguration("use_lidar"),value_type=bool),"use_imu":ParameterValue(LaunchConfiguration("use_imu"),value_type=bool),"source_anchored_mode":ParameterValue(LaunchConfiguration("source_anchored_mode"),value_type=bool),"source_anchor_on_conflict":True,"imu_topic":LaunchConfiguration("imu_topic"),"lidar_odom_topic":LaunchConfiguration("lidar_topic"),"wheel_odom_topic":LaunchConfiguration("corrected_wheel_topic"),"filter_odom_topic":LaunchConfiguration("filter_output_topic"),"diagnostics_enabled":True,"diagnostics_path":LaunchConfiguration("diagnostics_path"),"build_identity":LaunchConfiguration("build_identity"),"launch_override":LaunchConfiguration("launch_override"),"wheel_grid_period_sec":ParameterValue(LaunchConfiguration("wheel_grid_period_sec"),value_type=float),"wheel_max_channel_skew_sec":ParameterValue(LaunchConfiguration("wheel_max_channel_skew_sec"),value_type=float),"wheel_max_channel_age_sec":ParameterValue(LaunchConfiguration("wheel_max_channel_age_sec"),value_type=float),"use_sim_time":True}]),
    ])
