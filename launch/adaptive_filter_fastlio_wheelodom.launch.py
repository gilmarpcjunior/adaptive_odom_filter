from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    config_arg = DeclareLaunchArgument(
        'config_path',
        default_value=PathJoinSubstitution([
            FindPackageShare('adaptive_odom_filter'),
            'config', 'adaptive_filter_parameters.yaml'
        ]),
    )
    imu_arg   = DeclareLaunchArgument('imu',             default_value='/imu/data')
    lidar_arg = DeclareLaunchArgument('lidar_odom',      default_value='/Odometry')
    wheel_arg = DeclareLaunchArgument('wheel_odom',      default_value='/odom')
    out_arg   = DeclareLaunchArgument('filter_odom_out', default_value='/filter_odom')
    use_sim_time_arg = DeclareLaunchArgument('use_sim_time', default_value='true')
    use_imu_arg = DeclareLaunchArgument('use_imu', default_value='false')
    use_wheel_arg = DeclareLaunchArgument('use_wheel', default_value='true')
    use_lidar_arg = DeclareLaunchArgument('use_lidar', default_value='true')
    filter_freq_arg = DeclareLaunchArgument('filter_freq', default_value='l')
    wheel_vx_arg = DeclareLaunchArgument('wheel_use_vx', default_value='true')
    wheel_wz_arg = DeclareLaunchArgument('wheel_use_wz', default_value='true')
    diagnostics_enabled_arg = DeclareLaunchArgument('diagnostics_enabled', default_value='false')
    diagnostics_path_arg = DeclareLaunchArgument('diagnostics_path', default_value='')
    diagnostics_hash_arg = DeclareLaunchArgument('diagnostics_configuration_hash', default_value='')

    node = Node(
        package='adaptive_odom_filter',
        executable='adaptive_odom_filter_node',
        name='adaptive_odom_filter',
        output='screen',
        parameters=[
            LaunchConfiguration('config_path'),
            {
                'enableVisual': False,   # important: don’t wait for cameras
                'enableImu': ParameterValue(LaunchConfiguration('use_imu'), value_type=bool),
                'enableWheel': ParameterValue(LaunchConfiguration('use_wheel'), value_type=bool),
                'enableLidar': ParameterValue(LaunchConfiguration('use_lidar'), value_type=bool),
                'wheel_use_vx': ParameterValue(LaunchConfiguration('wheel_use_vx'), value_type=bool),
                'wheel_use_wz': ParameterValue(LaunchConfiguration('wheel_use_wz'), value_type=bool),
                'diagnostics_enabled': ParameterValue(LaunchConfiguration('diagnostics_enabled'), value_type=bool),
                'diagnostics_path': LaunchConfiguration('diagnostics_path'),
                'diagnostics_configuration_hash': LaunchConfiguration('diagnostics_configuration_hash'),
                'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
                'filterFreq': LaunchConfiguration('filter_freq'),
                'freq': 20.0,
                'imu_topic': LaunchConfiguration('imu'),
                'lidar_odom_topic': LaunchConfiguration('lidar_odom'),
                'wheel_odom_topic': LaunchConfiguration('wheel_odom'),
                'filter_odom_topic': LaunchConfiguration('filter_odom_out'),
            }
        ],
        remappings=[
            ('/imu/data',    LaunchConfiguration('imu')),
            ('/lidar_odom',  LaunchConfiguration('lidar_odom')),
            ('/odom',        LaunchConfiguration('wheel_odom')),
            ('/filter_odom', LaunchConfiguration('filter_odom_out')),
        ],
        arguments=['--ros-args', '--log-level', 'adaptive_odom_filter:=debug'],
    )

    return LaunchDescription([
        config_arg,
        imu_arg,
        lidar_arg,
        wheel_arg,
        out_arg,
        use_sim_time_arg,
        use_imu_arg,
        use_wheel_arg,
        use_lidar_arg,
        filter_freq_arg,
        wheel_vx_arg,
        wheel_wz_arg,
        diagnostics_enabled_arg,
        diagnostics_path_arg,
        diagnostics_hash_arg,
        node,
    ])
