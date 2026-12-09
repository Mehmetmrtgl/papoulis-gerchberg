import math

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import os
from ament_index_python.packages import get_package_share_directory


config_path = os.path.join(
    get_package_share_directory('sensor_system'),
    'config',
)

ekf_path = os.path.join(config_path, 'ekf.yaml')
navsat_path = os.path.join(config_path, 'navsat.yaml')

print(ekf_path)
print(navsat_path)

def generate_launch_description():
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation time (set true for bag playback with --clock).'
    )
    use_sim_time = LaunchConfiguration('use_sim_time')

    return LaunchDescription([
        use_sim_time_arg,

        # 1) Adapter: Ins -> Imu + Fix
        Node(
            package='sensor_system',
            executable='arnav_imu_combiner',
            name='ins_adapter',
            output='screen',
            parameters=[{
                'ins_topic': '/ArdicLabs/Arnav/Gnss_Ins_data',
                'rtk_topic': '/arnav/rtk',
                'imu_topic': '/ins/imu',
                'fix_topic': '/ins/fix',
                'rtk_fix_topic': '/rtk/fix',
                'imu_frame_id': 'arnav_link',
                'fix_frame_id': 'gps_link',
                'rpy_is_ned': True,
                'yaw_offset_rad': 0.0, #-20 * math.pi / 180,
                'imu_orientation_stddev_rad': 0.05,
                'imu_angular_velocity_stddev_rad_s': 0.01,
                'imu_linear_accel_stddev_m_s2': 0.1,
                'gps_position_stddev_m': 3.0,
                'use_sim_time': use_sim_time,
                'time_offset_sec': 6.0,
            }],
        ),

        # 2) navsat_transform: Fix + IMU -> /odometry/gps
        Node(
            package='robot_localization',
            executable='navsat_transform_node',
            name='navsat_transform',
            output='screen',
            parameters=[navsat_path, {'use_sim_time': use_sim_time}],
            remappings=[
                ('imu', '/ins/imu'),
                ('gps/fix', '/rtk/fix'),
                ('odometry/filtered', '/odometry/filtered'),
                ('odometry/gps', '/odometry/gps'),
            ],
        ),

        # 3) EKF: IMU + odometry/gps -> /odometry/filtered
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[ekf_path, {'use_sim_time': use_sim_time}],
            remappings=[
                ('/odometry/filtered', '/odometry/filtered'),
            ],
        ),

        Node(
            package='sensor_system',
            executable='odom_child_frame_fixer',
            name='odom_child_frame_fixer',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
        ),
    ])
