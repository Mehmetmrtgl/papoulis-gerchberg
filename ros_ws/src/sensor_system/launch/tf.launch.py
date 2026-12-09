from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import math

TF = [
    {'name': 'transform_map_to_odom', 'arguments': [
        '0', '0', '0',  # x y z
        '0', '0', '0', '1',  # qx qy qz qw
        'map', 'odom'  # parent, child
    ]},
    {'name': 'transform_base_link_to_arnav_ins_link', 'arguments': [
        '-0.0400', '-0.0400', '0.0000',
        '0.0000', '0.0000', '0.0000', '1.0000',
        # '0.5', '-0.5', '-0.5', '0.5',
        # '0.7071068', '0.0000', '0.0000', '-0.7071068',
        # '0.0000000', '0.7071068', '0.7071068', '0.0000000',
        # '0.0000000', '0.7071068', '0.0000000', '0.7071068',
        # '0.0000', '1.0000', '0.0000', '0.0000',  # 180° about Y
        'base_link', 'arnav_link'
    ]},
    {'name': 'transform_base_link_to_xsens_link', 'arguments': [
        '0.0500', '0.0200', '0.0200',
        '0.0000', '0.0000', '0.0000', '1.0000',
        # '0.0000', '0.0000', '-0.7071068', '0.7071068',  # -90° about Z
        'base_link', 'imu_link'
    ]},
    {'name': 'transform_base_link_to_arnav_gps_link', 'arguments': [
        '-0.2000', '-0.5000', '0.0000',
        '0.0000', '0.0000', '0.0000', '1.0000',
        'base_link', 'gps_link'
    ]},
    {'name': 'transform_base_link_to_velodyne', 'arguments': [
        '0.0500', '0.0000', '0.0100',
        # '0.0000', '0.0000', '0.0000', '1.0000',
        '-0.0800', '0.0000', '0.0000',
        'base_link', 'velodyne'
    ]},
    {'name': 'transform_base_link_to_zed_camera_link', 'arguments': [
        '0.0500', '0.0000', '0.0500',
        '0.0000', '0.0000', '0.0000', '1.0000',
        'base_link', 'zed_camera_link'
    ]},
    # [sfitc_tez değişikliği] zed_camera_link altındaki ZED iç frame'leri (camera_center,
    # left_camera_frame, optik frame) buradan kaldırıldı. Birim dönüşümle tanımlıydılar ve
    # adları wrapper v5.5'tekilerle uyuşmuyordu. Artık zed_camera.launch.py'nin URDF'i
    # (publish_urdf:=true) yayınlıyor.
]


def generate_launch_description():
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation time'
    )

    use_sim_time = LaunchConfiguration('use_sim_time')

    if use_sim_time:
        print('\n\n\tUsing sim time')

    static_tf_list = []

    for item in TF:
        node_name = item.get('name')
        node_args = item.get('arguments')

        print(node_name, node_args)

        static_tf_list.append(Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name=node_name,
            arguments=node_args,
            parameters=[{
                'use_sim_time': use_sim_time,
            }]
        ))

    return LaunchDescription([use_sim_time_arg, *static_tf_list])
