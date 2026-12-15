from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    # [sfitc_tez değişikliği] pc_history_size (tezdeki H) ve odom_topic launch argümanı yapıldı.
    # Varsayılanlar, tezdeki uçtan uca hattın değerleri (H=3, /odometry/filtered).
    return LaunchDescription([
        DeclareLaunchArgument('pc_history_size', default_value='3',
                              description='Kayan penceredeki LiDAR taraması sayısı (tezdeki H).'),
        DeclareLaunchArgument('odom_topic', default_value='/odometry/filtered'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        # [lu-lidar-ofset] LiDAR'ın base_link'e göre konumu (m); 0 0 0: yok sayılır (önceki davranış).
        DeclareLaunchArgument('lidar_offset_x', default_value='0.0'),
        DeclareLaunchArgument('lidar_offset_y', default_value='0.0'),
        DeclareLaunchArgument('lidar_offset_z', default_value='0.0'),
        # [lu-nokta-siniri] tarama başına en çok nokta; 0: ilk taramanın boyu (önceki davranış)
        DeclareLaunchArgument('max_points_per_scan', default_value='0'),
        # [gorsel-deney] aynı anda ikinci bir LU zinciri için düğüm adı ve çıkış konusu; varsayılanlar önceki değerler.
        DeclareLaunchArgument('node_name', default_value='point_cloud_transformer_cpp'),
        DeclareLaunchArgument('cumulative_origin_topic', default_value='/cumulative_origin_point_cloud'),
        # [cozunurluk] giriş taraması konusu (halka süzgecinin çıktısı için); varsayılan önceki sabit değer.
        DeclareLaunchArgument('pc_topic', default_value='/velodyne_points'),
        Node(
            package="sfitc_cpp",
            executable="lu",
            name=LaunchConfiguration('node_name'),
            output="screen",
            parameters=[{
                "pc_history_size": ParameterValue(LaunchConfiguration('pc_history_size'), value_type=int),
                "pc_topic": LaunchConfiguration('pc_topic'),
                "odom_topic": LaunchConfiguration('odom_topic'),
                "publish_transformed": False,
                "publish_cumulative": False,
                "publish_cumulative_origin": True,
                "point_cloud_transformed": "/transformed_point_cloud",
                "point_cloud_cumulative": "/cumulative_point_cloud",
                "point_cloud_cumulative_origin": LaunchConfiguration('cumulative_origin_topic'),
                "sync_queue_size": 10,
                "slop_sec": 0.1,
                "pub_reliability": "reliable",  # or "reliable"
                "use_sim_time": ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
                "lidar_offset_x": ParameterValue(LaunchConfiguration('lidar_offset_x'), value_type=float),
                "lidar_offset_y": ParameterValue(LaunchConfiguration('lidar_offset_y'), value_type=float),
                "lidar_offset_z": ParameterValue(LaunchConfiguration('lidar_offset_z'), value_type=float),
                "max_points_per_scan": ParameterValue(LaunchConfiguration('max_points_per_scan'), value_type=int),
            }]
        )
    ])
