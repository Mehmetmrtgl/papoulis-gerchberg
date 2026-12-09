"""CitrusFarm (Jackal) sensörleri arasındaki sabit dönüşümler.

Değerler veri setinin kalibrasyonundan; tezin ROS 1 hattındaki all.launch ile birebir aynı.
Zincir: base_link -> velodyne -> flir_blackfly -> zed2i_base_link -> zed2i_left_camera_optical_frame
RTAB-Map görsel odometrisi base_link'te çalışır, bu yüzden kameraya giden zincir gerekiyor.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# (ebeveyn, çocuk, x, y, z, qx, qy, qz, qw)
TRANSFORMS = [
    ("base_link", "velodyne", 0.0400, 0.0000, 0.3787, 0.0000, 0.0000, 0.0000, 1.0000),
    ("velodyne", "gps_rtk", -0.2200, 0.0000, 0.1530, 0.0000, 0.0000, 0.0000, 1.0000),
    ("velodyne", "flir_blackfly", 0.2178, 0.0049, -0.0645, 0.5076, -0.4989, 0.4960, -0.4974),
    ("flir_blackfly", "microstrain_link", -0.0061, 0.0157, -0.1895, 0.4987, 0.5050, -0.4987, 0.4977),
    ("flir_blackfly", "zed2i_base_link", -0.0663, 0.0956, -0.0161, 0.0020, -0.0081, 0.0031, 1.0000),
    ("zed2i_base_link", "zed2i_rgb_left", 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0),
    ("zed2i_base_link", "zed2i_left_camera_optical_frame", 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0),
    ("zed2i_base_link", "zed2i_imu_link", 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0),
    ("zed2i_rgb_left", "zed2i_rgb_right", 0.1198, -0.0003, -0.0046, 0.0013, 0.0013, 0.0000, 1.0000),
    ("zed2i_rgb_right", "flir_adk", 0.0251, -0.0948, -0.0203, 0.0026, -0.0032, 0.0059, 1.0000),
    ("flir_adk", "mapir", -0.1608, -0.0046, -0.0138, 0.0028, 0.0186, -0.0094, 0.9998),
]


def generate_launch_description():
    use_sim_time = ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)
    nodes = [DeclareLaunchArgument("use_sim_time", default_value="true")]
    for parent, child, x, y, z, qx, qy, qz, qw in TRANSFORMS:
        nodes.append(Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name=f"tf_{parent}_to_{child}",
            arguments=["--x", str(x), "--y", str(y), "--z", str(z),
                       "--qx", str(qx), "--qy", str(qy), "--qz", str(qz), "--qw", str(qw),
                       "--frame-id", parent, "--child-frame-id", child],
            parameters=[{"use_sim_time": use_sim_time}],
        ))
    return LaunchDescription(nodes)
