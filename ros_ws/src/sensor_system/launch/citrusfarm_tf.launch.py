"""CitrusFarm (Jackal) sensörleri arasındaki sabit dönüşümler.

Değerler veri setinin kalibrasyonundan; tezin ROS 1 hattındaki all.launch ile birebir aynı.
Zincir: base_link -> velodyne -> flir_blackfly -> zed2i_base_link -> zed2i_left_camera_optical_frame
RTAB-Map görsel odometrisi base_link'te çalışır, bu yüzden kameraya giden zincir gerekiyor.

ZED IMU'su (zed2i_imu_link, argüman zed_imu_govde):
  Zincirdeki zed2i_base_link kameranın optik kuralında (z ileri, x sağ, y aşağı): velodyne -> flir_blackfly
  optik çerçeveye döndürüyor, flir_blackfly -> zed2i_base_link ise neredeyse birim. Kayıttaki IMU verisi
  (/zed2i/zed_node/imu/data, çerçevesi zed2i_imu_link) ise ROS gövde kuralında (x ileri, y sol, z yukarı):
  duruyorken ivmeölçer +z'de ~9.8 m/s² ölçüyor.
  false (varsayılan, tezdeki ve önceki davranış): zed2i_imu_link zed2i_base_link'le aynı. IMU'nun +z'si
    base_link'in +x'ine (ileri) düşer; RTAB-Map'e göre yerçekimi ileriyi gösterir.
  true: zed2i_imu_link gövde kuralında, optik çerçeveye göre yalnız dönmüş: x_imu = z_opt, y_imu = -x_opt,
    z_imu = -y_opt. Kayıtta fabrika kamera-IMU dönüşümü yok (topic'ler arasında /tf_static ya da
    left_cam_imu_transform yok, zed_settings/*.conf'ta IMU bölümü yok); öteleme 0 alınır ve IMU eksenlerinin
    kameranın gövde eksenlerine tam paralel olduğu varsayılır. Denetim: scripts/imu_kontrol.py.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.conditions import IfCondition, UnlessCondition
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
    ("zed2i_rgb_left", "zed2i_rgb_right", 0.1198, -0.0003, -0.0046, 0.0013, 0.0013, 0.0000, 1.0000),
    ("zed2i_rgb_right", "flir_adk", 0.0251, -0.0948, -0.0203, 0.0026, -0.0032, 0.0059, 1.0000),
    ("flir_adk", "mapir", -0.1608, -0.0046, -0.0138, 0.0028, 0.0186, -0.0094, 0.9998),
]
# zed2i_base_link -> zed2i_imu_link, zed_imu_govde'ye göre biri yayınlanır.
ZED_IMU_OPTIK = ("zed2i_base_link", "zed2i_imu_link", 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0)
ZED_IMU_GOVDE = ("zed2i_base_link", "zed2i_imu_link", 0.0, 0.0, 0.0, 0.5, -0.5, 0.5, 0.5)


def _tf(parent, child, x, y, z, qx, qy, qz, qw, use_sim_time, condition=None):
    return Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name=f"tf_{parent}_to_{child}",
        arguments=["--x", str(x), "--y", str(y), "--z", str(z),
                   "--qx", str(qx), "--qy", str(qy), "--qz", str(qz), "--qw", str(qw),
                   "--frame-id", parent, "--child-frame-id", child],
        parameters=[{"use_sim_time": use_sim_time}],
        condition=condition,
    )


def generate_launch_description():
    use_sim_time = ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)
    govde = LaunchConfiguration("zed_imu_govde")
    nodes = [
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("zed_imu_govde", default_value="false",
                              description="true: zed2i_imu_link gövde kuralında (z yukarı); false: optik çerçeveyle aynı"),
        LogInfo(msg=["[citrusfarm_tf] zed_imu_govde = ", govde]),
    ]
    for t in TRANSFORMS:
        nodes.append(_tf(*t, use_sim_time))
    nodes.append(_tf(*ZED_IMU_OPTIK, use_sim_time, condition=UnlessCondition(govde)))
    nodes.append(_tf(*ZED_IMU_GOVDE, use_sim_time, condition=IfCondition(govde)))
    return LaunchDescription(nodes)
