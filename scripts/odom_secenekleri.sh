# citrusfarm.yaml'ın her bölmesinde kaynak alınır (shell_command_before). ODOM_3DOF ve ODOM_F2M_YERCEKIMI
# ortam değişkenlerinden odometri komutlarına eklenecek parametre dosyalarını kurar. Dosyalar kolun kendi
# ayar dosyasından sonra verilir; ROS 2'de sonra gelen dosya aynı parametreyi ezer.
#   ODOM_EK_GORSEL : görsel kollar (rgbd_odometry: zed, pg)
#   ODOM_EK_ICP    : ICP kolları (icp_odometry: pg_derinlik, lidar, d_*)
# İki seçenek de kapalıyken (varsayılan) ikisi de boş; komutlar seçeneklerden önceki haliyle aynı.
_K=/app/ros_ws/src/sensor_system/config
ODOM_EK_GORSEL=""
ODOM_EK_ICP=""
if [ "${ODOM_F2M_YERCEKIMI:-false}" = true ]; then
    ODOM_EK_GORSEL="--params-file $_K/citrusfarm_odom_f2m_yercekimi.yaml"
fi
if [ "${ODOM_3DOF:-false}" = true ]; then
    ODOM_EK_ICP="--params-file $_K/citrusfarm_odom_3dof.yaml"
    ODOM_EK_GORSEL="$ODOM_EK_GORSEL $ODOM_EK_ICP"
fi
unset _K
