# citrusfarm.yaml'ın her bölmesinde kaynak alınır (shell_command_before). ODOM_3DOF, ODOM_F2M_YERCEKIMI ve
# ODOM_SIFIRLA ortam değişkenlerinden odometri komutlarına eklenecek parametreleri kurar. Dosyalar kolun kendi
# ayar dosyasından sonra verilir; ROS 2'de sonra gelen dosya aynı parametreyi ezer.
#   ODOM_EK_GORSEL : görsel kollar (rgbd_odometry: zed, pg)
#   ODOM_EK_ICP    : ICP kolları (icp_odometry: pg_derinlik, lidar, d_*)
# ODOM_SIFIRLA=N (N > 0): görsel kollarda Odom/ResetCountdown=N; N ardışık karede odometri hesaplanamazsa son başarılı
# pozdan yeniden başlar (boş ya da 0: verilmez, RTAB-Map varsayılanı 0, tezdeki gibi bir daha başlamaz).
# Seçenekler kapalıyken (varsayılan) ikisi de boş; komutlar seçeneklerden önceki haliyle aynı.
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
if [ -n "${ODOM_SIFIRLA:-}" ] && [ "${ODOM_SIFIRLA}" != 0 ]; then
    ODOM_EK_GORSEL="$ODOM_EK_GORSEL -p Odom/ResetCountdown:=\"${ODOM_SIFIRLA}\""
fi
unset _K
