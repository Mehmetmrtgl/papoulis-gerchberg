#!/usr/bin/env bash
# KITTI birikim pozları: final yöntemin EKF'si (robot_localization, config/kitti_ekf_oxts.yaml) bir dizide, çevrimdışı
# (container'da, ayrı ROS_DOMAIN_ID). Girdi ve kayıt k_ekf_girdi.py. Çıktı /kitti/ekf/<dizi>.tum (imu_link pozu).
# Kullanım (ana makinede): scripts/kitti/k_ekf_kos.sh <dizi> [hız=4] [ara_hz=100; 0 = eşzamanlı 10 Hz] [çıktı]
set -u
D=$1; HIZ=${2:-4}; ARA=${3:-100}; CIK=${4:-/kitti/ekf/$D.tum}
docker exec -e ROS_DOMAIN_ID=78 pg_claude bash -lc "
if pgrep -f \"^/opt/ros/humble/lib/robot_localization/ekf_node.*ekf_kitti\" > /dev/null; then echo \"önceki EKF düğümü hâlâ açık, durdu\"; exit 1; fi
source /opt/ros/humble/setup.bash; source /app/ros_ws/install/setup.bash
mkdir -p /kitti/ekf
setsid ros2 run robot_localization ekf_node --ros-args -r __node:=ekf_kitti \
  --params-file /app/ros_ws/src/sensor_system/config/kitti_ekf_oxts.yaml \
  -r odometry/filtered:=/ekf_kitti/odom > $CIK.ekf.log 2>&1 &
EKF=\$!
nice -n 5 python3 -I /app/scripts/kitti/k_ekf_girdi.py $D $CIK --hiz $HIZ --ara_hz $ARA 2>&1 | tee $CIK.girdi.log
kill -INT -- -\$EKF; sleep 2; kill -- -\$EKF 2>/dev/null; sleep 1
if pgrep -f \"^/opt/ros/humble/lib/robot_localization/ekf_node.*ekf_kitti\" > /dev/null; then echo \"EKF düğümü kapanmadı\"; exit 1; fi; true"
