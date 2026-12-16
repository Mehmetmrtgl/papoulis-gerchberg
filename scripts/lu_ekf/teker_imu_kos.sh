#!/usr/bin/env bash
# Tekerlek + Microstrain IMU EKF'sini bir dizide çevrimdışı çalıştırır (container'da). Ana bag'den yalnız tekerlek
# odometrisi oynatılır (--clock, use_sim_time); IMU'yu teker_imu_girdi.py ayrı bag'den /clock'a uyarak verir. Statik TF
# citrusfarm_tf.launch.py'den. Çıktı /ekf_ti/odom kaydedilir ve TUM'a yazılır (<çıktı>.tum).
# Kullanım: teker_imu_kos.sh <dizi: 01_13B_Jackal | 04_13D_Jackal> <çıktı kaydı> [hız=2]
source /opt/ros/humble/setup.bash
source /app/ros_ws/install/setup.bash
set -u
DIZI=$1; CIKTI=$2; HIZ=${3:-2}
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-77}
[ -e "$CIKTI" ] && { echo "$CIKTI zaten var"; exit 1; }
mkdir -p "$(dirname "$CIKTI")"
setsid ros2 launch sensor_system citrusfarm_tf.launch.py zed_imu_govde:=true use_sim_time:=true > "$CIKTI.tf.log" 2>&1 &
TF=$!
setsid python3 /app/scripts/lu_ekf/teker_imu_girdi.py --ros-args -p use_sim_time:=true \
  -p imu_bag:=/citrus/${DIZI}_microstrain -p dizi:=$DIZI > "$CIKTI.girdi.log" 2>&1 &
GI=$!
setsid ros2 run robot_localization ekf_node --ros-args -r __node:=ekf_ti \
  --params-file /app/ros_ws/src/sensor_system/config/citrusfarm_ekf_teker_imu.yaml \
  -r odometry/filtered:=/ekf_ti/odom > "$CIKTI.ekf.log" 2>&1 &
EKF=$!
sleep 5
setsid ros2 bag record -s mcap -o "$CIKTI" /ekf_ti/odom > "$CIKTI.record.log" 2>&1 &
REC=$!
sleep 4
echo "$(date +%T) oynatma başladı (hız $HIZ)"
ros2 bag play /citrus/$DIZI --topics /jackal_velocity_controller/odom --clock 100 --rate "$HIZ" \
  --disable-keyboard-controls > "$CIKTI.play.log" 2>&1
echo "$(date +%T) oynatma bitti"
sleep 3
kill -INT -- -$REC 2>/dev/null; sleep 3
kill -INT -- -$EKF -$GI -$TF 2>/dev/null; sleep 2
kill -KILL -- -$REC -$EKF -$GI -$TF 2>/dev/null
wait 2>/dev/null
python3 -I /app/scripts/lu_ekf/tum_yaz.py "$CIKTI" /ekf_ti/odom "$CIKTI.tum"
echo "bitti: $CIKTI"
