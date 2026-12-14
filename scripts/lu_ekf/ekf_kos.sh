#!/usr/bin/env bash
# EKF'yi bir girdi kaydı üzerinde çalıştırır (container'da). Kayıt kendi zaman damgalarıyla oynatılır (--clock, use_sim_time),
# statik TF citrusfarm_tf.launch.py'den (zed_imu_govde=true), çıktı /ekf/odom kaydedilir.
# Kullanım: ekf_kos.sh <girdi kaydı> <çıktı kaydı> [hız=4]
source /opt/ros/humble/setup.bash
source /app/ros_ws/install/setup.bash
set -u
GIRDI=$1; CIKTI=$2; HIZ=${3:-4}
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-77}
[ -e "$CIKTI" ] && { echo "$CIKTI zaten var"; exit 1; }
mkdir -p "$(dirname "$CIKTI")"
setsid ros2 launch sensor_system citrusfarm_tf.launch.py zed_imu_govde:=true use_sim_time:=true > "$CIKTI.tf.log" 2>&1 &
TF=$!
setsid ros2 run robot_localization ekf_node --ros-args -r __node:=ekf_lu --params-file /app/scripts/lu_ekf/ekf_lu.yaml \
  -r odometry/filtered:=/ekf/odom > "$CIKTI.ekf.log" 2>&1 &
EKF=$!
sleep 4
setsid ros2 bag record -s mcap -o "$CIKTI" /ekf/odom > "$CIKTI.record.log" 2>&1 &
REC=$!
sleep 4
echo "$(date +%T) oynatma başladı (hız $HIZ)"
ros2 bag play "$GIRDI" --clock 400 --rate "$HIZ" > "$CIKTI.play.log" 2>&1
echo "$(date +%T) oynatma bitti"
sleep 3
kill -INT -- -$REC 2>/dev/null; sleep 3
kill -INT -- -$EKF -$TF 2>/dev/null; sleep 2
kill -KILL -- -$REC -$EKF -$TF 2>/dev/null
wait 2>/dev/null
echo "bitti: $CIKTI"
