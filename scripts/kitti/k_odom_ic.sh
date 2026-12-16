#!/usr/bin/env bash
# KITTI odometri koşusu, container içinde (k_odom_kos.sh çağırır). Bir bag (/kitti/bag/<dizi>) oynatılır; her kol için
# CitrusFarm ayarıyla bir rgbd_odometry (citrusfarm_odom.yaml + Odom/ResetCountdown "1" = ODOM_SIFIRLA=1; RTAB-Map
# parametreleri metin, odom_secenekleri.sh gibi tırnaklı verilir), IMU yok
# (wait_imu_to_init false; OXTS yönelimi GPS destekli olduğu için verilmez). base_link = velo; base_link -> kitti_cam2
# statik TF kalibrasyondan. Kayıt k_odom_kayit.py -> /kitti/odom/<ad>/<kol>.tum.
# Kullanım: k_odom_ic.sh <dizi> <ad> <hız> <kol> [<kol> ...]   (KITTI_BAG başka bir bag verir)
source /opt/ros/humble/setup.bash
source /app/ros_ws/install/setup.bash
set -u
D=$1; AD=$2; HIZ=$3; shift 3; KOLLAR="$*"
O=/kitti/odom/$AD
BAG=${KITTI_BAG:-/kitti/bag/$D}
[ -e "$O/bitti" ] && { echo "$AD zaten koşulmuş"; exit 0; }
mkdir -p "$O"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-79}
ros2 daemon stop > /dev/null 2>&1; fastdds shm clean > /dev/null 2>&1
TF=$(python3 -I -c "
import sys; sys.path.insert(0, '/app/scripts/kitti'); import numpy as np, k_ortak as ko
T = np.linalg.inv(ko.kalibrasyon('$D')['T_cam2_velo']); q = ko.matris_quat(T[None, :3, :3])[0]
print(' '.join(f'{x:.9f}' for x in list(T[:3, 3]) + list(q)))")
read X Y Z QX QY QZ QW <<< "$TF"
PIDS=""
setsid ros2 run tf2_ros static_transform_publisher --x $X --y $Y --z $Z --qx $QX --qy $QY --qz $QZ --qw $QW \
  --frame-id base_link --child-frame-id kitti_cam2 --ros-args -p use_sim_time:=true > "$O/tf.log" 2>&1 &
PIDS="$PIDS $!"
for k in $KOLLAR; do
  setsid env FASTRTPS_DEFAULT_PROFILES_FILE=/app/docker/fastdds_kucuk.xml \
    ros2 run rtabmap_odom rgbd_odometry --ros-args -r __ns:=/rtabmap/$k \
    --params-file /app/ros_ws/src/sensor_system/config/citrusfarm_odom.yaml \
    -p 'Odom/ResetCountdown:="1"' -p wait_imu_to_init:=false -p use_sim_time:=true \
    -r rgb/image:=/kitti/image_02 -r depth/image:=/kitti/derinlik/$k -r rgb/camera_info:=/kitti/camera_info \
    > "$O/$k.odom.log" 2>&1 &
  PIDS="$PIDS $!"
done
setsid python3 -I /app/scripts/kitti/k_odom_kayit.py "$O" $KOLLAR > "$O/kayit.log" 2>&1 &
KAYIT=$!
# düğümler açılsın
for s in $(seq 1 60); do
  n=$(ros2 node list 2>/dev/null | grep -c "rgbd_odometry")
  [ "$n" -ge "$(echo $KOLLAR | wc -w)" ] && break
  sleep 2
done
echo "$(date +%T) $AD: $n odometri düğümü açık; oynatma (hız $HIZ)"
if [ "$n" -lt "$(echo $KOLLAR | wc -w)" ]; then
  echo "$(date +%T) $AD: düğümlerin hepsi açılmadı ($n / $(echo $KOLLAR | wc -w)); koşu yapılmadı"
  kill -INT $KAYIT 2>/dev/null
  for p in $PIDS; do kill -INT -- -$p 2>/dev/null || kill -INT $p 2>/dev/null; done
  sleep 3; for p in $PIDS; do kill -- -$p 2>/dev/null; done
  ros2 daemon stop > /dev/null 2>&1
  exit 1
fi
sleep 3
ros2 bag play "$BAG" --clock 100 --rate "$HIZ" --disable-keyboard-controls > "$O/play.log" 2>&1
echo "$(date +%T) $AD: oynatma bitti"
sleep 5
kill -INT $KAYIT; sleep 2
for p in $PIDS; do kill -INT -- -$p 2>/dev/null || kill -INT $p 2>/dev/null; done
sleep 3
for p in $PIDS; do kill -- -$p 2>/dev/null; done
cat "$O/kayit.log"
touch "$O/bitti"
ros2 daemon stop > /dev/null 2>&1
