#!/usr/bin/env bash
# RTAB-Map (rgbd_odometry) KITTI koşusu, tek seferlik kendi konteynerim: rtab_kos.sh <dizi> <bag adı (veri/rtab/bag altında)> <hız> "<kollar>" <ad> [<ad> ...]
# scripts/kitti/k_odom_ic.sh'in aynısını koşar; çıktı veri/rtab/odom/<ad>/<kol>.tum. LVI-SAM serisiyle aynı kilit: canlı koşular üst üste binmez.
set -u
V=$(cd "$(dirname "$0")/.." && pwd)
D=$1; B=$2; HIZ=$3; KOL=$4; shift 4
for AD in "$@"; do
  [ -e $V/veri/rtab/odom/$AD/bitti ] && { echo "$AD var"; continue; }
  ( flock 9
    docker run --rm --name vc_rtab_$AD --user 1002:1002 --entrypoint bash --cpuset-cpus 16-31 --memory 8g --shm-size 8g \
      -v $V:/app:ro -v $V/veri/rtab:/kitti -v /dataset/kitti:/dataset/kitti:ro -e HOME=/tmp -e ROS_LOG_DIR=/tmp/ros \
      -e KITTI_BAG=/kitti/bag/$B -e FASTRTPS_DEFAULT_PROFILES_FILE=/app/docker/fastdds.xml pg_ros2:latest /app/scripts/kitti/k_odom_ic.sh $D $AD $HIZ $KOL > $V/veri/rtab/odom/$AD.log 2>&1
  ) 9> $V/veri/lv.kilit
  echo "$AD: $(wc -l $V/veri/rtab/odom/$AD/*.tum | grep -v total | awk '{n=split($2,a,"/"); printf "%s=%s ", a[n], $1}')"
done
