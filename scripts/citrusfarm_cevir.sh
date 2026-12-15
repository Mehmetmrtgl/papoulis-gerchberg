#!/usr/bin/env bash
# Host'ta çalıştır. CitrusFarm'ın bir dizisinin ROS 1 bag'lerini (varsayılan 01_13B_Jackal) tek bir ROS 2 (mcap) bag'ine çevirir.
# Yalnız hattın kullandığı topic'ler alınır (~100 GB çıkar; kaynak ~190 GB). Bir kere yapılır, ~20 dk sürer.
#
# Kullanım:  ./scripts/citrusfarm_cevir.sh <CitrusFarm ROS 1 klasörü> <çıktı klasörü> [dizi]
#   dizi: S3'teki dizi klasörü (ör. 04_13D_Jackal); verilmezse 01_13B_Jackal.
#   Kaynak klasörde S3'teki düzen beklenir:
#     <kaynak>/<dizi>/{base_*.bag, odom_*.bag, zed_*.bag}
#     <kaynak>/ground_truth/<dizi>/gt.bag
#   Çıktı: <çıktı>/<dizi>/ (ROS 2 bag). docker/.env içindeki CITRUS_DIR=<çıktı> olmalı.
#
# Not: Çıktıyı NTFS gibi FUSE ile bağlanmış bir diske yazmak çok yavaş (dakikada ~100 MB); yerel diske yaz.
set -euo pipefail
[ $# -eq 2 ] || [ $# -eq 3 ] || { echo "Kullanım: $0 <CitrusFarm ROS 1 klasörü> <çıktı klasörü> [dizi]" >&2; exit 1; }
KAYNAK=$(realpath "$1"); CIKTI=$(realpath -m "$2"); DIZI=${3:-01_13B_Jackal}
[ -d "$KAYNAK/$DIZI" ] || { echo "$KAYNAK/$DIZI yok" >&2; exit 1; }
[ -f "$KAYNAK/ground_truth/$DIZI/gt.bag" ] || { echo "$KAYNAK/ground_truth/$DIZI/gt.bag yok" >&2; exit 1; }
[ -e "$CIKTI/$DIZI" ] && { echo "$CIKTI/$DIZI zaten var" >&2; exit 1; }
mkdir -p "$CIKTI"

# Hattın kullandığı topic'ler:
#   LiDAR, tekerlek odometrisi (LU için), ZED derinliği + renkli görüntü + kalibrasyon + IMU,
#   GPS-RTK referansı (değerlendirme için).
TOPICLER="/velodyne_points /jackal_velocity_controller/odom
  /zed2i/zed_node/depth/depth_registered /zed2i/zed_node/depth/camera_info
  /zed2i/zed_node/left/image_rect_color /zed2i/zed_node/left/camera_info /zed2i/zed_node/imu/data
  /gps/fix/odometry"

docker run --rm --user "$(id -u):$(id -g)" -e HOME=/tmp \
  -v "$KAYNAK":/kaynak:ro -v "$CIKTI":/cikti pg_ros2:latest bash -c "
set -euo pipefail
cd /kaynak/$DIZI
# ZED parçaları numara sırasıyla (zed_..._0.bag, _1, ..., _44).
ZED=\$(ls zed_*.bag | sort -t_ -k3 -n)
echo \"\$(ls base_*.bag odom_*.bag | wc -l) base/odom + \$(echo \$ZED | wc -w) zed bag'i çevriliyor...\"
# --dst-version 5: ROS 2 Humble'ın okuyabildiği metadata sürümü.
# --dst-typestore ros2_humble: mesajlar Humble tanımlarına dönüştürülür (ör. Header'daki seq düşer).
/opt/arac/bin/rosbags-convert \
  --src base_*.bag odom_*.bag \$ZED /kaynak/ground_truth/$DIZI/gt.bag \
  --dst /cikti/$DIZI --dst-storage mcap --dst-version 5 --dst-typestore ros2_humble \
  --include-topic $(echo $TOPICLER)
echo bitti
"
docker run --rm --user "$(id -u):$(id -g)" -e HOME=/tmp -v "$CIKTI":/cikti pg_ros2:latest \
  bash -lc "ros2 bag info /cikti/$DIZI"
