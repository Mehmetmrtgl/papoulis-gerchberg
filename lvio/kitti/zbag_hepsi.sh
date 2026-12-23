#!/usr/bin/env bash
# KITTI zengin deneyi bag'leri tek seferlik container'da (pg_claude imajı, GPU; KITTI ve ana depo salt okunur).
# Kullanım: zbag_hepsi.sh "07 09 05" [zbag.py ek argümanları, ör. --kare_sayisi 50]
set -u
W=/home/mehmet/papoulis-gerchberg-version-claude
L=$W/results/lvio/kitti_zengin/bag
mkdir -p $L
for D in $1; do
  case $D in 05) O=1000;; 07) O=500;; 09) O=800;; esac
  docker run --rm --gpus all --name vc_kitti_zbag_$D --user 1002:1002 --entrypoint bash \
    -v $W:$W -v /dataset/kitti:/dataset/kitti:ro -v /home/mehmet/veri/kitti:/home/mehmet/veri/kitti:ro \
    -v /home/mehmet/papoulis-gerchberg-version-claude:/home/mehmet/papoulis-gerchberg-version-claude:ro \
    -e HARNESS_GPU=1 -e OMP_NUM_THREADS=2 -e OPENBLAS_NUM_THREADS=1 -e PYTHONDONTWRITEBYTECODE=1 -e HOME=/tmp \
    -e CUPY_CACHE_DIR=/tmp/cupy pg_ros2:latest -lc \
    "source /opt/ros/humble/setup.bash; cd /tmp && python3 $W/lvio/kitti/zbag.py $D --ornek $O ${2:-}" > $L/zbag_$D.log 2>&1
  echo "$D: $(tail -1 $L/zbag_$D.log | cut -c1-300)"
done
