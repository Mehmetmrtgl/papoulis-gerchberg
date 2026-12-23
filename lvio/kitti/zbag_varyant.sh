#!/usr/bin/env bash
# KITTI zengin deneyi, Aşama 1 kontrol varyantlarının bag'leri (tek seferlik container, zbag_hepsi.sh ile aynı ortam).
# Kullanım: zbag_varyant.sh <dizi> <varyant adı> <zbag.py ek argümanları ...>  -> bag/<dizi>/zbag_<varyant>.log
set -u
W=/home/mehmet/papoulis-gerchberg-version-claude
L=$W/results/lvio/kitti_zengin/bag
D=$1; V=$2; shift 2
mkdir -p $L/$D
docker run --rm --gpus all --name vc_kitti_zbag_${D}_$V --user 1002:1002 --entrypoint bash \
  -v $W:$W -v /dataset/kitti:/dataset/kitti:ro -v /home/mehmet/veri/kitti:/home/mehmet/veri/kitti:ro \
  -v /home/mehmet/papoulis-gerchberg-version-claude:/home/mehmet/papoulis-gerchberg-version-claude:ro \
  -e HARNESS_GPU=1 -e OMP_NUM_THREADS=2 -e OPENBLAS_NUM_THREADS=1 -e PYTHONDONTWRITEBYTECODE=1 -e HOME=/tmp \
  -e CUPY_CACHE_DIR=/tmp/cupy pg_ros2:latest -lc \
  "source /opt/ros/humble/setup.bash; cd /tmp && python3 $W/lvio/kitti/zbag.py $D --varyant $V $*" > $L/$D/zbag_$V.log 2>&1
echo "$D $V: $(tail -1 $L/$D/zbag_$V.log | cut -c1-400)"
