#!/usr/bin/env bash
# KITTI bag'leri tek seferlik container'da (pg_claude imajı; KITTI salt okunur). Kullanım: kbag_hepsi.sh "07 09 05"
set -u
W=/home/mehmet/papoulis-gerchberg-version-claude
mkdir -p $W/results/lvio/kitti_kanal/bag
for D in $1; do
  docker run --rm --name vc_kitti_bag_$D --user 1002:1002 --entrypoint python3 \
    -v $W:$W -v /dataset/kitti:/dataset/kitti:ro \
    -v /home/mehmet/papoulis-gerchberg-version-claude/scripts/kitti:/home/mehmet/papoulis-gerchberg-version-claude/scripts/kitti:ro \
    -e OPENBLAS_NUM_THREADS=1 -e PYTHONDONTWRITEBYTECODE=1 pg_ros2:latest $W/lvio/kitti/kbag.py $D ${KBAG_EK:-} \
    > $W/results/lvio/kitti_kanal/bag/kbag_$D.log 2>&1
  echo "$D: $(tail -1 $W/results/lvio/kitti_kanal/bag/kbag_$D.log)"
done
