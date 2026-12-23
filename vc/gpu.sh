#!/usr/bin/env bash
# Tek seferlik GPU container'ı (pg_ros2 imajı; kendi klasörüm yazılır, veri salt okunur): gpu.sh <ad> <python betiği> [argümanlar]
set -u
V=$(cd "$(dirname "$0")/.." && pwd)
AD=$1; shift
docker run --rm --gpus all --name vc_$AD --user 1002:1002 --entrypoint bash --cpuset-cpus 16-31 --cpu-shares 256 --memory 6g \
  -v $V:$V -v /dataset/kitti:/dataset/kitti:ro -v /home/mehmet/veri/kitti:/home/mehmet/veri/kitti:ro \
  -v /home/mehmet/foundationstereo/cikti:/home/mehmet/foundationstereo/cikti:ro \
  -e HARNESS_GPU=1 -e OMP_NUM_THREADS=2 -e OPENBLAS_NUM_THREADS=1 -e PYTHONDONTWRITEBYTECODE=1 -e HOME=/tmp \
  -e CUPY_CACHE_DIR=/home/mehmet/papoulis-gerchberg-version-claude/veri/.cupy pg_ros2:latest -lc "source /opt/ros/humble/setup.bash; cd /tmp && python3 $V/vc/$*"
