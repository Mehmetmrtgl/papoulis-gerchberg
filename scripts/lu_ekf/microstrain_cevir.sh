#!/usr/bin/env bash
# Host'ta çalıştır. /microstrain/imu/data'yı (Microstrain GX5, 200 Hz) ham ROS 1 base_*.bag'lerinden ayrı bir ROS 2 (mcap)
# bag'ine çevirir: <hedef>/<dizi>_microstrain (container'da /citrus/<dizi>_microstrain). Ana bag'e dokunulmaz.
# Ortam: KAYNAK (ham CitrusFarm klasörü, /dataset/mehmet/citrus_farm), HEDEF (/home/mehmet/veri/citrus_farm_ros2).
KAYNAK=${KAYNAK:-/dataset/mehmet/citrus_farm}; HEDEF=${HEDEF:-/home/mehmet/veri/citrus_farm_ros2}
for D in 01_13B_Jackal 04_13D_Jackal; do
  [ -e $HEDEF/${D}_microstrain ] && { echo "var: $D"; continue; }
  nice -n 19 ionice -c3 docker run --rm --user "$(id -u):$(id -g)" -e HOME=/tmp \
    -v $KAYNAK:/kaynak:ro -v $HEDEF:/cikti pg_ros2:latest bash -c "
cd /kaynak/$D && /opt/arac/bin/rosbags-convert --src base_*.bag --dst /cikti/${D}_microstrain --dst-storage mcap \
  --dst-version 5 --dst-typestore ros2_humble --include-topic /microstrain/imu/data && echo bitti $D" 2>&1 | grep -v "^$\|CUDA\|NVIDIA\|license\|Copyright\|container\|==\|Driver\|docs.nvidia\|Toolkit\|governed"
done
