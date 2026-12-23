#!/usr/bin/env bash
# Host'ta çalıştır. LU'yu (lu.cpp) CitrusFarm'ın bir parçasıyla tek başına çalıştırır, girdisini ve çıktısını kaydeder,
# sonra scripts/lu_kontrol.py ile LU'nun taramaları nasıl birleştirdiğini veriyle gösterir.
#
# Kullanım:  ./scripts/lu_kontrol.sh [başlangıç_s=40] [süre_s=35] [H=10]
#   Ortam: LU=cpp (varsayılan, hattın kullandığı lu.cpp) ya da LU=py (sfitc/lu.py); CITRUS_BAG=/citrus/... (başka bag)
#          LU_LIDAR_OFFSET=true: LU'ya LiDAR'ın base_link'e göre konumu (0.04 0 0.3787 m) verilir
#   Varsayılan parça (40–75 s) robotun ilk 180° dönüşünü ve sonrasını içerir: "ham", "mutlak dönük" ve
#   "taşınmış" adayları ancak robot ilerleyip başlangıç yönünden saptığında birbirinden ayrılır.
# Çıktı: results/lu_kontrol_<tarih>/ (kayıt + rapor.txt)
set -euo pipefail
BAS=${1:-40}; SURE=${2:-35}; H=${3:-10}
KOK="$(cd "$(dirname "$0")/.." && pwd)"
AD=lu_kontrol_$(date +%Y%m%d_%H%M%S)
cd "$KOK/docker"
docker compose up -d >/dev/null 2>&1
if docker exec pg_claude tmux has-session 2>/dev/null; then
    echo "Container'da bir hat çalışıyor; LU kontrolü onunla karışır. Önce durdur: ./scripts/stop.sh" >&2
    exit 1
fi
docker exec pg_claude bash -lc 'mkdir -p /app/results && cd /app/ros_ws && colcon build --symlink-install \
    --cmake-args -DCMAKE_BUILD_TYPE=Release > /app/results/colcon_son.log 2>&1 \
    || { tail -30 /app/results/colcon_son.log; exit 1; }'
{ echo "dal=$(git -C "$KOK" rev-parse --abbrev-ref HEAD) commit=$(git -C "$KOK" rev-parse --short HEAD)"
  echo "parça=${BAS}+${SURE} s  H=$H  LU=${LU:-cpp}  LU_LIDAR_OFFSET=${LU_LIDAR_OFFSET:-false}"; } | tee "$KOK/results/$AD.bilgi"

docker exec -e AD="$AD" -e BAS="$BAS" -e SURE="$SURE" -e H="$H" \
    -e CITRUS_BAG="${CITRUS_BAG:-/citrus/01_13B_Jackal}" -e LU="${LU:-cpp}" \
    -e LU_LIDAR_OFFSET="${LU_LIDAR_OFFSET:-false}" pg_claude bash -lc '
set -u
K=/app/results/$AD; mkdir -p $K; mv /app/results/$AD.bilgi $K/bilgi.txt
if [ "$LU_LIDAR_OFFSET" = true ]; then OX=0.04; OY=0.0; OZ=0.3787; else OX=0.0; OY=0.0; OZ=0.0; fi
if [ "$LU" = py ]; then
  ros2 run sfitc lu --ros-args -p use_sim_time:=true -p pc_history_size:=$H -p pc_topic:=/velodyne_points \
      -p odom_topic:=/jackal_velocity_controller/odom \
      -p lidar_offset_x:=$OX -p lidar_offset_y:=$OY -p lidar_offset_z:=$OZ > $K/lu.log 2>&1 &
else
  ros2 launch sfitc_cpp lu.launch.py pc_history_size:=$H odom_topic:=/jackal_velocity_controller/odom \
      lidar_offset_x:=$OX lidar_offset_y:=$OY lidar_offset_z:=$OZ > $K/lu.log 2>&1 &
fi
ros2 bag record -s mcap -o $K/kayit /velodyne_points /jackal_velocity_controller/odom \
    /cumulative_origin_point_cloud > $K/record.log 2>&1 &
for _ in $(seq 1 60); do ros2 node list 2>/dev/null | grep -q point_cloud_transformer && break; sleep 1; done
if ! ros2 node list 2>/dev/null | grep -q point_cloud_transformer; then
  echo "HATA: LU düğümü 60 s içinde açılmadı. Log:" >&2; tail -20 $K/lu.log >&2
  pkill -INT -f "[r]os2 bag record"; exit 1
fi
sleep 3
echo "LU çalışıyor; kaydın ${BAS}–$((BAS + SURE)). saniyeleri oynatılıyor..."
timeout --signal=INT $SURE ros2 bag play $CITRUS_BAG --clock 100 \
    --start-offset $BAS --disable-keyboard-controls \
    --topics /velodyne_points /jackal_velocity_controller/odom > $K/play.log 2>&1
sleep 2
pkill -INT -f "[r]os2 bag record"; sleep 3
pkill -INT -f "[r]os2 launch sfitc_cpp"; pkill -INT -f "[l]ib/sfitc(_cpp)?/lu"; sleep 2
P=$(grep -o "Buffers initialized: H=[0-9]* P=[0-9]*" $K/lu.log | grep -o "[0-9]*$")
/opt/arac/bin/python /app/scripts/lu_kontrol.py $K/kayit 4 $P | tee $K/rapor.txt
'
echo "Rapor: results/$AD/rapor.txt"
