#!/usr/bin/env bash
# Container içinde çalışır (citrusfarm.yaml'ın "veri" penceresi). Bütün düğümler ayağa kalkınca
# ROS 2'ye çevrilmiş CitrusFarm kaydını --clock ile oynatır; bitince (OTOMATIK_DUR=1 ise) hattı durdurur.
#
# Ortam: CITRUS_BAG, BAG_RATE, BAG_DURATION (bag saniyesi; boşsa bütün kayıt), RUN_NAME, OTOMATIK_DUR, ICP_ODOM
set -uo pipefail
CITRUS_BAG=${CITRUS_BAG:-/citrus/01_13B_Jackal}
BAG_RATE=${BAG_RATE:-0.5}
BAG_DURATION=${BAG_DURATION:-}
RUN_NAME=${RUN_NAME:-citrus}
OTOMATIK_DUR=${OTOMATIK_DUR:-1}

# Kayıt başlamadan bütün düğümler hazır olmalı: biri geç kalırsa ilk kareleri kaçırır.
GEREKEN="/point_cloud_transformer_cpp /sf /rtabmap/zed/rgbd_odometry /rtabmap/pg/rgbd_odometry"
if [ "${ICP_ODOM:-false}" = "true" ]; then
    GEREKEN="$GEREKEN /rtabmap/pg_derinlik/pg_bulut /rtabmap/pg_derinlik/icp_odometry /rtabmap/lidar/icp_odometry"
    for k in ${ICP_DENEY:-}; do GEREKEN="$GEREKEN /rtabmap/d_$k/pg_bulut /rtabmap/d_$k/icp_odometry"; done
fi
echo "[oynat] düğümler bekleniyor: $GEREKEN"
for _ in $(seq 1 120); do
    LISTE=$(ros2 node list 2>/dev/null)
    EKSIK=""
    for d in $GEREKEN; do grep -qx "$d" <<<"$LISTE" || EKSIK="$EKSIK $d"; done
    [ -z "$EKSIK" ] && break
    sleep 1
done
if [ -n "$EKSIK" ]; then
    echo "[oynat] HATA: şu düğümler 2 dakikada açılmadı:$EKSIK" >&2
    exit 1
fi
# Sonuç kaydedicinin odometri topic'lerine abone olması için kısa bir süre.
sleep 3

PLAY_ARGS=(--clock 100 --rate "$BAG_RATE" --disable-keyboard-controls)
echo "[oynat] başlıyor: $CITRUS_BAG  hız=$BAG_RATE  süre=${BAG_DURATION:-bütün kayıt}"
date -Is > "/app/results/$RUN_NAME/oynatma_basladi.txt"
if [ -n "$BAG_DURATION" ]; then
    # Humble'da --playback-duration yok; süre (bag saniyesi / hız) dolunca oynatıcı durdurulur.
    DUVAR=$(python3 -c "print($BAG_DURATION / $BAG_RATE)")
    timeout --foreground --signal=INT "$DUVAR" ros2 bag play "$CITRUS_BAG" "${PLAY_ARGS[@]}" || true
else
    ros2 bag play "$CITRUS_BAG" "${PLAY_ARGS[@]}"
fi
date -Is > "/app/results/$RUN_NAME/oynatma_bitti.txt"
echo "[oynat] kayıt bitti."

if [ "$OTOMATIK_DUR" = "1" ]; then
    # PG ve odometrinin son kareleri bitirmesi için bekle, sonra hattı durdur. stop_inside.sh tmux'u da
    # kapattığı için bu pencereden bağımsız (setsid) çalıştırılıyor.
    sleep 10
    setsid nohup bash /app/scripts/stop_inside.sh > "/app/results/$RUN_NAME/durdur.log" 2>&1 < /dev/null &
fi
