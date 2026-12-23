#!/usr/bin/env bash
# KITTI odometri koşuları (ana makinede). Kullanım: k_odom_kos.sh <dizi> <hız> <ad> [<ad> ...]
# Kollar (KOLLAR ortam değişkeniyle değişir): stereo, seyrek_16_1, seyrek_32_1, seyrek_64_1, seyrek_16_10, pg_16_1,
# pg_16_10, pg_32_1, pg_64_1 — hepsi aynı oynatmada. KITTI_BAG verilirse container'a geçer (başka bir bag). Koşular arasında 30 s; yük günlüğü /kitti/odom/<ad>.yuk.log.
set -u
D=$1; HIZ=$2; shift 2
KOLLAR=${KOLLAR:-"stereo seyrek_16_1 seyrek_32_1 seyrek_64_1 seyrek_16_10 pg_16_1 pg_16_10 pg_32_1 pg_64_1"}
for AD in "$@"; do
  if [ -e "/home/mehmet/veri/kitti/odom/$AD/bitti" ]; then echo "$AD zaten koşulmuş, atlanıyor"; continue; fi
  mkdir -p /home/mehmet/veri/kitti/odom
  ( while true; do echo "$(date '+%F %T') $(cut -d' ' -f1-3 /proc/loadavg) $(nvidia-smi --query-gpu=utilization.gpu --format=csv,noheader)"; sleep 20; done ) >> "/home/mehmet/veri/kitti/odom/$AD.yuk.log" &
  YUK=$!
  echo "$(date '+%F %T') başladı: $AD ($D, hız $HIZ)"
  timeout 3600 docker exec ${KITTI_BAG:+-e KITTI_BAG=$KITTI_BAG} pg_claude bash /app/scripts/kitti/k_odom_ic.sh "$D" "$AD" "$HIZ" $KOLLAR > "/home/mehmet/veri/kitti/odom/$AD.log" 2>&1
  echo "$(date '+%F %T') bitti: $AD (çıkış $?)"; tail -1 "/home/mehmet/veri/kitti/odom/$AD.log"
  kill $YUK 2>/dev/null
  sleep 30
done
