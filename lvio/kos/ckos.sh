#!/usr/bin/env bash
# CitrusFarm arama koşusu (kos.sh ile aynı; çıktı results/lvio/citrus_arama/runs/<ad>/). Kullanım: ckos.sh <alg> <kol> <dizi> <ad> <bag klasörü (container yolu)> [yapilandir ek argümanları]
# Çıktı results/lvio/runs/<ad>/: cfg/, cikti.bag (LVI-SAM) ya da fastlivo2_poz.txt (FAST-LIVO2), log/, cpu.txt, zaman.json, tum.txt
set -u
KOK=/home/mehmet/papoulis-gerchberg-version-claude
ALG=$1; KOL=$2; D=$3; AD=$4; BD=$5; shift 5
RD=$KOK/results/lvio/citrus_arama/runs/$AD
# Duraklatma: results/lvio/DURAKLAT varken yeni koşu başlamaz (öncelikli iş, ör. KITTI kanal deneyi, bitene kadar bekler)
if [ -e "$KOK/results/lvio/DURAKLAT" ]; then
  echo "$(date '+%F %T') seri duraklatıldı ($(cat $KOK/results/lvio/DURAKLAT)), $AD bekliyor"
  while [ -e "$KOK/results/lvio/DURAKLAT" ]; do sleep 60; done
  echo "$(date '+%F %T') duraklatma kalktı, $AD başlıyor"
fi
if pgrep -af "son_kos|izgara_kos|citrusfarm_run|kitti_kos|k_odom_kos|faz1.py" | grep -v pgrep > /dev/null \
   || docker exec pg_claude tmux has-session 2>/dev/null; then
  echo "$(date '+%F %T') CitrusFarm/KITTI işi çalışıyor, $AD başlatılmadı"; exit 1
fi
if docker exec lvio_claude pgrep -f "rosbag play|roslaunch" > /dev/null; then echo "başka bir LVIO koşusu çalışıyor"; exit 1; fi
[ -e "$RD/tum.txt" ] && { echo "$AD zaten var, atlanıyor"; exit 0; }
rm -rf "$RD"; mkdir -p "$RD/cfg"
python3 "$KOK/lvio/kos/yapilandir.py" "$ALG" "$KOL" "$RD/cfg" --ad "$AD" "$@" || exit 1
echo "$ALG $KOL $D $BD" > "$RD/kol.txt"
echo "$(date '+%F %T') başladı: $AD ($ALG $KOL $D)"
docker exec -e EK_KAYIT="${EK_KAYIT:-}" lvio_claude bash /lvio/lvio/kos/ic_kos.sh "$ALG" "$AD" "/lvio/results/lvio/citrus_arama/runs/$AD" "$BD"
docker exec lvio_claude bash -lc "source /opt/ros/noetic/setup.bash; python3 /lvio/lvio/kos/tum_yaz.py /lvio/results/lvio/citrus_arama/runs/$AD" \
  || echo "  $AD: yörünge yazılamadı"
docker exec lvio_claude chown -R 1002:1002 "/lvio/results/lvio/citrus_arama/runs/$AD"
echo "$(date '+%F %T') bitti: $AD $(cat $RD/zaman.json 2>/dev/null | tr -d '\n ')"
