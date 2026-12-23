#!/usr/bin/env bash
# KITTI arama deneyi, tek koşu (ana makinede). Kullanım: akos.sh <ad> <lvisam|fastlivo2> <dizi> <bag> <N_SCAN> [kyapilandir ek argümanları]
# bag: K16 | K32 | K64 (K3 bag'leri), zengin:<ad> (kitti_zengin/bag/<D>/k<ad>) ya da arama kolu adı (kitti_arama/bag/<D>/k<ad>).
# Yapılandırma kyapilandir.py (K3 ile aynı) + ek argümanlar; FAST-LIVO2'de lvio/harita_istatistik_adim = 50 (davranışı
# değiştirmez). Çıktı results/lvio/kitti_arama/runs/<ad>/.
set -u
KOK=/home/mehmet/papoulis-gerchberg-version-claude
AD=$1; ALG=$2; D=$3; BAG=$4; N=$5; shift 5
case $BAG in K16|K32|K64) BD=/lvio/results/lvio/kitti_kanal/bag/$D/k${BAG#K};;
  zengin:*) BD=/lvio/results/lvio/kitti_zengin/bag/$D/k${BAG#zengin:};;
  *) BD=/lvio/results/lvio/kitti_arama/bag/$D/k$BAG;; esac
RD=$KOK/results/lvio/kitti_arama/runs/$AD
if pgrep -af "son_kos|izgara_kos|citrusfarm_run|kitti_kos|k_odom_kos|faz1.py" | grep -v pgrep > /dev/null \
   || docker exec pg_claude tmux has-session 2>/dev/null; then
  echo "$(date '+%F %T') CitrusFarm/KITTI işi çalışıyor, $AD başlatılmadı"; exit 1
fi
if docker exec lvio_claude pgrep -f "rosbag play|roslaunch" > /dev/null; then echo "başka bir LVIO koşusu çalışıyor"; exit 1; fi
[ -e "$RD/tum.txt" ] && { echo "$AD zaten var, atlanıyor"; exit 0; }
[ -e "${BD/\/lvio/$KOK}/temel.bag" ] || { echo "$AD: bag yok (${BD/\/lvio/$KOK}/temel.bag)"; exit 1; }
rm -rf "$RD"; mkdir -p "$RD/cfg"
EK=""; [ "$ALG" = fastlivo2 ] && EK="--lvio_param harita_istatistik_adim=50"
python3 "$KOK/lvio/kitti/kyapilandir.py" "$ALG" "$N" "$D" "$RD/cfg" --ad "$AD" $EK "$@" || exit 1
echo "$ALG K$N $D $BD $BAG $*" > "$RD/kol.txt"
echo "$(date '+%F %T') başladı: $AD ($ALG $BAG $D $*)"
[ "$ALG" = fastlivo2 ] && docker exec lvio_claude rm -f "/lvio/lvio_ws/src/FAST-LIVO2/Log/result/${AD}_harita.txt"
docker exec lvio_claude bash /lvio/lvio/kos/ic_kos.sh "$ALG" "$AD" "/lvio/results/lvio/kitti_arama/runs/$AD" "$BD"
[ "$ALG" = fastlivo2 ] && docker exec lvio_claude cp "/lvio/lvio_ws/src/FAST-LIVO2/Log/result/${AD}_harita.txt" "/lvio/results/lvio/kitti_arama/runs/$AD/harita.txt" 2>/dev/null
docker exec lvio_claude bash -lc "source /opt/ros/noetic/setup.bash; python3 /lvio/lvio/kos/tum_yaz.py /lvio/results/lvio/kitti_arama/runs/$AD" \
  || echo "  $AD: yörünge yazılamadı"
docker exec lvio_claude chown -R 1002:1002 "/lvio/results/lvio/kitti_arama/runs/$AD"
echo "$(date '+%F %T') bitti: $AD $(cat $RD/zaman.json 2>/dev/null | tr -d '\n ')"
