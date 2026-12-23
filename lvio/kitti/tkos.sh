#!/usr/bin/env bash
# KITTI zengin deneyi, FAST-LIVO2 teşhis koşusu (ana makinede).
# Kullanım: tkos.sh <ad> <dizi> <bag: zengin varyant adı | K16 | K64> <N_SCAN> [kyapilandir.py ek argümanları ...]
# Yapılandırma kyapilandir.py (K3 ile aynı) + verilen ek argümanlar; her koşuda lvio/harita_istatistik_adim = 50 (davranışı
# değiştirmeyen harita istatistiği, FAST-LIVO2_teshis.patch). N = 16 ve zengin bag ise --sifir_zaman (Aşama 1 z16x10 ile aynı).
# Çıktı results/lvio/kitti_zengin/runs/<ad>/ (+ harita.txt).
set -u
KOK=/home/mehmet/papoulis-gerchberg-version-claude
AD=$1; D=$2; BAG=$3; N=$4; shift 4
case $BAG in K16|K64) BD=/lvio/results/lvio/kitti_kanal/bag/$D/k${BAG#K}; EK="";;
  *) BD=/lvio/results/lvio/kitti_zengin/bag/$D/k$BAG; EK=""; [ "$N" = 16 ] && EK="--sifir_zaman";; esac
RD=$KOK/results/lvio/kitti_zengin/runs/$AD
if pgrep -af "son_kos|izgara_kos|citrusfarm_run|kitti_kos|k_odom_kos|faz1.py" | grep -v pgrep > /dev/null \
   || docker exec pg_claude tmux has-session 2>/dev/null; then
  echo "$(date '+%F %T') CitrusFarm/KITTI işi çalışıyor, $AD başlatılmadı"; exit 1
fi
if docker exec lvio_claude pgrep -f "rosbag play|roslaunch" > /dev/null; then echo "başka bir LVIO koşusu çalışıyor"; exit 1; fi
[ -e "$RD/tum.txt" ] && { echo "$AD zaten var, atlanıyor"; exit 0; }
rm -rf "$RD"; mkdir -p "$RD/cfg"
python3 "$KOK/lvio/kitti/kyapilandir.py" fastlivo2 "$N" "$D" "$RD/cfg" --ad "$AD" $EK --lvio_param harita_istatistik_adim=50 "$@" || exit 1
echo "fastlivo2 K$N $D $BD $BAG $*" > "$RD/kol.txt"
echo "$(date '+%F %T') başladı: $AD (fastlivo2 $BAG $D $*)"
docker exec lvio_claude rm -f "/lvio/lvio_ws/src/FAST-LIVO2/Log/result/${AD}_harita.txt"
docker exec lvio_claude bash /lvio/lvio/kos/ic_kos.sh fastlivo2 "$AD" "/lvio/results/lvio/kitti_zengin/runs/$AD" "$BD"
docker exec lvio_claude cp "/lvio/lvio_ws/src/FAST-LIVO2/Log/result/${AD}_harita.txt" "/lvio/results/lvio/kitti_zengin/runs/$AD/harita.txt" 2>/dev/null
docker exec lvio_claude bash -lc "source /opt/ros/noetic/setup.bash; python3 /lvio/lvio/kos/tum_yaz.py /lvio/results/lvio/kitti_zengin/runs/$AD" \
  || echo "  $AD: yörünge yazılamadı"
docker exec lvio_claude chown -R 1002:1002 "/lvio/results/lvio/kitti_zengin/runs/$AD"
echo "$(date '+%F %T') bitti: $AD $(cat $RD/zaman.json 2>/dev/null | tr -d '\n ')"
