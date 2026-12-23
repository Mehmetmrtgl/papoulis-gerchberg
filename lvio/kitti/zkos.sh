#!/usr/bin/env bash
# KITTI zengin deneyi, tek koşu (ana makinede). Kullanım: zkos.sh <lvisam|fastlivo2> <pg64|z16x10> <05|07|09> <ad>
# Yapılandırma kyapilandir.py (K3 ile aynı): pg64* -> N_SCAN / scan_line 64; z16x10* -> 16 ve FAST-LIVO2 zero_time_given.
# IMU ve kamera bag'leri K3'ünküler (bag/<D>/k<kol>/ bağları). Çıktı results/lvio/kitti_zengin/runs/<ad>/.
set -u
KOK=/home/mehmet/papoulis-gerchberg-version-claude
ALG=$1; KOL=$2; D=$3; AD=$4
case $KOL in pg64|pg64m20) N=64; EK="";; z16x10|z16x10vox|z16x10oz|z16x10ozvox) N=16; EK="--sifir_zaman";; *) echo "bilinmeyen kol $KOL"; exit 1;; esac
BD=/lvio/results/lvio/kitti_zengin/bag/$D/k$KOL
RD=$KOK/results/lvio/kitti_zengin/runs/$AD
if pgrep -af "son_kos|izgara_kos|citrusfarm_run|kitti_kos|k_odom_kos|faz1.py" | grep -v pgrep > /dev/null \
   || docker exec pg_claude tmux has-session 2>/dev/null; then
  echo "$(date '+%F %T') CitrusFarm/KITTI işi çalışıyor, $AD başlatılmadı"; exit 1
fi
if docker exec lvio_claude pgrep -f "rosbag play|roslaunch" > /dev/null; then echo "başka bir LVIO koşusu çalışıyor"; exit 1; fi
[ -e "$RD/tum.txt" ] && { echo "$AD zaten var, atlanıyor"; exit 0; }
rm -rf "$RD"; mkdir -p "$RD/cfg"
python3 "$KOK/lvio/kitti/kyapilandir.py" "$ALG" "$N" "$D" "$RD/cfg" --ad "$AD" $EK || exit 1
echo "$ALG K$N $D $BD $KOL" > "$RD/kol.txt"
echo "$(date '+%F %T') başladı: $AD ($ALG $KOL $D)"
docker exec lvio_claude bash /lvio/lvio/kos/ic_kos.sh "$ALG" "$AD" "/lvio/results/lvio/kitti_zengin/runs/$AD" "$BD"
docker exec lvio_claude bash -lc "source /opt/ros/noetic/setup.bash; python3 /lvio/lvio/kos/tum_yaz.py /lvio/results/lvio/kitti_zengin/runs/$AD" \
  || echo "  $AD: yörünge yazılamadı"
docker exec lvio_claude chown -R 1002:1002 "/lvio/results/lvio/kitti_zengin/runs/$AD"
echo "$(date '+%F %T') bitti: $AD $(cat $RD/zaman.json 2>/dev/null | tr -d '\n ')"
