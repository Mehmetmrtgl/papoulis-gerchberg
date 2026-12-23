#!/usr/bin/env bash
# KITTI kanal deneyi, tek koşu (ana makinede). Kullanım: kkos.sh <lvisam|fastlivo2> <64|48|32|24|16|24b|24c> <05|07|09> <ad>
# 24b / 24c: kaydırılmış 24 kanal maskeleri (bag/<D>/k24b, k24c)
# Çıktı results/lvio/kitti_kanal/runs/<ad>/ (CitrusFarm koşularıyla aynı düzen; ic_kos.sh ve tum_yaz.py ortak).
set -u
KOK=/home/mehmet/papoulis-gerchberg-version-claude
ALG=$1; N=$2; D=$3; AD=$4
BD=/lvio/results/lvio/kitti_kanal/bag/$D/k$N
RD=$KOK/results/lvio/kitti_kanal/runs/$AD
if pgrep -af "son_kos|izgara_kos|citrusfarm_run|kitti_kos|k_odom_kos|faz1.py" | grep -v pgrep > /dev/null \
   || docker exec pg_claude tmux has-session 2>/dev/null; then
  echo "$(date '+%F %T') CitrusFarm/KITTI işi çalışıyor, $AD başlatılmadı"; exit 1
fi
if docker exec lvio_claude pgrep -f "rosbag play|roslaunch" > /dev/null; then echo "başka bir LVIO koşusu çalışıyor"; exit 1; fi
[ -e "$RD/tum.txt" ] && { echo "$AD zaten var, atlanıyor"; exit 0; }
rm -rf "$RD"; mkdir -p "$RD/cfg"
python3 "$KOK/lvio/kitti/kyapilandir.py" "$ALG" "$N" "$D" "$RD/cfg" --ad "$AD" || exit 1
echo "$ALG K$N $D $BD" > "$RD/kol.txt"
echo "$(date '+%F %T') başladı: $AD ($ALG $N kanal $D)"
docker exec lvio_claude bash /lvio/lvio/kos/ic_kos.sh "$ALG" "$AD" "/lvio/results/lvio/kitti_kanal/runs/$AD" "$BD"
docker exec lvio_claude bash -lc "source /opt/ros/noetic/setup.bash; python3 /lvio/lvio/kos/tum_yaz.py /lvio/results/lvio/kitti_kanal/runs/$AD" \
  || echo "  $AD: yörünge yazılamadı"
docker exec lvio_claude chown -R 1002:1002 "/lvio/results/lvio/kitti_kanal/runs/$AD"
echo "$(date '+%F %T') bitti: $AD $(cat $RD/zaman.json 2>/dev/null | tr -d '\n ')"
