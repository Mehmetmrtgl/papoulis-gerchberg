#!/usr/bin/env bash
# Bütün ön hesap (ana makinede): her dizi için temel.bag (CPU) ve onhesap.bag (GPU) paralel, sonra hibrit<kap>.bag.
# Kullanım: hepsi.sh "04 01" [kap]
set -u
KOK=/home/mehmet/papoulis-gerchberg-version-claude
KAP=${2:-15}
LOG=$KOK/results/lvio/onhesap_logs
mkdir -p "$LOG"
kontrol() {
  if pgrep -af "son_kos|izgara_kos|citrusfarm_run|kitti_kos|k_odom_kos|faz1.py" | grep -v pgrep > /dev/null \
     || docker exec pg_claude tmux has-session 2>/dev/null; then
    echo "$(date '+%F %T') CitrusFarm/KITTI işi çalışıyor, durdu"; exit 1
  fi
}
E="source /etc/profile.d/sfitc.sh >/dev/null 2>&1; cd /app/lvio/onhesap"
for D in $1; do
  case $D in 04) BAG=/citrus/04_13D_Jackal;; 01) BAG=/citrus/01_13B_Jackal;; *) echo "dizi?"; exit 1;; esac
  kontrol
  echo "$(date '+%F %T') $D: temel + onhesap başladı"
  docker exec pg_claude bash -lc "$E && nice -n 10 python3 temel_bag.py $D" > "$LOG/temel_$D.log" 2>&1 &
  P1=$!
  docker exec -e HARNESS_GPU=1 -e PG_BAG=$BAG -e OMP_NUM_THREADS=1 pg_claude bash -lc "$E && nice -n 10 python3 pg_onhesap.py $D" \
    > "$LOG/onhesap_$D.log" 2>&1 &
  P2=$!
  wait $P1; k1=$?; wait $P2; k2=$?
  tail -1 "$LOG/temel_$D.log"; tail -1 "$LOG/onhesap_$D.log"
  [ $k1 -eq 0 ] && [ $k2 -eq 0 ] || { echo "$D ön hesap hatası ($k1 $k2)"; exit 1; }
  kontrol
  echo "$(date '+%F %T') $D: hibrit $KAP başladı"
  docker exec pg_claude bash -lc "$E && nice -n 10 python3 hibrit.py $D --kap $KAP" > "$LOG/hibrit${KAP}_$D.log" 2>&1 \
    || { echo "$D hibrit hatası"; exit 1; }
  tail -1 "$LOG/hibrit${KAP}_$D.log"
  docker exec pg_claude chown -R 1002:1002 /app/results/lvio
done
echo "$(date '+%F %T') ön hesap bitti"
