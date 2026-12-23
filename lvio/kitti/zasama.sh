#!/usr/bin/env bash
# KITTI zengin deneyi serisi (ana makinede). Kullanım: zasama.sh <günlük adı> <koşu sayısı> [başlangıç sırası]
#   Aşama 1: zasama.sh z1 3 ; Aşama 2: zasama.sh z2 10 4
# Sıra: koşu > dizi > algoritma > kol. Koşu adı kz_<lv|fl>_<kol>_<dizi>_<k>; var olan koşu atlanır. Her koşudan sonra zeval.py.
# Duraklatma: results/lvio/kitti_zengin/DURDUR varken yeni koşu başlamaz, seri çıkar.
set -u
KOK=/home/mehmet/papoulis-gerchberg-version-claude
N=$2; BAS=${3:-1}
for k in $(seq $BAS $N); do
  for D in 05 07 09; do
    for ALG in lvisam fastlivo2; do
      s=lv; [ $ALG = fastlivo2 ] && s=fl
      for KOL in pg64 z16x10; do
        [ -e "$KOK/results/lvio/kitti_zengin/DURDUR" ] && { echo "$(date '+%F %T') DURDUR var, seri durdu"; exit 0; }
        AD=kz_${s}_${KOL}_${D}_$k
        "$KOK/lvio/kitti/zkos.sh" $ALG $KOL $D $AD || { echo "$(date '+%F %T') $AD başlatılamadı, seri durdu"; exit 1; }
        python3 "$KOK/lvio/kitti/zeval.py" $AD 2>&1 | tail -1
        sleep 5
      done
    done
  done
done
echo "$(date '+%F %T') seri bitti: $1"
