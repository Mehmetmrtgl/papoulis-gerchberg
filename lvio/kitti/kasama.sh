#!/usr/bin/env bash
# KITTI kanal deneyi serisi (ana makinede). Kullanım: kasama.sh <günlük adı> "<kanallar>" <koşu sayısı> [başlangıç sırası]
#   K1: kasama.sh k1 "64 32 16" 3 ; K2: kasama.sh k2 "48 24" 3 ; K3: kasama.sh k3 "64 48 32 24 16" 10 4
#   5. argüman (isteğe bağlı) algoritmalar, varsayılan "lvisam fastlivo2". K4: kasama.sh k4 "24b 24c" 3 1 fastlivo2
# Sıra: koşu > dizi > algoritma > kanal (yarıda kalırsa kanallar dengeli). Koşu adı kk_<lv|fl>_<kanal>_<dizi>_<k>;
# var olan koşu atlanır (kkos.sh). Her koşudan sonra keval.py.
set -u
KOK=/home/mehmet/papoulis-gerchberg-version-claude
KANALLAR=$2; N=$3; BAS=${4:-1}; ALGLAR=${5:-"lvisam fastlivo2"}
for k in $(seq $BAS $N); do
  for D in 05 07 09; do
    for ALG in $ALGLAR; do
      s=lv; [ $ALG = fastlivo2 ] && s=fl
      for C in $KANALLAR; do
        AD=kk_${s}_${C}_${D}_$k
        "$KOK/lvio/kitti/kkos.sh" $ALG $C $D $AD || { echo "$(date '+%F %T') $AD başlatılamadı, seri durdu"; exit 1; }
        python3 "$KOK/lvio/kitti/keval.py" $AD 2>&1 | tail -1
        sleep 5
      done
    done
  done
done
echo "$(date '+%F %T') seri bitti: $1"
