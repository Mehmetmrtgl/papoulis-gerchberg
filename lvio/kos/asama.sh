#!/usr/bin/env bash
# LVIO koşu serisi (ana makinede). Kullanım: asama.sh <önek> "<diziler>" "<kollar>" <koşu sayısı> [başlangıç sırası]
#   ör. Faz 1: asama.sh f1 "04 01" "A0 V2" 3 ; Faz 2: asama.sh f2 "04 01" "A0 A1 A2 A3 V1 V2" 10
# Sıra: dizi > koşu > algoritma > kol (yarıda kesilirse kollar dengeli kalır). Koşu adı <önek>_<lv|fl>_<kol>_<dizi>_<k>.
# Dizinin bag'leri hazır olana kadar bekler (results/lvio/bag/<D>/hazir.txt ya da ön hesap günlüğü). Koşular arası 10 s.
set -u
KOK=/home/mehmet/papoulis-gerchberg-version-claude
ON=$1; DIZILER=$2; KOLLAR=$3; N=$4; BAS=${5:-1}
hazir() {
  local D=$1
  [ -s $KOK/results/lvio/bag/$D/imu.bag ] && [ -s $KOK/results/lvio/bag/$D/onhesap_kayit.npz ] || return 1
  if echo "$KOLLAR" | grep -q "A[23]"; then [ -s $KOK/results/lvio/bag/$D/hibrit15_kayit.npz ] || return 1; fi
  return 0
}
for D in $DIZILER; do
  until hazir $D; do sleep 60; done
  for k in $(seq $BAS $N); do
    for ALG in lvisam fastlivo2; do
      s=lv; [ $ALG = fastlivo2 ] && s=fl
      for KOL in $KOLLAR; do
        AD=${ON}_${s}_${KOL}_${D}_$k
        "$KOK/lvio/kos/kos.sh" $ALG $KOL $D $AD || { echo "$(date '+%F %T') $AD başlatılamadı, seri durdu"; exit 1; }
        python3 "$KOK/lvio/degerlendir/deg.py" $AD 2>/dev/null | tail -1
        sleep 10
      done
    done
  done
done
echo "$(date '+%F %T') seri bitti: $ON"
