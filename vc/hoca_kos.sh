#!/usr/bin/env bash
# hoca_girdi.py bulutlarıyla FAST-LIVO2 koşuları (Codex'in düzeni: önceden seyreltilmiş, PG yalnız güncellemede; ikili fl_3): hoca_kos.sh <iş dosyası> <"kol ..."> <"faz ..."> <"dizi ...">
# Her dizinin parçaları tamam olunca satırları iş dosyasına eklenir; koşturan: vc/seri.py
set -u; cd "$(dirname "$0")/.."; L=$1; F=(a b c); declare -A N=([07]=16 [09]=24 [05]=40)
AZ="preprocess/point_filter_num=1 lvio/isaret_mod=1 vc/ayri_voksel=true"
for f in $3; do for d in $4; do for k in $2; do
  until [ "$(ls veri/bag/$d/h$k${F[$f]}[0-9]*.bag 2>/dev/null | wc -l)" = "${N[$d]}" ]; do sleep 2; done
  echo "kos_fl5.sh h${k}_${d}_f$f $d h$k${F[$f]} 64 3 $AZ" >> $L
done; done; done
