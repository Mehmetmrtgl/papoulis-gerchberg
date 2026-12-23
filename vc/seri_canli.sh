#!/usr/bin/env bash
# Canlı koşu dizisi (aynı anda tek koşu; kilit koşu betiğinde): seri_canli.sh <kos_lv2.sh|kos_flc.sh> <iş dosyası>. Dosya her koşudan sonra yeniden okunur.
# <iş dosyası>.dur varsa sonraki koşu başlamaz. Satır: koşu betiğinin argümanları.
cd "$(dirname "$0")/.."; i=1
while true; do
  l=$(sed -n "${i}p" "$2"); [ -z "$l" ] && break; [ -e "$2.dur" ] && break
  ./vc/$1 $l < /dev/null; i=$((i + 1))
done; echo BİTTİ
