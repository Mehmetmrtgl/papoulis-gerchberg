#!/usr/bin/env bash
# LVI-SAM canlı serisi (aynı anda tek koşu; kilit kos_lv2.sh'te): seri_lv.sh <iş dosyası>. Dosya her koşudan sonra yeniden okunur (sona ekleme olur);
# <iş dosyası>.dur varsa sonraki koşu başlamaz. Satır: <ad> <dizi> <bag> <N_SCAN> <süre> <ikili sürüm> [parametre ...]
cd "$(dirname "$0")/.."; i=1
while true; do
  l=$(sed -n "${i}p" "$1"); [ -z "$l" ] && break; [ -e "$1.dur" ] && break
  ./vc/kos_lv2.sh $l < /dev/null; i=$((i + 1))
done; echo BİTTİ
