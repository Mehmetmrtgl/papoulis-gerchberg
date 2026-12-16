#!/usr/bin/env bash
# TartanGround alt kümesini Hugging Face'ten indirir (veri CC BY 4.0; theairlabcmu/TartanGround). Zip'ler açılmaz;
# betikler zip'in içinden okur. Hedef container'ın gördüğü yer: TG_KOK (varsayılan /home/mehmet/veri/citrus_farm_ros2/
# tartanground = container'da /citrus/tartanground). Yarım kalan dosyada kaldığı yerden devam eder (curl -C -).
# Kullanım: indir.sh <ortam> <yörünge> [modalite ...]   ör. indir.sh SeasonalForestAutumn P1000
set -u
B=https://huggingface.co/datasets/theairlabcmu/TartanGround/resolve/main
E=$1; T=$2; shift 2
M=${*:-"metadata imu lidar image_lcam_front image_rcam_front depth_lcam_front depth_lcam_back depth_lcam_left depth_lcam_right"}
D=${TG_KOK:-/home/mehmet/veri/citrus_farm_ros2/tartanground}/$E/Data_diff/$T; mkdir -p "$D"
for m in $M; do
  f=$D/$m.zip
  if [ -s "$f" ] && [ ! -f "$f.eksik" ]; then echo "$(date '+%T') var: $E/$T/$m"; continue; fi
  touch "$f.eksik"
  if curl -sSL --fail --retry 5 --retry-delay 10 -C - -o "$f" "$B/$E/Data_diff/$T/$m.zip"; then
    rm -f "$f.eksik"; echo "$(date '+%T') indi: $E/$T/$m $(du -h "$f" | cut -f1)"
  else echo "$(date '+%T') HATA: $E/$T/$m"; fi
done
echo "$(date '+%T') bitti: $E/$T"
