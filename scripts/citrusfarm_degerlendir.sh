#!/usr/bin/env bash
# Host'ta çalıştır. Bir ya da birkaç CitrusFarm koşusunun odometrisini referansla (GPS-RTK, /gps/fix/odometry)
# karşılaştırır (ICP_ODOM=true koşularında pg_derinlik ve lidar kollarını da). Kullanım:  ./scripts/citrusfarm_degerlendir.sh <RUN_NAME> [<RUN_NAME> ...]
#
# Ölçüt: evo ile APE (mutlak konum hatası), tezdeki gibi:
#   evo_ape tum gt.tum kol.tum -a --t_max_diff 0.05     (SE(3) hizalama, ölçek yok; RMSE, metre)
# İki sayı verilir:
#   APE        : RTAB-Map'in yayınladığı bütün pozlar. İz kaybolunca RTAB-Map (0,0,0) yayınlar; bunlar da sayılır.
#   APE_temiz  : (0,0,0) pozları çıkarılmış. İz kaybı yoksa ikisi aynıdır.
# Çıktılar: results/<RUN_NAME>/degerlendirme/ (TUM dosyaları, ozet.txt, yorunge_trajectories.png;
#   bölüm bölüm ölçütler: bolumler.txt, bolumler.csv, bolum_listesi.csv, bolumler.png; bkz. bolum_degerlendir.py)
# Seçenekler (ortam değişkeni):
#   GPS_CERCEVESI=true  kestirimler APE'den önce GPS alıcısının merkezine taşınır: p + R·l, l = base_link -> gps_rtk
#                       (veri setinin 04 ve 05 kalibrasyonları; scripts/tum_gps_cercevesi.py). Çıktılar
#                       results/<RUN_NAME>/degerlendirme_gps/ klasörüne yazılır, degerlendirme/ değişmez.
#                       Varsayılan false: base_link konumu doğrudan GPS alıcısının konumuyla karşılaştırılır.
#   DEG_NICE=<n>        container'daki değerlendirme süreçlerinin nice değeri (varsayılan 0)
set -euo pipefail
[ $# -ge 1 ] || { echo "Kullanım: $0 <RUN_NAME> [...]" >&2; exit 1; }
for ad in "$@"; do
  docker exec -e AD="$ad" -e GPS_CERCEVESI="${GPS_CERCEVESI:-false}" -e MPLBACKEND=Agg pg_claude \
    nice -n "${DEG_NICE:-0}" bash -c '
set -euo pipefail
export PATH=/opt/arac/bin:$PATH
evo_config set plot_backend Agg > /dev/null 2>&1 || true
K=/app/results/$AD
[ -d "$K/odom" ] || { echo "$AD: $K/odom yok" >&2; exit 1; }
DEG=degerlendirme
if [ "$GPS_CERCEVESI" = true ]; then DEG=degerlendirme_gps; fi
rm -rf "$K/$DEG"; mkdir -p "$K/$DEG"; cd "$K/$DEG"
# Kayıtta mesajı olan kollar (evo, kayıtta olmayan bir topic istenirse hiçbirini çıkarmıyor).
# ICP_ODOM=true koşularında yalnız derinlikten iki kol daha var: pg_derinlik, lidar. GORSEL_DENEY koşularında ek görsel
# kollar: pg_son, seyrek1, seyrek10, pg_ekf, pg_teker, pg_teker_olcek, pg_teker_imu, ızgara kolları pg_ideal_ti, pg_ideal10,
# pg_ideal_teker10, pg_ideal_ti10.
VAR=$(python3 - <<PY
import yaml
m = yaml.safe_load(open("../odom/metadata.yaml"))["rosbag2_bagfile_information"]
n = {t["topic_metadata"]["name"]: t["message_count"] for t in m["topics_with_message_count"]}
KOLLAR = ("zed", "pg", "pg_derinlik", "lidar", "d_kontrol", "d_lidar_pikseli", "d_zed", "d_seyrek", "d_eslesme", "d_eslesme_kontrol",
          "pg_son", "seyrek1", "seyrek10", "pg_ekf", "pg_teker",
          "pg_teker_olcek",
          "pg_son_r8", "pg_son_r4", "pg_teker_r8", "pg_teker_r4", "pg_ideal", "pg_ideal_r8", "pg_ideal_r4",
          "pg_ideal_teker", "pg_teker_imu", "pg_ideal_ti", "pg_ideal10", "pg_ideal_teker10", "pg_ideal_ti10",
          "seyrek1_maskesiz", "seyrek1_r8_maskesiz", "seyrek1_r4_maskesiz", "seyrek_ideal_maskesiz", "seyrek_ti1", "seyrek_ti10",
          "icp_r16", "icp_r8", "icp_r4", "kamerasiz_r16", "kamerasiz_r8", "kamerasiz_r4")
print(" ".join(k for k in KOLLAR if n.get("/rtabmap/" + k + "/odom", 0) > 0))
PY
)
TOPICLER=""; for k in $VAR; do TOPICLER="$TOPICLER /rtabmap/$k/odom"; done
EK=""; for k in $VAR; do case $k in pg_derinlik|lidar|d_*|pg_son|seyrek1|seyrek10|pg_ekf|pg_teker|pg_teker_olcek|pg_teker_imu|pg_son_r*|pg_teker_r*|pg_ideal*|seyrek*_maskesiz|seyrek_ti*|icp_r*|kamerasiz_r*) EK="$EK $k";; esac; done
evo_traj bag2 ../odom /gps/fix/odometry $TOPICLER --save_as_tum > evo_traj.log 2>&1 || true
[ -s gps_fix_odometry.tum ] || { echo "$AD: kayıtta referans (/gps/fix/odometry) yok" >&2; exit 1; }
# GPS_CERCEVESI=true: kestirimler GPS alıcısının merkezine taşınır; (0,0,0) iz kaybı pozları olduğu gibi kalır.
if [ "$DEG" = degerlendirme_gps ]; then
  KESTIRIM=$(ls rtabmap_*_odom.tum 2>/dev/null || true)
  if [ -n "$KESTIRIM" ]; then python3 /app/scripts/tum_gps_cercevesi.py $KESTIRIM > cerceve.txt; fi
fi
: > ozet.txt
for kol in zed pg $EK; do
  T=rtabmap_${kol}_odom.tum
  if [ ! -s $T ]; then
    printf "%-24s %-17s odometri yok\n" "$AD" $kol | tee -a ozet.txt; continue
  fi
  # İz kaybı pozlarını (tam (0,0,0)) ayır.
  python3 - $T <<EOF
import sys, numpy as np
f = sys.argv[1]
a = np.loadtxt(f, ndmin=2)
s = np.all(a[:, 1:4] == 0.0, axis=1)
np.savetxt(f[:-4] + "_temiz.tum", a[~s], fmt="%.9f")
open(f[:-4] + "_sifir.txt", "w").write(f"{int(s.sum())} {len(a)} {a[-1,0]-a[0,0]:.1f}\n")
EOF
  read SIFIR TOPLAM SURE < ${T%.tum}_sifir.txt
  g() { awk -v k=rmse "\$1==k {printf \"%.3f\", \$2}" <<<"$1"; }
  if [ "$(wc -l < ${T%.tum}_temiz.tum)" -lt 10 ]; then
    printf "%-24s %-17s APE %8s m   APE_temiz %8s m   iz_kaybi %d/%d poz   KAYIP (baştan)\n" \
      "$AD" $kol - - $SIFIR $TOPLAM | tee -a ozet.txt; continue
  fi
  A=$(evo_ape tum gps_fix_odometry.tum $T -a --t_max_diff 0.05 2>&1)
  B=$(evo_ape tum gps_fix_odometry.tum ${T%.tum}_temiz.tum -a --t_max_diff 0.05 2>&1)
  printf "%-24s %-17s APE %8s m   APE_temiz %8s m   iz_kaybi %d/%d poz   süre %s s\n" \
    "$AD" $kol "$(g "$A")" "$(g "$B")" $SIFIR $TOPLAM $SURE | tee -a ozet.txt
done
# Yörünge çizimi (iz kaybı pozları çıkarılmış, referansa hizalı, üstten görünüş).
TEMIZ=$(ls rtabmap_*_odom_temiz.tum 2>/dev/null || true)
if [ -n "$TEMIZ" ]; then
  evo_traj tum $TEMIZ --ref gps_fix_odometry.tum -a --t_max_diff 0.05 --plot_mode xy \
    --save_plot yorunge.png > evo_plot.log 2>&1 || echo "$AD: çizim yapılamadı (evo_plot.log)"
fi
# Bölüm bölüm (düz sıra / dönüş) ölçütleri; yatay ve dikey APE parçaları. ozet.txt bundan etkilenmez.
python3 /app/scripts/bolum_degerlendir.py --dizin "$DEG" "$K" > bolum.log 2>&1 \
  || echo "$AD: bölüm değerlendirmesi yapılamadı ($DEG/bolum.log)"
'
done
