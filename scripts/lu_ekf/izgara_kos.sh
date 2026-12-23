#!/usr/bin/env bash
# Tarama sayısı x poz kaynağı ızgarası odometri koşuları (ana makinede). Kullanım: izgara_kos.sh <04|01> <ad> [<ad> ...]
# Kuru başlatma: BAG_DURATION=150 izgara_kos.sh 04 ti04_kuru1
# Kollar: zed + pg_ideal_teker, pg_ideal_ti, pg_ideal (5 tarama) + pg_ideal_teker10, pg_ideal_ti10, pg_ideal10 (10 tarama);
# hepsi ideal_lidar (deskew), pg_son PG ayarı, görünürlük denetimi açık (PG_VISIBILITY=true, tau 0.2).
# Ortak (çözünürlük deneyiyle aynı RTAB-Map ayarı): ZED_IMU_GOVDE=true, ODOM_SIFIRLA=1, ODOM_BILGI=true, KUCUK_SHM_PROFIL,
# BAG_RATE (ortamdan, 1.0), BAG_DURATION (ortamdan; kuru başlatma için). Her koşudan önce ros2 daemon durdurulur ve
# fastdds shm temizlenir; koşular arasında 60 s.
set -u
KOK=/home/mehmet/papoulis-gerchberg-version-claude
cd "$KOK"
DIZI=$1; shift
case $DIZI in 04) BAG=/citrus/04_13D_Jackal;; 01) BAG=/citrus/01_13B_Jackal;; *) echo "dizi?"; exit 1;; esac
unset LU_HISTORY LU_MAX_NOKTA PG_ITER PG_FILTER PG_NCUTOFF PG_CROP_TOP PG_CROP_BOTTOM PG_CROP_LEFT PG_CROP_RIGHT PG_DIFF_MAX \
      PG_FINAL_FORCE PG_KEEP_LIDAR PG_HOLE_FILL PG_EXTRINSIC PG_NEAREST PG_LPF_PAD PG_AUTO_CROP PG_FILL_BETWEEN \
      PG_FILL_TAU PG_VISIBILITY_TAU PG_BOSLUK_GECERSIZ PG_BOSLUK_R PG_LPF_MASKELI PG_ZED_AGIRLIK PG_REHBER \
      PG_REHBER_R PG_REHBER_EPS ICP_DENEY LU_LIDAR_OFFSET OTOMATIK_DUR CITRUS_BAG ICP_HALKA KAMERASIZ OYNAT_KONULAR
GD="pg_ideal_teker pg_ideal_ti pg_ideal pg_ideal_teker10 pg_ideal_ti10 pg_ideal10"
for AD in "$@"; do
  if [ -s "results/$AD/degerlendirme/ozet.txt" ]; then echo "$AD zaten ölçülmüş, atlanıyor"; continue; fi
  if ! docker exec pg_claude nvidia-smi -L > /dev/null 2>&1; then echo "$(date '+%F %T') container GPU'yu görmüyor, durdu"; exit 1; fi
  docker exec pg_claude tmux has-session 2>/dev/null && { echo "hat çalışıyor, durdu"; exit 1; }
  docker exec pg_claude bash -lc 'source /etc/profile.d/sfitc.sh >/dev/null 2>&1; ros2 daemon stop; fastdds shm clean' > /dev/null 2>&1
  ( while true; do echo "$(date '+%F %T') $(cut -d' ' -f1-3 /proc/loadavg) $(nvidia-smi --query-gpu=utilization.gpu --format=csv,noheader)"; sleep 20; done ) >> "results/$AD.yuk.log" &
  YUK=$!
  echo "$(date '+%F %T') başladı: $AD ($DIZI, BAG_DURATION=${BAG_DURATION:-bütün kayıt}, hız ${BAG_RATE:-1.0})"
  env RUN_NAME=$AD CITRUS_BAG=$BAG ODOM_SIFIRLA=1 ODOM_BILGI=true ZED_IMU_GOVDE=true ICP_ODOM=false ODOM_3DOF=false \
    ODOM_F2M_YERCEKIMI=false KUCUK_SHM_PROFIL=/app/docker/fastdds_kucuk.xml BAG_RATE="${BAG_RATE:-1.0}" \
    BAG_DURATION="${BAG_DURATION:-}" BEKLE=1 GORSEL_DENEY="$GD" ANA_PG=false PG_VISIBILITY=true \
    IDEAL_TUM=/app/results/ref_poz/$DIZI/ref_C.tum IDEAL_TEKER_TUM=/app/results/ref_poz/$DIZI/teker.tum \
    IDEAL_TI_TUM=/app/results/microstrain/ekf/$DIZI.tum \
    timeout 5400 ./scripts/citrusfarm_run.sh > "results/$AD.run.log" 2>&1
  kod=$?
  kill $YUK 2>/dev/null
  if [ $kod -eq 124 ]; then
    echo "$(date '+%F %T') $AD 90 dakikayı aştı; bu betiğin başlattığı hat scripts/stop.sh ile durduruluyor"
    ./scripts/stop.sh >> "results/$AD.run.log" 2>&1
  fi
  echo "$(date '+%F %T') bitti: $AD (çıkış $kod)"
  DEG_NICE=5 ./scripts/citrusfarm_degerlendir.sh "$AD" >> "results/$AD.run.log" 2>&1 || echo "  $AD değerlendirilemedi"
  python3 results/cozunurluk/kare.py "$AD" 2>&1 | tail -12
  for z in iw16 iti16 i16 iw16n10 iti16n10 i16n10; do
    echo "  görünürlük $z: $(grep -h 'karede noktaların' results/$AD.$z.pg.log 2>/dev/null | tail -1 | sed 's/.*\] //')"
  done
  cat "results/$AD/degerlendirme/ozet.txt" 2>/dev/null
  docker exec pg_claude bash -lc 'source /etc/profile.d/sfitc.sh >/dev/null 2>&1; ros2 daemon stop' > /dev/null 2>&1
  sleep 60
done
echo "$(date '+%F %T') seri bitti"
