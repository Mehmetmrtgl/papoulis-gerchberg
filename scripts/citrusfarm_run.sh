#!/usr/bin/env bash
# Host'ta çalıştır. CitrusFarm hattını başlatır (container'ı açar, çalışma alanını derler, tmuxp ile başlatır).
#
# Parametreler ortam değişkeniyle verilir (verilmezse citrusfarm.yaml'daki varsayılanlar):
#   RUN_NAME      sonuç klasörü: results/<RUN_NAME>/                    (varsayılan: citrus)
#   LU_HISTORY    H, LU kayan pencere boyu                              (10)
#   LU_MAX_NOKTA  LU'da tarama başına en çok nokta; 0: ilk taramanın boyu, daha büyük taramaların sonu atılır
#                 (bilinen sorun 5); 32000: hiçbir nokta atılmaz        (0)
#   PG_ITER       I, PG yineleme sayısı                                 (10)
#   PG_FILTER     gaussian | butterworth | brick_wall                  (gaussian)
#   PG_NCUTOFF    normalize kesim frekansı                              (0.16)
#   PG_CROP_TOP, PG_CROP_BOTTOM, PG_CROP_LEFT, PG_CROP_RIGHT  kırpma payları, piksel (167 213 47 7;
#                 tezin 1080p değerleri 250 320 70 10)
#   PG_DIFF_MAX   ZED–LiDAR farkı üst sınırı, m                          (50.0)
#   PG_FINAL_FORCE  true: PG'den çıkarken LiDAR'ı bir kez daha yerine koy (true)
#   PG_KEEP_LIDAR   true: ZED'in ölçmediği ama LiDAR'ın ölçtüğü pikselleri silme (true)
#   PG_HOLE_FILL    ZED boşluklarında PG'nin başlangıcı: inpaint (tez) | lidar | zed (en yakın geçerli ZED) (lidar)
#   PG_EXTRINSIC    LiDAR→kamera: none (tez, kamera LiDAR'ın merkezinde) | tf (kalibrasyon)   (tf)
#   PG_NEAREST      true: pikselde en yakın LiDAR noktası (tez: buluttaki ilk, en eski)    (true)
#   PG_LPF_PAD      süzgeçten önce kenarlardan yansıtma payı, piksel; 0: tez (kenar sarması) (32)
#   PG_AUTO_CROP    true: bant her karede LiDAR'ın düştüğü alan; false: sabit PG_CROP_*     (true)
#   PG_FILL_BETWEEN true: ZED'in ölçmediği ama iki LiDAR çizgisi arasında kalan yeri de yayınla (false)
#   PG_FILL_TAU     ara doldurmada aynı yüzey sınırı; 0.2 = %20, -1.0 = sınır yok; ondalıklı (0.2)
#   PG_VISIBILITY   true: LU'nun eski taramalarından şimdiki yerden görünmeyen noktaları at (false)
#   PG_VISIBILITY_TAU  görünürlükte sınır; nokta önündeki yüzeyden en az bu oranda uzaksa atılır; ondalıklı (0.2)
#   PG_BOSLUK_GECERSIZ true: PG'den sonra ZED'in ölçmediği ve PG_BOSLUK_R px içinde girdi LiDAR'ı olmayan
#                 pikseller silinir; varsayılan ayarda etkisiz, PG_FILL_BETWEEN=true ile anlamlı (false)
#   PG_BOSLUK_R   PG_BOSLUK_GECERSIZ'in r'si, piksel (3)
#   PG_LPF_MASKELI true: maskeli (normalize) süzgeç; ZED'in ölçmediği LiDAR'sız pikseller sıfır ağırlıklı (false)
#   PG_ZED_AGIRLIK ZED'in her yinelemede yumuşak geri konması, a: (1 − a)·x + a·ZED; 0.0 kapalı; ondalıklı (0.0)
#   PG_REHBER     true: süzgeç adımı gri kamera rehberli ağırlıklı rehberli süzgeç (kenara duyarlı) (false)
#   PG_REHBER_R, PG_REHBER_EPS  rehberli süzgecin yarıçapı (px) ve eps'i (gri 0–1); eps ondalıklı (4, 0.001)
#   ICP_DENEY     ICP_ODOM=true iken ek deney kolları: kontrol lidar_pikseli zed seyrek (boş)
#   GORSEL_DENEY  ek görsel odometri kolları (boşlukla), aynı rgbd_odometry ayarı, yalnız derinlik kaynağı farklı:
#                 pg_son (Aşama 1'in son PG değişkeni: LU = 1 sınırsız, maskeli süzgeç, a = 0.25, 5 yineleme),
#                 seyrek1 / seyrek10 (yalnız LiDAR pikselleri; LU = 1 / 10, LU_MAX_NOKTA=32000)   (boş)
#   ODOM_BILGI    true: görsel kolların odom_info_lite'ı da kaydedilir (öznitelik, inlier, iz kaybı) (false)
#   ZED_IMU_GOVDE true: ZED IMU'su gövde kuralında (z yukarı); false: optik çerçeveyle aynı, tezdeki (false)
#   LU_LIDAR_OFFSET true: LU LiDAR'ın base_link'e göre konumunu (0.04 0 0.3787 m) hesaba katar (false)
#   ICP_ODOM      true: yalnız derinlikten ICP odometrisi de (pg_derinlik ve lidar kolları) (false)
#   ODOM_SIFIRLA  N > 0: görsel kollarda Odom/ResetCountdown=N (iz kaybında son pozdan yeniden başla) (boş)
#   ODOM_3DOF     true: bütün odometri kollarında Reg/Force3DoF (z, roll, pitch 0)          (false)
#   ODOM_F2M_YERCEKIMI true: görsel kollar F2F yerine F2M + yerel BA + IMU yerçekimi bağı;
#                 ZED_IMU_GOVDE=true ister, yoksa hat başlamaz                         (false)
#   BAG_RATE      oynatma hızı                                          (0.5)
#   BAG_DURATION  yalnızca ilk N saniyeyi oynat; boşsa bütün kayıt (1287 s)
#   OTOMATIK_DUR  1: kayıt bitince hat kendini durdurur                 (1)
#   CITRUS_BAG    oynatılacak bag (container içi yol)                   (/citrus/01_13B_Jackal)
#   BEKLE         1: bu betik hat bitene kadar bekler (art arda koşular için)
#   Çözünürlük deneyi (results/plan_cozunurluk.md; hepsi boşken hiçbir şey değişmez):
#   GORSEL_DENEY'e ek kollar: pg_son_r8 pg_son_r4 (LU = 1, 8/4 halka), pg_teker_r8 pg_teker_r4 (LU = 10 tekerlek),
#                 pg_ideal pg_ideal_r8 pg_ideal_r4 (ideal_lidar: şimdiki + 4 önceki tarama, IDEAL_TUM pozlarıyla, deskew),
#                 pg_ideal_teker (aynı düğüm, IDEAL_TEKER_TUM pozlarıyla), seyrek1_maskesiz seyrek1_r8_maskesiz
#                 seyrek1_r4_maskesiz seyrek_ideal_maskesiz (yalnız LiDAR pikselleri, Vis/DepthAsMask=false)
#   IDEAL_TUM, IDEAL_TEKER_TUM  ideal kolların poz dosyaları (container yolu)
#   MICROSTRAIN_BAG  pg_teker_imu kolunun Microstrain IMU bag'i (container yolu; boşsa <CITRUS_BAG>_microstrain)
#   IDEAL_TI_TUM  pg_ideal_ti / pg_ideal_ti10 kollarının pozları (tekerlek + IMU EKF'si TUM'u); pg_ideal10 /
#                 pg_ideal_teker10 / pg_ideal_ti10: aynı ideal_lidar düğümü, 10 tarama
#                 seyrek_ti1 / seyrek_ti10: yalnız LiDAR pikselleri (PG yok), IDEAL_TI_TUM pozlarıyla 1 / 10 tarama
#   ICP_HALKA     ham LiDAR ICP kolları: r16 r8 r4 (boş)
#   KAMERASIZ     kamerasız LiDAR + IMU + tekerlek kolları: r16 r8 r4; ZED_IMU_GOVDE=true ister (boş)
#   OYNAT_KONULAR yalnız bu konuları oynat (boşlukla; boş: hepsi)
#   ANA_PG        false: ana hattın LU, PG düğümü ve pg kolu başlamaz (true)
#   KUCUK_SHM_PROFIL boş değilse deney kollarının odometri süreçleri bu Fast DDS profiliyle (docker/fastdds_kucuk.xml)
#
# Örnek:  RUN_NAME=deneme BAG_DURATION=200 ./scripts/citrusfarm_run.sh
set -euo pipefail
KOK="$(cd "$(dirname "$0")/.." && pwd)"
cd "$KOK/docker"

DEGISKENLER=(RUN_NAME LU_HISTORY LU_MAX_NOKTA PG_ITER PG_FILTER PG_NCUTOFF PG_CROP_TOP PG_CROP_BOTTOM PG_CROP_LEFT
             PG_CROP_RIGHT PG_DIFF_MAX PG_FINAL_FORCE PG_KEEP_LIDAR PG_HOLE_FILL PG_EXTRINSIC PG_NEAREST PG_LPF_PAD PG_AUTO_CROP PG_FILL_BETWEEN PG_FILL_TAU PG_VISIBILITY PG_VISIBILITY_TAU PG_BOSLUK_GECERSIZ PG_BOSLUK_R PG_LPF_MASKELI PG_ZED_AGIRLIK PG_REHBER PG_REHBER_R PG_REHBER_EPS ICP_DENEY GORSEL_DENEY ODOM_BILGI ZED_IMU_GOVDE LU_LIDAR_OFFSET ICP_ODOM ODOM_3DOF ODOM_F2M_YERCEKIMI ODOM_SIFIRLA BAG_RATE BAG_DURATION OTOMATIK_DUR CITRUS_BAG
             IDEAL_TUM IDEAL_TEKER_TUM ICP_HALKA KAMERASIZ OYNAT_KONULAR KUCUK_SHM_PROFIL ANA_PG MICROSTRAIN_BAG IDEAL_TI_TUM)

docker compose up -d
# Değişen dosyalar için hızlı (artımlı) derleme.
docker exec pg_claude bash -lc 'mkdir -p /app/results && cd /app/ros_ws && colcon build --symlink-install \
    --cmake-args -DCMAKE_BUILD_TYPE=Release > /app/results/colcon_son.log 2>&1 \
    || { tail -30 /app/results/colcon_son.log; exit 1; }'

if docker exec pg_claude tmux has-session 2>/dev/null; then
    echo "Container'da bir hat zaten çalışıyor. Önce durdur: ./scripts/stop.sh" >&2
    exit 1
fi

ENV_ARGS=()
for k in "${DEGISKENLER[@]}"; do ENV_ARGS+=(-e "$k=${!k:-}"); done
AD=$(docker exec "${ENV_ARGS[@]}" pg_claude bash -lc '
  python3 - <<EOF
import os, yaml
cfg = yaml.safe_load(open("/app/citrusfarm.yaml"))
for k in "'"${DEGISKENLER[*]}"'".split():
    if os.environ.get(k):
        cfg["environment"][k] = os.environ[k]
e = cfg["environment"]
if str(e.get("ODOM_F2M_YERCEKIMI")).lower() == "true" and str(e.get("ZED_IMU_GOVDE")).lower() != "true":
    raise SystemExit("ODOM_F2M_YERCEKIMI=true için ZED_IMU_GOVDE=true gerekli: yerçekimi bağı IMU yöneliminden gelir (bilinen sorun 13)")
if "pg_ekf" in str(e.get("GORSEL_DENEY") or "").split() and str(e.get("ZED_IMU_GOVDE")).lower() != "true":
    raise SystemExit("GORSEL_DENEY içinde pg_ekf varsa ZED_IMU_GOVDE=true gerekli: EKF jiroskop kovaryansı ve sapması gövde kuralındaki IMU dönmesiyle hesaplandı")
gd = str(e.get("GORSEL_DENEY") or "").split()
if any(k.startswith("pg_ideal") and k != "pg_ideal_teker" or k == "seyrek_ideal_maskesiz" for k in gd) and not os.path.exists(str(e.get("IDEAL_TUM") or "/yok")):
    raise SystemExit("pg_ideal / seyrek_ideal_maskesiz kolları IDEAL_TUM ister (var olan bir TUM dosyası, container yolu)")
if any(k.startswith("pg_ideal_ti") or k.startswith("seyrek_ti") for k in gd) and not os.path.exists(str(e.get("IDEAL_TI_TUM") or "/yok")):
    raise SystemExit("pg_ideal_ti* / seyrek_ti* kolları IDEAL_TI_TUM ister (var olan bir TUM dosyası, container yolu)")
if "pg_ideal_teker" in gd and not os.path.exists(str(e.get("IDEAL_TEKER_TUM") or "/yok")):
    raise SystemExit("pg_ideal_teker kolu IDEAL_TEKER_TUM ister (var olan bir TUM dosyası, container yolu)")
if str(e.get("KAMERASIZ") or "").strip() and str(e.get("ZED_IMU_GOVDE")).lower() != "true":
    raise SystemExit("KAMERASIZ kolları ZED_IMU_GOVDE=true ister: IMU yönelimi gövde kuralında olmalı")
yaml.safe_dump(cfg, open("/tmp/citrusfarm_run.yaml", "w"), sort_keys=False, allow_unicode=True)
ad = cfg["environment"]["RUN_NAME"]
os.makedirs(f"/app/results/{ad}", exist_ok=True)
with open(f"/app/results/{ad}/parametreler.txt", "w") as f:
    for k, v in cfg["environment"].items():
        f.write(f"{k}={v}\n")
print(ad)
EOF')
if [ -e "$KOK/results/$AD/odom" ]; then
    echo "results/$AD/odom zaten var. Başka bir RUN_NAME ver ya da o klasörü taşı." >&2
    exit 1
fi
# Hangi kodla koşulduğu (dal ve commit) sonuçla birlikte saklanır.
{ echo "git_dal=$(git -C "$KOK" rev-parse --abbrev-ref HEAD)"
  echo "git_commit=$(git -C "$KOK" rev-parse --short HEAD)"
  echo "git_degisiklik_var=$([ -n "$(git -C "$KOK" status --porcelain)" ] && echo evet || echo hayir)"
} >> "$KOK/results/$AD/parametreler.txt"
cat "$KOK/results/$AD/parametreler.txt"

docker exec pg_claude bash -lc 'tmuxp load -d -y /tmp/citrusfarm_run.yaml' >/dev/null
echo
echo "Hat başladı: results/$AD/"
echo "İzlemek için:  docker exec -it pg_claude tmux attach -t citrus"
echo "(pencere değiştirme: Ctrl-b n / Ctrl-b p, ayrılma: Ctrl-b d)"
echo "Kayıt bitince hat kendiliğinden durur. Elle durdurmak için:  ./scripts/stop.sh"
echo "Sonra değerlendirme:  ./scripts/citrusfarm_degerlendir.sh $AD"

if [ "${BEKLE:-0}" = "1" ]; then
    while docker exec pg_claude tmux has-session 2>/dev/null; do sleep 15; done
    echo "Hat durdu: $(cat "$KOK/results/$AD/oynatma_bitti.txt" 2>/dev/null || echo 'oynatma bitmeden durdu')"
fi
