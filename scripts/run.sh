#!/usr/bin/env bash
# Host'ta çalıştır. Container'ı başlatır, gerekirse çalışma alanını derler, pipeline'ı başlatır.
#
# Parametreler ortam değişkeniyle verilir (verilmezse pipeline.yaml'daki varsayılanlar):
#   RUN_NAME      sonuç klasörü adı: results/<RUN_NAME>/          (varsayılan: run)
#   LU_HISTORY    tezdeki H, LU kayan pencere boyu                  (varsayılan: 3)
#   PG_ITER       tezdeki I, PG iterasyon sayısı                    (varsayılan: 10)
#   PG_FILTER     gaussian | butterworth | brick_wall              (varsayılan: gaussian)
#   PG_NCUTOFF    normalize kesim frekansı                          (varsayılan: 0.16)
#   BAG_DURATION  yalnızca N saniye oynat; boşsa tüm kayıt (~26 dk)
#
# Örnek:  RUN_NAME=h10_i100 LU_HISTORY=10 PG_ITER=100 ./scripts/run.sh
set -euo pipefail
cd "$(dirname "$0")/../docker"

docker compose up -d
docker exec sfitc_tez bash -lc '
  if [ ! -f /app/ros_ws/install/setup.bash ]; then
    cd /app/ros_ws && colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
  fi'

if docker exec sfitc_tez tmux has-session -t sfitc 2>/dev/null; then
    echo "Pipeline zaten çalışıyor. Önce durdur: ./scripts/stop.sh" >&2
    exit 1
fi

docker exec \
    -e RUN_NAME="${RUN_NAME:-}" -e LU_HISTORY="${LU_HISTORY:-}" -e PG_ITER="${PG_ITER:-}" \
    -e PG_FILTER="${PG_FILTER:-}" -e PG_NCUTOFF="${PG_NCUTOFF:-}" -e BAG_DURATION="${BAG_DURATION:-}" \
    sfitc_tez bash -lc '
  python3 - <<EOF
import os, yaml
cfg = yaml.safe_load(open("/app/pipeline.yaml"))
for k in ("RUN_NAME", "LU_HISTORY", "PG_ITER", "PG_FILTER", "PG_NCUTOFF", "BAG_DURATION"):
    if os.environ.get(k):
        cfg["environment"][k] = os.environ[k]
yaml.safe_dump(cfg, open("/tmp/pipeline_run.yaml", "w"), sort_keys=False, allow_unicode=True)
print("Parametreler:", cfg["environment"])
EOF
  tmuxp load -d -y /tmp/pipeline_run.yaml'

echo
echo "Pipeline başladı. İzlemek için:  docker exec -it sfitc_tez tmux attach -t sfitc"
echo "(tmux içinde pencere değiştirme: Ctrl-b n / Ctrl-b p, ayrılma: Ctrl-b d)"
echo "Bag bittiğinde (veri penceresinde '[replay] bag bitti.') durdurmak için:  ./scripts/stop.sh"
