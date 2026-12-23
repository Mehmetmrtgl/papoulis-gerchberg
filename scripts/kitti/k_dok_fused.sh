#!/usr/bin/env bash
# Füzyon kollarının seyrek kare dökümü (her 10. kare): ORB noktalarında düz zemin denetimi için (k_sgbm_zemin.py).
set -u
K=/home/mehmet/veri/kitti
for d in 05 07 09; do
  [ -s $K/panel/${d}_dokf.npz.dok.npz ] && continue
  echo "$(date '+%F %T') $d başladı"
  docker exec -e HARNESS_GPU=1 -e OMP_NUM_THREADS=2 -e CUPY_CACHE_DIR=/app/results/.cupy_cache pg_claude bash -lc \
    "cd /tmp && python3 -I /app/scripts/kitti/k_derinlik.py $d /kitti/panel/${d}_dokf.npz --kollar pg_16_1,pg_16_10,pg_16_10_gt \
     --adim 10 --dok /kitti/panel/${d}_dokf.npz.dok.npz" > $K/panel/${d}_dokf.log 2>&1
  echo "$(date '+%F %T') $d bitti (çıkış $?)"
done
