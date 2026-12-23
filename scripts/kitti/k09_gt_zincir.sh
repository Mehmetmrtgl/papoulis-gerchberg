#!/usr/bin/env bash
# KITTI 09 inceleme: GT pozlu birikim başvurusuyla bag + seyrek kare dökümü (SGBM zemin sapması) + 10 odometri koşusu.
set -u
K=/home/mehmet/veri/kitti
cd /home/mehmet/papoulis-gerchberg-version-claude
echo "$(date '+%F %T') bag başladı"
[ -d $K/bag/09_gt ] || docker exec -e HARNESS_GPU=1 -e OMP_NUM_THREADS=2 -e CUPY_CACHE_DIR=/app/results/.cupy_cache pg_claude bash -lc \
  "source /opt/ros/humble/setup.bash; source /app/ros_ws/install/setup.bash; cd /tmp && \
   python3 -I /app/scripts/kitti/k_derinlik.py 09 /kitti/derinlik/09_gtbag.npz --kollar pg_16_1,pg_16_10,pg_16_10_gt \
   --bag /kitti/bag/09_gt --bag_kollar stereo,pg_16_1,pg_16_10,pg_16_10_gt" > $K/derinlik/09_gtbag.log 2>&1
[ -s $K/derinlik/09_gtbag.npz ] || { echo "$(date '+%F %T') bag üretilemedi, durdu"; exit 1; }
echo "$(date '+%F %T') bag bitti; kare dökümü (her 10. kare)"
[ -s $K/panel/09_dok10.npz ] || docker exec -e HARNESS_GPU=1 -e OMP_NUM_THREADS=2 -e CUPY_CACHE_DIR=/app/results/.cupy_cache pg_claude bash -lc \
  "cd /tmp && python3 -I /app/scripts/kitti/k_derinlik.py 09 /kitti/panel/09_dok10.npz --kollar pg_16_1 --adim 10 \
   --dok /kitti/panel/09_dok10.npz.dok.npz" > $K/panel/09_dok10.log 2>&1
echo "$(date '+%F %T') döküm bitti (çıkış $?); odometri"
sleep 30
KITTI_BAG=/kitti/bag/09_gt KOLLAR="stereo pg_16_1 pg_16_10 pg_16_10_gt" scripts/kitti/k_odom_kos.sh 09 1.0 \
  k09gt_1 k09gt_2 k09gt_3 k09gt_4 k09gt_5 k09gt_6 k09gt_7 k09gt_8 k09gt_9 k09gt_10
echo "$(date '+%F %T') zincir bitti"
