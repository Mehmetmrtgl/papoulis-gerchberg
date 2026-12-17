#!/usr/bin/env bash
# Tek LVIO koşusu, lvio_noetic container'ının içinde. kos.sh çağırır: ic_kos.sh <lvisam|fastlivo2> <ad> <koşu klasörü> <bag klasörü>
set -u
ALG=$1; AD=$2; RD=$3; BD=$4
source /opt/ros/noetic/setup.bash
source /lvio/lvio_ws/devel/setup.bash
export ROS_MASTER_URI=http://localhost:11411 ROS_LOG_DIR=$RD/log ROS_HOME=$RD/rhome
mkdir -p "$ROS_LOG_DIR" "$ROS_HOME"
read -r KONULAR < "$RD/cfg/konular.txt"
EK=$(sed -n 2p "$RD/cfg/konular.txt")
BAGS="$BD/temel.bag $BD/imu.bag"
[ "$EK" = onhesap ] && BAGS="$BAGS $BD/onhesap.bag"
[ "$EK" = hibrit ] && BAGS="$BAGS $BD/hibrit15.bag"
[ "$EK" = kamera ] && BAGS="$BAGS $BD/kamera.bag"   # KITTI kanal deneyi (lvio/kitti)
roscore -p 11411 > "$RD/roscore.log" 2>&1 &
RC=$!
for i in $(seq 1 50); do rosparam list > /dev/null 2>&1 && break; sleep 0.2; done
if [ "$ALG" = lvisam ]; then
  roslaunch /lvio/lvio/config/lvi_sam.launch lidar_yaml:=$RD/cfg/params_lidar.yaml camera_yaml:=$RD/cfg/params_camera.yaml \
    > "$RD/launch.log" 2>&1 &
  CIKTI="/lvi_sam/lidar/mapping/odometry /lvi_sam/vins/odometry/odometry ${EK_KAYIT:-}"
  ADLAR="lvi_sam_"
else
  rm -f /lvio/lvio_ws/src/FAST-LIVO2/Log/result/$AD.txt
  roslaunch /lvio/lvio/config/fastlivo2.launch cfg:=$RD/cfg/fastlivo2.yaml cam:=$RD/cfg/camera.yaml > "$RD/launch.log" 2>&1 &
  CIKTI="/aft_mapped_to_init"
  ADLAR="fastlivo_mappin"
fi
RL=$!
sleep 4
rosbag record -q -O "$RD/cikti.bag" $CIKTI > "$RD/record.log" 2>&1 &
RR=$!
sleep 1
T0=$(date +%s.%N)
rosbag play -q -d 1 $BAGS --topics $KONULAR > "$RD/play.log" 2>&1
PLAY=$?
T1=$(date +%s.%N)
# işlemenin bitmesini bekle: çıktı 10 s boyunca büyümezse (en çok 900 s)
izle() { if [ "$ALG" = lvisam ]; then stat -c %s "$RD/cikti.bag.active" 2>/dev/null || echo 0; else stat -c %s /lvio/lvio_ws/src/FAST-LIVO2/Log/result/$AD.txt 2>/dev/null || echo 0; fi; }
onceki=-1; sabit=0
for i in $(seq 1 900); do
  s=$(izle); if [ "$s" = "$onceki" ]; then sabit=$((sabit + 1)); else sabit=0; fi
  onceki=$s; [ $sabit -ge 10 ] && break
  kill -0 $RL 2>/dev/null || break
  sleep 1
done
T2=$(date +%s.%N)
CANLI=1; kill -0 $RL 2>/dev/null || CANLI=0
# düğümlerin CPU süresi (s)
ps -eo pid,comm,times --no-headers | awk -v a="$ADLAR" 'index($2, a) == 1 {print $2, $3}' > "$RD/cpu.txt"
kill -INT $RR; wait $RR 2>/dev/null
kill -INT $RL; for i in $(seq 1 30); do kill -0 $RL 2>/dev/null || break; sleep 0.5; done; kill -9 $RL 2>/dev/null
kill -INT $RC; wait $RC 2>/dev/null
[ "$ALG" = fastlivo2 ] && cp /lvio/lvio_ws/src/FAST-LIVO2/Log/result/$AD.txt "$RD/fastlivo2_poz.txt" 2>/dev/null
python3 - "$RD" "$T0" "$T1" "$T2" "$PLAY" "$CANLI" <<'PY'
import json, sys
rd, t0, t1, t2, play, canli = sys.argv[1:]
json.dump({"oynatma_s": float(t1) - float(t0), "bitis_bekleme_s": float(t2) - float(t1), "play_cikis": int(play),
           "dugumler_oynatma_sonunda_canli": int(canli)}, open(f"{rd}/zaman.json", "w"), indent=1)
PY
