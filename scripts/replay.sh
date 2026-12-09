#!/usr/bin/env bash
# Kayıtlı veriyi oynatır: ZED .svo2 (ZED SDK ile, derinlik GPU'da hesaplanır) + LiDAR/INS rosbag2.
#
# Hizalama: SVO baştan oynatılır. ZED karelerinin zaman damgası bag'in başlangıç anına
# ulaştığında bag --clock ile başlatılır. (Bu SVO'da kareler düzensiz aralıklı, ortalama ~3 fps;
# kare numarasından zaman hesaplanamıyor. Bu yüzden zaman damgası izleniyor.)
# Düğümler zaman damgalarıyla eşleştirdiği için ~1 s'lik başlatma farkı sonucu etkilemez.
#
# Ortam değişkenleriyle değiştirilebilir:
#   SVO, BAG        : /data altındaki dosya yolları
#   SVO_START_FRAME : SVO'yu bu kareden başlat (varsayılan 0)
#   BAG_RATE        : oynatma hızı (1.0 = gerçek zaman)
#   BAG_DURATION    : yalnızca N saniye oynat (boşsa tamamı)
set -euo pipefail

SVO=${SVO:-/data/zed_2025_11_23-16_43_15-003.svo2}
BAG=${BAG:-/data/rosbag2_2025_11_23-16_43_57}
SVO_START_FRAME=${SVO_START_FRAME:-0}
BAG_RATE=${BAG_RATE:-1.0}
BAG_DURATION=${BAG_DURATION:-}
ZED_CFG=/app/ros_ws/src/sensor_system/config/zed_param_overwrites_svo_replay.yaml

BAG_START=$(python3 - "$BAG/metadata.yaml" <<'EOF'
import sys, yaml
m = yaml.safe_load(open(sys.argv[1]))["rosbag2_bagfile_information"]
print(m["starting_time"]["nanoseconds_since_epoch"] / 1e9)
EOF
)
echo "[replay] bag başlangıcı: $BAG_START"

cleanup() { kill 0 2>/dev/null || true; }
trap cleanup EXIT INT TERM

ros2 launch zed_wrapper zed_camera.launch.py \
    camera_model:=zed2i \
    svo_path:="$SVO" \
    ros_params_override_path:="$ZED_CFG" \
    param_overrides:="svo.play_from_frame:=${SVO_START_FRAME}" \
    publish_urdf:=true publish_tf:=false publish_map_tf:=false publish_svo_clock:=false \
    use_sim_time:=false &

echo "[replay] ZED karelerinin bag başlangıcına gelmesi bekleniyor..."
STAMP=$(python3 - "$BAG_START" <<'EOF'
import sys
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo

target = float(sys.argv[1]) - 0.5
rclpy.init()
node = Node("replay_waiter")
found = {}

def cb(msg):
    s = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
    if s >= target:
        found["s"] = s

node.create_subscription(CameraInfo, "/zed/zed_node/left/color/rect/camera_info", cb,
                         qos_profile_sensor_data)
while rclpy.ok() and "s" not in found:
    rclpy.spin_once(node, timeout_sec=0.5)
print(f"{found['s']:.9f}")
node.destroy_node()
rclpy.shutdown()
EOF
)
OFFSET=$(python3 -c "print(max(0.0, $STAMP - $BAG_START + 1.0))")
echo "[replay] ZED karesi: $STAMP  ->  bag --start-offset $OFFSET s"

PLAY_ARGS=(--clock 100 --rate "$BAG_RATE" --start-offset "$OFFSET" --disable-keyboard-controls
           --topics /velodyne_packets /ArdicLabs/Arnav/Gnss_Ins_data /arnav/rtk)
if [ -n "$BAG_DURATION" ]; then
    # Humble'da --playback-duration yok; süre dolunca oynatıcı durdurulur.
    timeout --foreground --signal=INT "$BAG_DURATION" ros2 bag play "$BAG" "${PLAY_ARGS[@]}" || true
else
    ros2 bag play "$BAG" "${PLAY_ARGS[@]}"
fi
echo "[replay] bag bitti."
wait
