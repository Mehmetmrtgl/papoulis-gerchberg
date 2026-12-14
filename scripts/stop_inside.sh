#!/usr/bin/env bash
# Container içinde çalışır (stop.sh çağırır). Ayrı dosyada olması, pkill -f desenlerinin
# bu betiğin kendi komut satırıyla eşleşmesini önler.
set -u
PATTERN='ros2 launch|ros2 run|ros2 bag|component_container|rtabmap|rgbd_odometry|velodyne_transform|ekf_node|navsat_transform|static_transform_publisher|robot_state_publisher|/lib/sfitc|/lib/sensor_system|/scripts/replay.sh|/scripts/citrusfarm_oynat.sh|/scripts/lu_ekf/ekf_kovaryans.py'

if pkill -INT -f "ros2 bag record"; then
    echo "Sonuç kaydı kapatılıyor..."
    for _ in $(seq 1 30); do pgrep -f "ros2 bag record" >/dev/null || break; sleep 1; done
fi
tmux kill-server 2>/dev/null
pkill -INT -f "$PATTERN"
for _ in $(seq 1 10); do pgrep -f "$PATTERN" >/dev/null || break; sleep 1; done
pkill -KILL -f "$PATTERN"
echo "Pipeline durduruldu."
