#!/usr/bin/env bash
# Host'ta çalıştır. Pipeline'ı durdurur. Sonuç kaydı (ros2 bag record) önce Ctrl-C ile kapatılır,
# yoksa mcap dosyasının metadata'sı yazılmaz.
exec docker exec sfitc_tez bash /app/scripts/stop_inside.sh
