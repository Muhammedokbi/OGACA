#!/usr/bin/env bash
# LIO-SAM ile parkur haritası çıkarır. Önce MAVROS ve LiDAR çalışıyor olmalı
# (araç ekranı > Servisler). Araç parkurda yavaşça sürülür; Ctrl+C ile durunca
# harita ~/ogaca-haritalar/ altına kaydedilir.
#   ./harita_baslat.sh            # kayıt
#   ./harita_baslat.sh --rviz     # RViz ile izleyerek
set -eo pipefail
BURASI="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
KOK="$(cd -- "$BURASI/../.." && pwd)"
HARITA_DIZIN="${OGACA_HARITA_DIZIN:-$HOME/ogaca-haritalar}"
mkdir -p "$HARITA_DIZIN"

source /opt/ros/jazzy/setup.bash
[[ -f "$KOK/install/setup.bash" ]] && source "$KOK/install/setup.bash"
export ROS_DOMAIN_ID=0
unset ROS_LOCALHOST_ONLY

if ! ros2 pkg prefix lio_sam >/dev/null 2>&1; then
  echo "lio_sam paketi bulunamadı. Docker imajında hazır gelir; elle kurmak için" >&2
  echo "navigation/haritalama/README.md dosyasına bakın." >&2
  exit 1
fi

# Parametre dosyasındaki kayıt dizinini bu çalıştırma için güncelle
PARAM="$(mktemp --suffix=.yaml)"
sed "s|savePCDDirectory: .*|savePCDDirectory: \"$HARITA_DIZIN/\"|" "$BURASI/lio_sam_params.yaml" > "$PARAM"

RVIZ=false
[[ "${1:-}" == "--rviz" ]] && RVIZ=true
echo "LIO-SAM başlıyor · harita: $HARITA_DIZIN"
exec ros2 launch lio_sam run.launch.py params_file:="$PARAM" rviz:="$RVIZ"
