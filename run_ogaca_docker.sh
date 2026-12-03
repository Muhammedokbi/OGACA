#!/usr/bin/env bash
# OGACA konteynerini gercek donanimla (ZED kamera, LiDAR, MAVROS seri
# cihazi) ve X11 GUI ile calistirir.
#
# On kosullar (host'ta, tek seferlik): NVIDIA surucusu, NVIDIA Container
# Toolkit (nvidia-ctk), Docker. Bunlarin disinda ROS2/ZED SDK/CUDA/GTSAM
# gibi hicbir sey host'a kurulmaz - hepsi image icinde.
set -euo pipefail

IMAGE="${OGACA_IMAGE:-ogaca:current}"
PROJECT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
QWEN_DIR="${OGACA_QWEN_DIR:-$HOME/ogaca-models/qwen}"
YOLOP_WEIGHTS_DIR="${OGACA_YOLOP_WEIGHTS_DIR:-$HOME/ogaca-models/yolop}"
EGITIM_DIR="${OGACA_EGITIM_DIR:-$PROJECT_DIR/gemma4:12b/egitim}"
LOG_DIR="${OGACA_LOG_DIR:-$EGITIM_DIR/loglar}"
GPS_KARAR_DIR="${OGACA_GPS_KARAR_DIR:-$EGITIM_DIR/gps_kararlari}"
GPS_DIR="${OGACA_GPS_DIR:-$HOME/ogaca-data/gps-csv}"
XAUTH_FILE="${XAUTHORITY:-$HOME/.Xauthority}"

mkdir -p "$QWEN_DIR" "$YOLOP_WEIGHTS_DIR" "$LOG_DIR" "$GPS_KARAR_DIR" "$GPS_DIR"
touch "$GPS_DIR/gps_log.csv"

if [[ ! -s "$YOLOP_WEIGHTS_DIR/yolopv2.pt" ]]; then
  echo "YOLOPv2 modeli bulunamadi: $YOLOP_WEIGHTS_DIR/yolopv2.pt" >&2
  echo "Indirmek icin README.md'deki YOLOPv2 model adimini uygulayin." >&2
fi

if [[ ! -r "$XAUTH_FILE" ]]; then
  echo "X11 yetki dosyasi okunamiyor: $XAUTH_FILE" >&2
  echo "GUI'yi masaustu oturumundan baslatin veya XAUTHORITY ayarlayin." >&2
  exit 1
fi

docker run -it --rm \
  --net=host \
  --privileged -v /dev:/dev \
  --runtime=nvidia \
  -e NVIDIA_DRIVER_CAPABILITIES=all \
  -e DISPLAY="${DISPLAY:-:0}" \
  -e XAUTHORITY="$XAUTH_FILE" \
  -e OGACA_ROOT="/opt/ogaca" \
  -e OGACA_SIM_DEVRET="${OGACA_SIM_DEVRET:-}" \
  -v "$XAUTH_FILE:$XAUTH_FILE:ro" \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -v "$QWEN_DIR:/opt/ogaca/qwen/model" \
  -v "$HOME/ogaca-data/GeographicLib:/usr/share/GeographicLib:ro" \
  -v "$YOLOP_WEIGHTS_DIR:/opt/ogaca/yolop/data/weights" \
  --mount "type=bind,src=$PROJECT_DIR/gemma4:12b,dst=/opt/ogaca/gemma4:12b" \
  --mount "type=bind,src=$LOG_DIR,dst=/opt/ogaca/operator_ui/loglar" \
  --mount "type=bind,src=$GPS_KARAR_DIR,dst=/opt/ogaca/navigation/egitim_gps_kararlari" \
  -e OGACA_GPS_LOG_DIR="/opt/ogaca/navigation/egitim_gps_kararlari" \
  --mount "type=bind,src=$PROJECT_DIR/src/nav2_dry_run/config/nav2_params.yaml,dst=/opt/ogaca/src/nav2_dry_run/config/nav2_params.yaml" \
  --mount "type=bind,src=$PROJECT_DIR/navigation/gebze.csv,dst=/opt/ogaca/navigation/gebze.csv,readonly" \
  --mount "type=bind,src=$GPS_DIR/gps_log.csv,dst=/opt/ogaca/navigation/gps_log.csv" \
  "$IMAGE" "$@"
