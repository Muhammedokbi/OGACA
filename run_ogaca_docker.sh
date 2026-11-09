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
LOG_DIR="${OGACA_LOG_DIR:-$HOME/ogaca-data/loglar}"
GPS_DIR="${OGACA_GPS_DIR:-$HOME/ogaca-data/gps-csv}"
XAUTH_FILE="${XAUTHORITY:-$HOME/.Xauthority}"

mkdir -p "$QWEN_DIR" "$YOLOP_WEIGHTS_DIR" "$LOG_DIR" "$GPS_DIR"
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
  -e OGACA_UI="${OGACA_UI:-python}" \
  -v "$XAUTH_FILE:$XAUTH_FILE:ro" \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -v "$QWEN_DIR:/opt/ogaca/qwen/model" \
  -v "$YOLOP_WEIGHTS_DIR:/opt/ogaca/yolop/data/weights" \
  -v "$LOG_DIR:/opt/ogaca/arayuz/loglar" \
  --mount "type=bind,src=$PROJECT_DIR/gps/gebze.csv,dst=/opt/ogaca/gps/gebze.csv,readonly" \
  --mount "type=bind,src=$GPS_DIR/gps_log.csv,dst=/opt/ogaca/gps/gps_log.csv" \
  "$IMAGE" "$@"
