#!/usr/bin/env bash
# OGACA konteynerini gercek donanimla (ZED kamera, LiDAR, MAVROS seri
# cihazi) ve X11 GUI ile calistirir.
#
# On kosullar (host'ta, tek seferlik): NVIDIA surucusu, NVIDIA Container
# Toolkit (nvidia-ctk), Docker. Bunlarin disinda ROS2/ZED SDK/CUDA/GTSAM
# gibi hicbir sey host'a kurulmaz - hepsi image icinde.
set -euo pipefail

IMAGE="${OGACA_IMAGE:-ogaca:latest}"
QWEN_DIR="${OGACA_QWEN_DIR:-$HOME/ogaca-models/qwen}"
LOG_DIR="${OGACA_LOG_DIR:-$HOME/ogaca-data/loglar}"
GPS_DIR="${OGACA_GPS_DIR:-$HOME/ogaca-data/gps-csv}"

mkdir -p "$QWEN_DIR" "$LOG_DIR" "$GPS_DIR"

xhost +si:localuser:"$(id -u)" >/dev/null 2>&1 || true

docker run -it --rm \
  --net=host \
  --privileged -v /dev:/dev \
  --gpus all \
  -e DISPLAY="${DISPLAY:-:0}" \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -v "$QWEN_DIR:/opt/ogaca/qwen/model" \
  -v "$LOG_DIR:/opt/ogaca/arayuz/loglar" \
  -v "$GPS_DIR:/opt/ogaca/gps" \
  "$IMAGE" "$@"
