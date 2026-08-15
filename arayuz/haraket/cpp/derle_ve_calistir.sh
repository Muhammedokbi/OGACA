#!/usr/bin/env bash
# C++ surus koprusunu derler ve calistirir.
#   ./derle_ve_calistir.sh                 -> gercek surus
#   ./derle_ve_calistir.sh --kuru          -> MQTT'ye basmaz, sadece ekran
#   ./derle_ve_calistir.sh --kapi-modu supervizor
set -e

source /opt/ros/jazzy/setup.bash
source ~/MERVE/install/setup.bash

export ROS_DOMAIN_ID=0
unset ROS_LOCALHOST_ONLY

BURASI="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cmake -B "$BURASI/build" -S "$BURASI" > /dev/null
cmake --build "$BURASI/build" -j"$(nproc)" > /dev/null

exec "$BURASI/build/merve_surus_koprusu" "$@"
