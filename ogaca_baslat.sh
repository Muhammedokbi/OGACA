#!/usr/bin/env bash
# OGACA kısayolu: açılışta pencere "Normal mı, Simülasyon mu?" diye sorar.
#   Normal      -> Docker (ROS 2, LiDAR, ZED, GPS)
#   Simülasyon  -> bu bilgisayarda Gazebo (pencere kapanır, simülasyon penceresi açılır)
# Uygulama seçime göre 42/43 koduyla çıkar; bu betik doğru ortamı açar.
cd "$(dirname "$(readlink -f "$0")")"
xhost +si:localuser:"$(id -u)" >/dev/null 2>&1
export OGACA_SIM_DEVRET=1
SIM_DEVRET=42     # Docker'dan: simülasyon seçildi
NORMAL_DEVRET=43  # Simülasyondan: normal seçildi

./run_ogaca_docker.sh; kod=$?
for _ in 1 2 3 4; do      # ileri-geri seçim sonsuza kadar sürmesin
  if [[ $kod -eq $SIM_DEVRET ]]; then
    ./operator_ui/baslat.sh --mod sim; kod=$?     # soru tekrar sorulmasın: seçim zaten yapıldı
  elif [[ $kod -eq $NORMAL_DEVRET ]]; then
    ./run_ogaca_docker.sh --mod normal; kod=$?
  else
    break
  fi
done
exit "$kod"
