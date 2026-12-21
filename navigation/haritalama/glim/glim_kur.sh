#!/usr/bin/env bash
# GLIM'i (GPU LiDAR-IMU haritalama, koide3/glim, MIT) kaynaktan kurar.
# Dockerfile'da OGACA_GLIM=1 ile çağrılır; elle de çalıştırılabilir (root).
#
# NEDEN AYRI ÖNEK: GLIM GTSAM 4.3 ister, LIO-SAM GTSAM 4.2.2 ile derli. İkisinin
# kütüphane adı aynı (libgtsam.so.4) -> aynı yere kurulursa biri bozulur.
# GLIM'in GTSAM'i, gtsam_points ve iridescence $GLIM_ONEK altına kurulur ve
# ld.so.conf'a EKLENMEZ; glim_baslat.sh yalnız kendi süreci için LD_LIBRARY_PATH verir.
set -euo pipefail

GLIM_ONEK="${GLIM_ONEK:-/opt/glim}"
GLIM_WS="${GLIM_WS:-/opt/glim_ws}"
GTSAM_REF="${GLIM_GTSAM_REF:-4.3a1}"
GTSAM_POINTS_REF="${GLIM_GTSAM_POINTS_REF:-v1.2.2}"
IRIDESCENCE_REF="${GLIM_IRIDESCENCE_REF:-v1.1.3}"
GLIM_REF="${GLIM_REF:-v1.2.2}"
GLIM_ROS2_REF="${GLIM_ROS2_REF:-v1.2.2}"
CUDA_MIMARI="${GLIM_CUDA_ARCH:-86}"          # RTX 30xx = 86 (TORCH_CUDA_ARCH_LIST 8.6)
IS="${GLIM_IS_SAYISI:-$(nproc)}"
GECICI="$(mktemp -d)"
trap 'rm -rf "$GECICI"' EXIT

apt-get update
apt-get install -y --no-install-recommends \
  libomp-dev libboost-all-dev libmetis-dev libfmt-dev libspdlog-dev \
  libglm-dev libglfw3-dev libpng-dev libjpeg-dev libeigen3-dev
rm -rf /var/lib/apt/lists/*

ortak=(-DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$GLIM_ONEK"
       -DCMAKE_PREFIX_PATH="$GLIM_ONEK" -DCMAKE_INSTALL_RPATH="$GLIM_ONEK/lib")

echo "== GTSAM $GTSAM_REF -> $GLIM_ONEK"
git clone --branch "$GTSAM_REF" --depth 1 https://github.com/borglab/gtsam.git "$GECICI/gtsam"
cmake -S "$GECICI/gtsam" -B "$GECICI/gtsam/build" "${ortak[@]}" \
  -DGTSAM_BUILD_EXAMPLES_ALWAYS=OFF -DGTSAM_BUILD_TESTS=OFF -DGTSAM_WITH_TBB=OFF \
  -DGTSAM_USE_SYSTEM_EIGEN=ON -DGTSAM_BUILD_WITH_MARCH_NATIVE=OFF \
  -DGTSAM_BUILD_PYTHON=OFF
# gtsam_unstable AÇIK kalmalı: glim_ros ona bağlanıyor; kapalıyken bağlayıcı
# /usr/local/lib'teki LIO-SAM'in 4.2.2 sürümünü bulup derlemeyi bozdu (denendi).
cmake --build "$GECICI/gtsam/build" -j"$IS"
cmake --install "$GECICI/gtsam/build"

echo "== iridescence $IRIDESCENCE_REF"
git clone --branch "$IRIDESCENCE_REF" --depth 1 --recursive https://github.com/koide3/iridescence.git "$GECICI/iridescence"
cmake -S "$GECICI/iridescence" -B "$GECICI/iridescence/build" "${ortak[@]}"
cmake --build "$GECICI/iridescence/build" -j"$IS"
cmake --install "$GECICI/iridescence/build"

echo "== gtsam_points $GTSAM_POINTS_REF (CUDA $CUDA_MIMARI)"
git clone --branch "$GTSAM_POINTS_REF" --depth 1 https://github.com/koide3/gtsam_points.git "$GECICI/gtsam_points"
cmake -S "$GECICI/gtsam_points" -B "$GECICI/gtsam_points/build" "${ortak[@]}" \
  -DBUILD_WITH_CUDA=ON -DCMAKE_CUDA_ARCHITECTURES="$CUDA_MIMARI" -DBUILD_WITH_MARCH_NATIVE=OFF
cmake --build "$GECICI/gtsam_points/build" -j"$IS"
cmake --install "$GECICI/gtsam_points/build"

echo "== glim $GLIM_REF + glim_ros2 $GLIM_ROS2_REF -> $GLIM_WS"
mkdir -p "$GLIM_WS/src"
[[ -d "$GLIM_WS/src/glim" ]] || git clone --branch "$GLIM_REF" --depth 1 https://github.com/koide3/glim.git "$GLIM_WS/src/glim"
[[ -d "$GLIM_WS/src/glim_ros2" ]] || git clone --branch "$GLIM_ROS2_REF" --depth 1 https://github.com/koide3/glim_ros2.git "$GLIM_WS/src/glim_ros2"
set +u
source /opt/ros/jazzy/setup.bash
set -u
export LD_LIBRARY_PATH="$GLIM_ONEK/lib:${LD_LIBRARY_PATH:-}"
cd "$GLIM_WS"
# Kurulum öneki colcon'un kendi install/ klasörü olmalı; o yüzden "ortak" kullanılmıyor.
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_PREFIX_PATH="$GLIM_ONEK" -DCMAKE_INSTALL_RPATH="$GLIM_ONEK/lib" \
  -DBUILD_WITH_CUDA=ON -DBUILD_WITH_VIEWER=ON -DBUILD_WITH_MARCH_NATIVE=OFF \
  -DCMAKE_CUDA_ARCHITECTURES="$CUDA_MIMARI"
rm -rf "$GLIM_WS/build" "$GLIM_WS/log"
echo "== GLIM kuruldu: $GLIM_WS/install (kütüphaneler $GLIM_ONEK/lib)"
