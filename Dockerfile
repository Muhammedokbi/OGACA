# syntax=docker/dockerfile:1
#
# OGACA - tek image, tam yigin (ROS2 Jazzy + Nav2 + LIO-SAM + RoboSense LiDAR
# + ZED SDK/CUDA + CLRNet/YOLOP + Qwen 4-bit + existing Tkinter control-center design.
#
# Katmanlar bilerek AGIRDAN HAFIFE siralanmistir: repo kaynak kodu degistikce
# ROS2/GTSAM/CUDA/torch gibi pahali katmanlar yeniden calismasin diye src/
# once, uygulama kodunun geri kalani en sonda COPY'lenir.
#
# En riskli/dogrulanmamis adim en sonda (clrnet CUDA extension) - o basarisiz
# olsa bile onceki her sey cache'te kalir, sadece o katmandan itibaren tekrar
# denenir.

ARG BASE_IMAGE=stereolabs/zed:5.4.1-gl-devel-cuda12.8-ubuntu24.04
FROM ${BASE_IMAGE}

ARG GTSAM_VERSION=4.2.2
ARG TORCH_CUDA_ARCH_LIST=8.6
ENV DEBIAN_FRONTEND=noninteractive \
    LANG=en_US.UTF-8 \
    LC_ALL=en_US.UTF-8 \
    TORCH_CUDA_ARCH_LIST=${TORCH_CUDA_ARCH_LIST}

SHELL ["/bin/bash", "-c"]

# ---------------------------------------------------------------------------
# 1) Temel sistem hazirligi
# ---------------------------------------------------------------------------
RUN apt-get update && apt-get install -y --no-install-recommends \
        locales curl gnupg2 lsb-release software-properties-common \
        ca-certificates git build-essential cmake \
    && locale-gen en_US en_US.UTF-8 \
    && update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8 \
    && add-apt-repository -y universe \
    && rm -rf /var/lib/apt/lists/*

ENV PATH="/root/.cargo/bin:${PATH}"
RUN curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs \
    | sh -s -- -y --default-toolchain 1.85.0 --profile minimal

# ---------------------------------------------------------------------------
# 2) ROS2 Jazzy (Ubuntu 24.04 Noble icin resmi ros2-apt-source paketi)
# ---------------------------------------------------------------------------
RUN export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F\" '{print $4}') \
    && CODENAME=$(. /etc/os-release && echo "$VERSION_CODENAME") \
    && curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.${CODENAME}_all.deb" \
    && apt-get update && apt-get install -y /tmp/ros2-apt-source.deb \
    && rm -f /tmp/ros2-apt-source.deb \
    && apt-get update && apt-get install -y --no-install-recommends \
        ros-dev-tools \
        ros-jazzy-desktop \
        ros-jazzy-navigation2 \
        ros-jazzy-nav2-bringup \
        ros-jazzy-mavros \
        ros-jazzy-pointcloud-to-laserscan \
        ros-jazzy-perception-pcl \
        ros-jazzy-pcl-msgs \
        ros-jazzy-vision-opencv \
        ros-jazzy-xacro \
        python3-colcon-common-extensions \
        python3-rosdep \
        python3-vcstool \
        python3-venv \
    && rosdep init \
    && rosdep update \
    && (source /opt/ros/jazzy/setup.bash && ros2 run mavros install_geographiclib_datasets.sh && test -s /usr/share/GeographicLib/geoids/egm96-5.pgm) \
    && rm -rf /var/lib/apt/lists/*

# ---------------------------------------------------------------------------
# 3) rslidar_sdk bagimliliklari
# ---------------------------------------------------------------------------
RUN apt-get update && apt-get install -y --no-install-recommends \
        libpcap-dev libyaml-cpp-dev \
    && rm -rf /var/lib/apt/lists/*

# ---------------------------------------------------------------------------
# 4) X11 / Tkinter GUI bagimliliklari
# ---------------------------------------------------------------------------
RUN apt-get update && apt-get install -y --no-install-recommends \
        python3-tk libx11-6 libxext6 libxrender1 x11-apps mesa-utils \
        qt6-base-dev \
        libxcb-render0-dev libxcb-shape0-dev libxcb-xfixes0-dev libopencv-dev \
        libxkbcommon-dev libwayland-dev libssl-dev \
        gnome-terminal \
    && rm -rf /var/lib/apt/lists/*

# ---------------------------------------------------------------------------
# 5) MQTT (debug amacli istemci; paho-mqtt python paketi venv'e girecek)
# ---------------------------------------------------------------------------
RUN apt-get update && apt-get install -y --no-install-recommends \
        mosquitto-clients \
    && rm -rf /var/lib/apt/lists/*

# ---------------------------------------------------------------------------
# 6) GTSAM - kaynaktan derle
#
# LIO-SAM-ROS2'nin ust akis (upstream) belgeleri GTSAM 4.1'i apt PPA'siyla
# (ppa:borglab/gtsam-release-4.1) kuruyor ANCAK bu PPA'da Ubuntu 24.04
# (noble) paketi YOK (sadece jammy/focal/bionic) - bu yuzden kaynaktan
# derleniyor. 4.2.x serisi 4.1 ile API uyumlu kabul edilir; LIO-SAM-ROS2
# derlemesi basarisiz olursa GTSAM_VERSION build-arg'ini 4.1.1 gibi bir
# surume dusurmeyi deneyin.
# ---------------------------------------------------------------------------
RUN apt-get update && apt-get install -y --no-install-recommends \
        libboost-all-dev libtbb-dev libeigen3-dev \
    && rm -rf /var/lib/apt/lists/* \
    && git clone --branch ${GTSAM_VERSION} --depth 1 https://github.com/borglab/gtsam.git /tmp/gtsam \
    && cmake -S /tmp/gtsam -B /tmp/gtsam/build \
        -DCMAKE_BUILD_TYPE=Release \
        -DGTSAM_USE_SYSTEM_EIGEN=ON \
        -DGTSAM_BUILD_WITH_MARCH_NATIVE=OFF \
        -DGTSAM_BUILD_TESTS=OFF \
        -DGTSAM_BUILD_EXAMPLES_ALWAYS=OFF \
        -DGTSAM_WITH_TBB=OFF \
    && cmake --build /tmp/gtsam/build -j"$(nproc)" \
    && cmake --install /tmp/gtsam/build \
    && ldconfig \
    && rm -rf /tmp/gtsam

# ---------------------------------------------------------------------------
# 6b) GLIM (GPU LiDAR-IMU haritalama) - ISTEGE BAGLI, varsayilan KAPALI.
#     docker build --build-arg OGACA_GLIM=1 -t ogaca:current .
# GLIM GTSAM 4.3 ister; LIO-SAM'in 4.2.2'siyle ayni kutuphane adini
# (libgtsam.so.4) tasidigi icin /opt/glim onekine ayri kurulur.
# Ayrinti: navigation/haritalama/glim/glim_kur.sh
# ---------------------------------------------------------------------------
ARG OGACA_GLIM=0
ARG GLIM_CUDA_ARCH=86
COPY navigation/haritalama/glim/glim_kur.sh /tmp/glim_kur.sh
RUN if [ "${OGACA_GLIM}" = "1" ]; then \
        GLIM_CUDA_ARCH=${GLIM_CUDA_ARCH} bash /tmp/glim_kur.sh; \
    else \
        echo "GLIM atlandi (OGACA_GLIM=0)"; \
    fi \
    && rm -f /tmp/glim_kur.sh

# ---------------------------------------------------------------------------
# 7) ROS2 workspace: mevcut paketler (nav2_dry_run, rslidar_sdk, rslidar_msg, ...)
#    Not: repodaki build/ ve install/ KASITLI olarak kopyalanmiyor
#    (.dockerignore) - workspace src/'ten sifirdan derlenir.
# ---------------------------------------------------------------------------
# Arayuz uygulama penceresi (WebKitGTK) bagimliliklari
RUN apt-get update && apt-get install -y --no-install-recommends \
        libwebkit2gtk-4.1-dev libgtk-3-dev libsoup-3.0-dev libxdo-dev \
        libayatana-appindicator3-dev pkg-config \
    && rm -rf /var/lib/apt/lists/*

# rust/rust-toolchain.toml 1.90.0'i sabitliyor (bagimliliklar >= 1.88 ister)
RUN rustup toolchain install 1.90.0 --profile minimal && rustup default 1.90.0

WORKDIR /opt/ogaca
COPY rust/ /opt/ogaca/rust/
RUN cargo build --release --manifest-path /opt/ogaca/rust/Cargo.toml \
        -p ogaca_ui_core \
    && cargo build --release \
        --manifest-path /opt/ogaca/rust/Cargo.toml -p traffic_sign_core \
    && cargo build --release \
        --manifest-path /opt/ogaca/rust/Cargo.toml -p ogaca_lidar_launcher \
    && cargo build --release \
        --manifest-path /opt/ogaca/rust/Cargo.toml -p ogaca_ekran --features pencere

COPY src/ /opt/ogaca/src/

# LIO-SAM-ROS2 submodule'u bu repo kopyasinda diskte yok (.gitmodules'ta
# tanimli ama checkout edilmemis) - build sirasinda dogrudan klonlaniyor.
RUN if [ ! -f /opt/ogaca/src/LIO-SAM-ROS2/package.xml ]; then \
        rm -rf /opt/ogaca/src/LIO-SAM-ROS2 && \
        git clone https://github.com/Muhammedokbi/LIO-SAM-ROS2.git /opt/ogaca/src/LIO-SAM-ROS2; \
    fi \
    && sed -i 's#<gtsam/nonlinear/IncrementalFixedLagSmoother.h>#<gtsam_unstable/nonlinear/IncrementalFixedLagSmoother.h>#' \
        /opt/ogaca/src/LIO-SAM-ROS2/src/imuPreintegration.cpp

# rslidar_msg is a submodule but the checkout may be empty in a source copy.
RUN if [ ! -f /opt/ogaca/src/rslidar_msg/package.xml ]; then \
        rm -rf /opt/ogaca/src/rslidar_msg && \
        git clone https://github.com/RoboSense-LiDAR/rslidar_msg.git /opt/ogaca/src/rslidar_msg; \
    fi

RUN source /opt/ros/jazzy/setup.bash \
    && rosdep install --from-paths /opt/ogaca/src --ignore-src --skip-keys="GTSAM ament_python PCL" -r -y

# ZED's public camera headers include CUDA driver/runtime headers.
RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        cuda-driver-dev-12-8 cuda-cudart-dev-12-8 \
    && rm -rf /var/lib/apt/lists/*

RUN source /opt/ros/jazzy/setup.bash \
    && colcon build --symlink-install --base-paths /opt/ogaca

# ---------------------------------------------------------------------------
# 8) Python venv (--system-site-packages: apt'tan gelen tkinter'i miras alsin)
# ---------------------------------------------------------------------------
COPY OGACA_NOTLAR.txt /opt/ogaca/OGACA_NOTLAR.txt
RUN python3 -m venv --system-site-packages /opt/ogaca/.venv \
    && /opt/ogaca/.venv/bin/pip install --no-cache-dir --upgrade pip \
    && /opt/ogaca/.venv/bin/pip install --no-cache-dir \
        torch torchvision --index-url https://download.pytorch.org/whl/cu128 \
    && awk '/^# BEGIN_DOCKER_REQUIREMENTS$/ { copy=1; next } /^# END_DOCKER_REQUIREMENTS$/ { copy=0 } copy' \
        /opt/ogaca/OGACA_NOTLAR.txt > /tmp/ogaca-requirements.txt \
    && /opt/ogaca/.venv/bin/pip install --no-cache-dir -r /tmp/ogaca-requirements.txt \
    && rm /tmp/ogaca-requirements.txt

# ---------------------------------------------------------------------------
# 9) Projenin geri kalani (operator_ui/, navigation/, yolop/, qwen/, traffic_sign_detection/, ...)
#    Bilerek EN SONA yakin - uygulama kodu degistikce yukaridaki pahali
#    katmanlar cache'ten gelmeye devam etsin.
# ---------------------------------------------------------------------------
COPY . /opt/ogaca/

# ---------------------------------------------------------------------------
# 10) CLRNet CUDA extension - EN RISKLI ADIM.
#
# yolop/clrnet/setup.py CUDA_HOME'u PyTorch'tan otomatik aliyor ve
# TORCH_CUDA_ARCH_LIST'i env'den okuyor (bkz. yukaridaki ENV), yani
# makineye ozel bir sabit yok. Yine de modern torch'un degisen C++ ABI'si
# yuzunden derleme basarisiz olabilir. Basarisiz olursa: bu adimdan onceki
# TUM katmanlar cache'te kalir (Docker layer cache) - sadece
# yolop/clrnet/ops/csrc/ icindeki kaynaklari yamalayip image'i tekrar
# build etmek yeterli, bastan baslamaya gerek yok.
# ---------------------------------------------------------------------------
RUN source /opt/ogaca/.venv/bin/activate \
    && cd /opt/ogaca/yolop/clrnet \
    && pip install --no-build-isolation --no-deps --no-cache-dir -e .

# ---------------------------------------------------------------------------
# 11) Giris noktasi
# ---------------------------------------------------------------------------
COPY entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh /opt/ogaca/operator_ui/baslat.sh 2>/dev/null || chmod +x /entrypoint.sh

ENTRYPOINT ["/entrypoint.sh"]
