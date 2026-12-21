#!/usr/bin/env bash
# GLIM (GPU LiDAR-IMU haritalama) ile parkur haritası çıkarır. LIO-SAM'in
# yerine geçebilir; ikisini AYNI ANDA çalıştırmayın (ikisi de base_link'i yayınlar).
# Önce MAVROS ve LiDAR çalışıyor olmalı (araç ekranı > Servisler).
#   ./glim_baslat.sh              # GLIM'in kendi 3B ekranıyla (RViz gerekmez)
#   ./glim_baslat.sh --ekransiz   # ekran yok; yalnız ROS konuları + kayıt
#   ./glim_baslat.sh --cpu        # GPU yoksa CPU modülleri (daha zayıf)
# Ctrl+C ile durunca harita ~/ogaca-haritalar/glim_<tarih>/ altına yazılır;
# açmak için: ros2 run glim_ros offline_viewer  (File > Open Map, PLY dışa aktar)
set -eo pipefail
BURASI="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
KOK="$(cd -- "$BURASI/../.." && pwd)"
HARITA_DIZIN="${OGACA_HARITA_DIZIN:-$HOME/ogaca-haritalar}"
GLIM_ONEK="${OGACA_GLIM_ONEK:-/opt/glim}"          # GTSAM 4.3 + gtsam_points + iridescence
GLIM_WS="${OGACA_GLIM_WS:-/opt/glim_ws}"           # glim + glim_ros2 colcon çalışma alanı

EKRAN=1; CPU=0
for arg in "$@"; do
  case "$arg" in
    --ekransiz) EKRAN=0 ;;
    --cpu) CPU=1 ;;
    *) echo "Bilinmeyen seçenek: $arg" >&2; exit 2 ;;
  esac
done

source /opt/ros/jazzy/setup.bash
[[ -f "$KOK/install/setup.bash" ]] && source "$KOK/install/setup.bash"
[[ -f "$GLIM_WS/install/setup.bash" ]] && source "$GLIM_WS/install/setup.bash"
# GLIM ayrı GTSAM (4.3) ile derlendi; LIO-SAM'in GTSAM 4.2'si yerine onu bulsun.
# Yalnız bu süreç için ayarlanır, diğer servisleri etkilemez.
[[ -d "$GLIM_ONEK/lib" ]] && export LD_LIBRARY_PATH="$GLIM_ONEK/lib:${LD_LIBRARY_PATH:-}"
export ROS_DOMAIN_ID=0
unset ROS_LOCALHOST_ONLY

if ! GLIM_PAY="$(ros2 pkg prefix glim 2>/dev/null)" || ! ros2 pkg prefix glim_ros >/dev/null 2>&1; then
  echo "glim / glim_ros paketi bulunamadı. Docker imajını GLIM ile derleyin:" >&2
  echo "  docker build --build-arg OGACA_GLIM=1 -t ogaca:current ." >&2
  echo "Ayrıntı: navigation/haritalama/README.md" >&2
  exit 1
fi
VARSAYILAN="$GLIM_PAY/share/glim/config"
[[ -f "$VARSAYILAN/config.json" ]] || VARSAYILAN="$GLIM_WS/src/glim/config"
if [[ ! -f "$VARSAYILAN/config.json" ]]; then
  echo "GLIM varsayılan ayarları yok: $VARSAYILAN" >&2
  exit 1
fi

# Varsayılan ayar klasörünü kopyala, üstüne OGACA dosyalarını yaz.
AYAR="$(mktemp -d --suffix=-glim)"
trap 'rm -rf "$AYAR"' EXIT
cp -r "$VARSAYILAN"/. "$AYAR"/
cp "$BURASI"/glim/config_*.json "$AYAR"/
if [[ $EKRAN -eq 0 ]]; then
  sed -i '/"libstandard_viewer.so",/d' "$AYAR/config_ros.json"
fi
if [[ $CPU -eq 1 ]]; then
  sed -i -e 's/config_odometry_gpu.json/config_odometry_cpu.json/' \
         -e 's/config_sub_mapping_gpu.json/config_sub_mapping_passthrough.json/' \
         -e 's/config_global_mapping_gpu.json/config_global_mapping_pose_graph.json/' \
         "$AYAR/config.json"
fi

mkdir -p "$HARITA_DIZIN"
KAYIT="$HARITA_DIZIN/glim_$(date +%Y%m%d_%H%M%S)"
echo "GLIM başlıyor · ekran: $([[ $EKRAN -eq 1 ]] && echo açık || echo kapalı) · $([[ $CPU -eq 1 ]] && echo CPU || echo GPU) · kayıt: $KAYIT"
# exec kullanılmıyor: trap'in geçici ayar klasörünü silebilmesi için.
ros2 run glim_ros glim_rosnode --ros-args \
  -p config_path:="$AYAR" \
  -p dump_path:="$KAYIT"
