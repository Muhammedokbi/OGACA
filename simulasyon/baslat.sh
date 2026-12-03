#!/usr/bin/env bash
# OGACA simülasyonu (Gazebo Harmonic, bu bilgisayarda; Docker image'ından bağımsız).
#   ./baslat.sh                 pencereli Gazebo + sürüş
#   ./baslat.sh --pencere-yok   arka planda (yalnız sayılar)
#   ./baslat.sh --gps-sapma 1   GPS'e 1 m yanal hata ekle (şeridin etkisini gör)
#   ./baslat.sh --serit-kapali  yalnız GPS
#   ./baslat.sh --rota-m 100    rota uzunluğu (varsayılan 100 m)
set -euo pipefail
BURASI="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
KOK="$(cd -- "$BURASI/.." && pwd)"
# VS Code (snap) kütüphane değişkenleri Gazebo'yu bozar
for d in LD_LIBRARY_PATH GTK_PATH GTK_EXE_PREFIX GIO_MODULE_DIR GDK_PIXBUF_MODULE_FILE GDK_PIXBUF_MODULEDIR LOCPATH GSETTINGS_SCHEMA_DIR XDG_DATA_HOME XDG_DATA_DIRS XDG_CONFIG_DIRS; do unset "$d"; done

PENCERE=1; ARGS=()
for a in "$@"; do [[ "$a" == "--pencere-yok" ]] && PENCERE=0 || ARGS+=("$a"); done

command -v gz >/dev/null || { echo "Gazebo yok: sudo apt install gz-harmonic" >&2; exit 1; }
[[ -f "$KOK/rust/target/release/libogaca_ui_core.so" ]] || (cd "$KOK/rust" && cargo build --release -p ogaca_ui_core)
if [[ ! -x "$BURASI/kontrolcu/build/surus" ]]; then
  mkdir -p "$BURASI/kontrolcu/build"
  (cd "$BURASI/kontrolcu/build" && cmake .. -DCMAKE_BUILD_TYPE=Release >/dev/null && make)
fi

export GZ_SIM_RESOURCE_PATH="$BURASI/models"
if [[ $PENCERE -eq 1 ]]; then GZ=(gz sim -r); else GZ=(gz sim -s -r --headless-rendering); fi
"${GZ[@]}" "$BURASI/worlds/duz_yol.sdf" >/dev/null 2>&1 &
GZ_PID=$!
trap 'kill $GZ_PID 2>/dev/null || true' EXIT
sleep 8
"$BURASI/kontrolcu/build/surus" "${ARGS[@]}"
