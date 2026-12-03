#!/usr/bin/env bash
# Araç ekranı AÇMADAN sürüş: servisleri sırayla başlatır ve hazır olmalarını
# bekler. GPS rota takibi başlar ama araç "Otonom sür" komutu gelene kadar
# HAREKET ETMEZ (uygulama penceresinden ya da
# --otonom-basla ile).
#
#   ./surus_baslat.sh                      # mavros, LiDAR, Nav2, GPS takibi
#   OGACA_SERVISLER=mavros,gps ./surus_baslat.sh
#   ./surus_baslat.sh --otonom-basla       # hazır olunca sürüşe başla (DİKKAT)
set -euo pipefail
BURASI="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec "$BURASI/baslat.sh" --ekransiz --baslat "${OGACA_SERVISLER:-mavros,rslidar,nav2,gps}" "$@"
