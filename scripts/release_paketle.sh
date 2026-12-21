#!/usr/bin/env bash
# OGACA araç ekranı (ogaca_ekran) için yayın paketleri üretir:
#   dist/ogaca-ekran-<sürüm>-windows-x64.zip   (ogaca_ekran.exe + WebView2Loader.dll + veri)
#   dist/ogaca-ekran-<sürüm>-linux-x64.tar.gz  (ogaca_ekran + veri; Ubuntu 24.04 + WebKitGTK 4.1)
#   dist/SHA256SUMS.txt
#
#   scripts/release_paketle.sh [sürüm]          # Docker içinde (ogaca:current) derler
#   scripts/release_paketle.sh --yerinde [sür]  # bu makinede derler (CI: Ubuntu 24.04,
#                                               #   libwebkit2gtk-4.1-dev + mingw-w64 kurulu)
#
# Sürüm verilmezse `git describe` kullanılır.
# Not: Tam yığın (ROS 2, Nav2, LiDAR, ZED, GLIM...) için Linux sürümü Dockerfile'dır;
# o imaj ~44 GB olduğundan GitHub Release dosyası olarak yüklenemez.
set -euo pipefail

KOK="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
IMAJ="${OGACA_DERLEME_IMAJI:-ogaca:current}"
WIN_HEDEF="x86_64-pc-windows-gnu"

MOD=docker
case "${1:-}" in
  --yerinde) MOD=yerinde; shift ;;
  --sadece-derle) MOD=sadece-derle; shift ;;   # iç kullanım: Docker içinde çağrılır, $1 = çıktı klasörü
esac
SURUM="${1:-$(git -C "$KOK" describe --tags --always --dirty 2>/dev/null || date +%Y%m%d)}"
SURUM="${SURUM#v}"
DIST="$KOK/dist"
DERLEME="$DIST/derleme"

# ---------------------------------------------------------------- 1) derleme
derle_yerinde() {
  # $1: çıktı klasörü. Kaynak: $KOK/rust (salt okunur da olabilir)
  local cikti="$1"
  export CARGO_TARGET_DIR="${CARGO_TARGET_DIR:-/tmp/ogaca-hedef}"
  # Önce rust/ içine gir: rust-toolchain.toml'daki (1.90.0) araç zincirine eklensin.
  cd "$KOK/rust"
  rustup target add "$WIN_HEDEF" >/dev/null
  echo "== Linux derleniyor"
  cargo build --release --locked -p ogaca_ekran --features pencere
  echo "== Windows derleniyor ($WIN_HEDEF)"
  cargo build --release --locked -p ogaca_ekran --features pencere --target "$WIN_HEDEF"
  mkdir -p "$cikti"
  cp "$CARGO_TARGET_DIR/release/ogaca_ekran" "$cikti/"
  cp "$CARGO_TARGET_DIR/$WIN_HEDEF/release/ogaca_ekran.exe" "$cikti/"
  # exe WebView2Loader.dll'yi yükler; derleme onu çıkarmaz, webview2-com-sys crate'inde gelir.
  local dll
  dll="$(find "${CARGO_HOME:-$HOME/.cargo}/registry/src" -path '*webview2-com-sys*/x64/WebView2Loader.dll' | sort | tail -1)"
  [[ -f "$dll" ]] || { echo "WebView2Loader.dll bulunamadı" >&2; exit 1; }
  cp "$dll" "$cikti/"
}

case $MOD in
  sadece-derle)
    derle_yerinde "$1"
    exit 0 ;;
  yerinde)
    derle_yerinde "$DERLEME" ;;
  docker)
    command -v docker >/dev/null || { echo "docker yok; --yerinde kullanın" >&2; exit 1; }
    rm -rf "$DERLEME"; mkdir -p "$DERLEME"
    # Kaynak salt okunur bağlanır; derleme konteynerin kendi /tmp'sinde yapılır.
    # Snap docker host'un /tmp'sini göremez: çıktı repo içindeki dist/derleme'ye yazılır.
    # (Bu makinede snap docker için DOCKER="docker --debug" gerekebilir.)
    ${DOCKER:-docker} run --rm --entrypoint bash \
      -v "$KOK/rust:/kaynak/rust:ro" -v "$KOK/scripts:/kaynak/scripts:ro" \
      -v "$DERLEME:/cikti" "$IMAJ" -c "
        set -e
        apt-get update -qq >/dev/null 2>&1
        apt-get install -y -qq --no-install-recommends gcc-mingw-w64-x86-64 g++-mingw-w64-x86-64 >/dev/null 2>&1
        bash /kaynak/scripts/release_paketle.sh --sadece-derle /cikti
        chown -R $(id -u):$(id -g) /cikti" 2>&1 | grep -v 'level=debug'
    [[ -f "$DERLEME/ogaca_ekran.exe" && -f "$DERLEME/ogaca_ekran" ]] || { echo "Derleme başarısız" >&2; exit 1; } ;;
esac

# ---------------------------------------------------------------- 2) paketleme
paketle() {
  # $1: platform (windows|linux)
  local platform="$1"
  local ad="ogaca-ekran-$SURUM-$platform-x64"
  local p="$DIST/$ad"
  rm -rf "$p"; mkdir -p "$p/operator_ui" "$p/navigation/logs"
  cp -r "$KOK/operator_ui/web" "$p/operator_ui/web"
  cp -r "$KOK/navigation/rotalar" "$p/navigation/rotalar"
  for f in gebze.csv gebze_bariyerler.csv gps_log.csv bekleme_noktalari.csv aksiyon_noktalari.csv \
           viraj_davranislari.csv viraj_davranislari_silinen.csv; do
    [[ -f "$KOK/navigation/$f" ]] && cp "$KOK/navigation/$f" "$p/navigation/"
  done
  if [[ $platform == windows ]]; then
    cp "$DERLEME/ogaca_ekran.exe" "$DERLEME/WebView2Loader.dll" "$p/"
    benioku_windows > "$p/BENIOKU.txt"
    (cd "$DIST" && rm -f "$ad.zip" && zip -qr9 "$ad.zip" "$ad")
  else
    cp "$DERLEME/ogaca_ekran" "$p/"
    chmod +x "$p/ogaca_ekran"
    benioku_linux > "$p/BENIOKU.txt"
    (cd "$DIST" && tar -czf "$ad.tar.gz" "$ad" && rm -f "$ad.zip" && zip -qr9 "$ad.zip" "$ad")
  fi
  rm -rf "$p"
  echo "== $DIST/$ad.zip$([[ $platform == linux ]] && echo " + .tar.gz")"
}

benioku_windows() {
  cat <<EOF
OGACA Araç Ekranı $SURUM - Windows (planlama ve izleme sürümü)

Çalıştırma: klasörü bir yere çıkarın, ogaca_ekran.exe'ye çift tıklayın.
Gereken: Windows 10/11 (WebView2 hazır gelir; eksikse Microsoft "WebView2 Runtime" kurun).
Açılışta "Normal" modu seçin.

Çalışanlar: harita, A* rota planlama, park hedefi, viraj davranışları, kayıtlı
rotalar, asistan. Rota değişiklikleri navigation/ altındaki CSV dosyalarına yazılır.

Çalışmayanlar: ROS 2, LiDAR, Nav2, GPS sürüşü, kameralar, simülasyon. Bunlar
yalnız Linux araç bilgisayarında (Docker imajı) çalışır; Servisler listesinde
"yalnız Linux" uyarısı görünür.

ogaca_ekran.exe, WebView2Loader.dll ve operator_ui/ klasörü aynı yerde kalmalı.
EOF
}

benioku_linux() {
  cat <<EOF
OGACA Araç Ekranı $SURUM - Linux (x86-64)

Gereken: Ubuntu 24.04 (ya da glibc 2.39+ ve WebKitGTK 4.1 olan bir dağıtım):
  sudo apt install libwebkit2gtk-4.1-0 libgtk-3-0
Çalıştırma:
  tar -xzf ogaca-ekran-$SURUM-linux-x64.tar.gz
  cd ogaca-ekran-$SURUM-linux-x64 && ./ogaca_ekran

ROS 2 kurulu değilse ekran planlama/izleme modunda açılır (harita, rota, park
hedefi). Araçta tam yığın (ROS 2, Nav2, LiDAR, ZED, GLIM) için projenin Docker
imajını kullanın: docker build -t ogaca:current .  ve ./run_ogaca_docker.sh
EOF
}

mkdir -p "$DIST"
paketle windows
paketle linux
(cd "$DIST" && sha256sum ogaca-ekran-"$SURUM"-*.zip ogaca-ekran-"$SURUM"-*.tar.gz > SHA256SUMS.txt)
cat "$DIST/SHA256SUMS.txt"
