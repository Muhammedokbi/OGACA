#!/usr/bin/env bash
# OGACA araç ekranını başlatır: Rust sunucu (ogaca_ekran) + operator_ui/web.
# Ekran uygulama penceresi olarak açılır; pencere kapanınca servisler durur.
#   ./baslat.sh                 normal
#   ./baslat.sh --tam-ekran     araç ekranında tam ekran
#   ./baslat.sh --ekransiz      pencere açmadan (ekransız sürüş)
set -euo pipefail
ARAYUZ_DIZINI="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
PROJE_KOKU="$(cd -- "$ARAYUZ_DIZINI/.." && pwd)"
EKRAN="$PROJE_KOKU/rust/target/release/ogaca_ekran"

export OGACA_ROOT="$PROJE_KOKU"
export VIRTUAL_ENV="$PROJE_KOKU/.venv"
export PATH="$VIRTUAL_ENV/bin:$HOME/.cargo/bin:$PATH"

# Masaüstü penceresi için WebKitGTK gerekir; tarayıcıdan açma yoktur.
OZELLIK=()
if pkg-config --exists webkit2gtk-4.1 2>/dev/null; then
  OZELLIK=(--features pencere)
else
  echo "Not: webkit2gtk-4.1 yok; pencere açılamaz (yalnız --ekransiz çalışır)." >&2
  echo "     Kurmak için: sudo apt install libwebkit2gtk-4.1-dev libgtk-3-dev libsoup-3.0-dev libxdo-dev" >&2
fi

# Güncelse cargo bir saniyeden kısa sürede döner; değilse derler
if command -v cargo >/dev/null; then
  # rust/ içinden çalıştır: rust-toolchain.toml sabit sürümü seçsin
  (cd "$PROJE_KOKU/rust" && cargo build --quiet --release -p ogaca_ekran "${OZELLIK[@]}")
elif [[ ! -x "$EKRAN" ]]; then
  echo "ogaca_ekran derlenmemiş ve cargo bulunamadı. Rust kurun: https://rustup.rs" >&2
  exit 1
fi

exec "$EKRAN" "$@"
