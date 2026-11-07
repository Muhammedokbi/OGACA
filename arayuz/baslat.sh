#!/usr/bin/env bash
# Rust OGACA operatör arayüzünü başlatır.
set -euo pipefail
ARAYUZ_DIZINI="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
PROJE_KOKU="$(cd -- "$ARAYUZ_DIZINI/.." && pwd)"
UYGULAMA="$PROJE_KOKU/rust/crates/ogaca_operator_ui/target/release/ogaca_operator_ui"

if [[ ! -x "$UYGULAMA" ]]; then
    echo "Rust arayüzü derlenmemiş. Şunu çalıştırın:" >&2
    echo "  cargo build --release --manifest-path '$PROJE_KOKU/rust/crates/ogaca_operator_ui/Cargo.toml'" >&2
    exit 1
fi

export OGACA_ROOT="$PROJE_KOKU"
exec "$UYGULAMA" "$@"
