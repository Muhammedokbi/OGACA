#!/usr/bin/env bash
# OGACA operator interface container entrypoint.
set -e

export VIRTUAL_ENV="/opt/ogaca/.venv"
export PATH="/opt/ogaca/.venv/bin:$PATH"

export OGACA_ROOT="/opt/ogaca"

# Araç ekranı: Rust sunucu (ogaca_ekran) + operator_ui/web, yalnız uygulama
# penceresinde açılır (tarayıcıdan erişim anahtarla kapalı).
exec /opt/ogaca/rust/target/release/ogaca_ekran "$@"
