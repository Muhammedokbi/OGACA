#!/usr/bin/env bash
# OGACA Rust operatör arayüzü konteyner giriş noktası.
set -e

export VIRTUAL_ENV="/opt/ogaca/.venv"
export PATH="/opt/ogaca/.venv/bin:$PATH"

export OGACA_ROOT="/opt/ogaca"
exec /opt/ogaca/rust/crates/ogaca_operator_ui/target/release/ogaca_operator_ui "$@"
