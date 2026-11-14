#!/usr/bin/env bash
# OGACA operatör arayüzünü mevcut tasarımıyla başlatır.
set -euo pipefail
ARAYUZ_DIZINI="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
PROJE_KOKU="$(cd -- "$ARAYUZ_DIZINI/.." && pwd)"

export VIRTUAL_ENV="$PROJE_KOKU/.venv"
export PATH="$VIRTUAL_ENV/bin:$PATH"
export OGACA_ROOT="$PROJE_KOKU"
exec python3 "$ARAYUZ_DIZINI/arayuz.py" "$@"
