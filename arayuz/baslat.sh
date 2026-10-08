#!/usr/bin/env bash
# OGACA arayuzunu baslatir.
cd "$(dirname "$0")" || exit 1
KOK_DIZIN="$(cd .. && pwd)"
export LD_LIBRARY_PATH="$KOK_DIZIN/.venv/lib/ogaca-tk${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
if [[ -x "$KOK_DIZIN/.venv/bin/python" ]]; then
    exec "$KOK_DIZIN/.venv/bin/python" arayuz.py "$@"
fi
exec python3 arayuz.py "$@"
