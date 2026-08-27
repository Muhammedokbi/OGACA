#!/usr/bin/env bash
# OGACA arayuzunu baslatir.
cd "$(dirname "$0")" || exit 1
exec python3 arayuz.py "$@"
