#!/usr/bin/env bash
# MERVE arayuzunu baslatir.
cd "$(dirname "$0")" || exit 1
exec python3 arayuz.py "$@"
