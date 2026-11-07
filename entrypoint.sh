#!/usr/bin/env bash
# OGACA operator interface container entrypoint.
set -e

export VIRTUAL_ENV="/opt/ogaca/.venv"
export PATH="/opt/ogaca/.venv/bin:$PATH"

export OGACA_ROOT="/opt/ogaca"
exec /opt/ogaca/.venv/bin/python /opt/ogaca/arayuz/arayuz.py "$@"
