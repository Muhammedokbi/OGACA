#!/usr/bin/env bash
# OGACA operator interface container entrypoint.
set -e

export VIRTUAL_ENV="/opt/ogaca/.venv"
export PATH="/opt/ogaca/.venv/bin:$PATH"

export OGACA_ROOT="/opt/ogaca"
if [[ "${OGACA_UI:-python}" == "cpp" ]]; then
  exec /opt/ogaca/install/operator_ui_cpp/lib/operator_ui_cpp/ogaca_operator_ui_cpp "$@"
fi

exec /opt/ogaca/.venv/bin/python /opt/ogaca/operator_ui/arayuz.py "$@"
