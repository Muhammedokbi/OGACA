#!/usr/bin/env bash
# MERVE konteyner giris noktasi.
#
# arayuz.py'nin kendisi (Tkinter/PIL/paho-mqtt disinda) ROS'a ihtiyac
# duymuyor - her adim (adimlar.py) kendi alt-surecinde ORTAM stringi ile
# ROS'u ve .venv'i ayrica kaynakliyor (bkz. arayuz/adimlar.py:30-36,
# surec.py). Bu yuzden burada sadece venv'i PATH'e eklemek yeterli.
set -e

export VIRTUAL_ENV="/opt/merve/.venv"
export PATH="/opt/merve/.venv/bin:$PATH"

cd /opt/merve/arayuz
exec python3 arayuz.py "$@"
