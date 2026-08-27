#!/usr/bin/env bash
# OGACA konteyner giris noktasi.
#
# arayuz.py'nin kendisi (Tkinter/PIL/paho-mqtt disinda) ROS'a ihtiyac
# duymuyor - her adim (adimlar.py) kendi alt-surecinde ORTAM stringi ile
# ROS'u ve .venv'i ayrica kaynakliyor (bkz. arayuz/adimlar.py:30-36,
# surec.py). Bu yuzden burada sadece venv'i PATH'e eklemek yeterli.
set -e

export VIRTUAL_ENV="/opt/ogaca/.venv"
export PATH="/opt/ogaca/.venv/bin:$PATH"

cd /opt/ogaca/arayuz
exec python3 arayuz.py "$@"
