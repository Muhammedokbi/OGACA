#!/usr/bin/env bash
cd "$(dirname "$(readlink -f "$0")")"
xhost +si:localuser:"$(id -u)" >/dev/null 2>&1
exec ./run_ogaca_docker.sh
