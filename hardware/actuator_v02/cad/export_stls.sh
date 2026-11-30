#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
mkdir -p stl
for part in magnet_fit_coupon servo_window_coupon magnet_cup magnet_lid servo_stand; do
  echo "Exporting: ${part}"
  openscad -o "stl/${part}.stl" -D "part=\"${part}\"" cad/me696_rotating_magnet_v02.scad
done
