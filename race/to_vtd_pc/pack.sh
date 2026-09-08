#!/usr/bin/env bash
# VTD PC 로 넘길 꾸러미를 한 폴더에 모은다 (USB 로 복사할 것).
#
#   race/to_vtd_pc/pack.sh              # ~/Desktop/to_vtd_pc 에 만든다
#   race/to_vtd_pc/pack.sh /media/.../  # USB 에 바로
#
# 망 전환 스크립트는 race/net/ 원본을 그때그때 복사한다 (사본이 어긋나지 않게).
set -eu
HERE="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"
ROOT="$(cd "$HERE/../.." && pwd)"
OUT="${1:-$HOME/Desktop/to_vtd_pc}"
mkdir -p "$OUT"
cp "$HERE/README.txt" "$HERE/HL_FMA_VTD_LivingLab_EgoRoute.xml" "$OUT/"
cp "$ROOT/race/net/setup_vtd_host_net.sh" "$ROOT/race/net/restore_net.sh" "$OUT/"
chmod +x "$OUT"/*.sh
echo "꾸러미: $OUT"
ls -la "$OUT"
