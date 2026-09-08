#!/usr/bin/env bash
# 배경화면 런처 ①-A : vtd-race NetworkManager 프로파일로 전환 (되돌리기 안전)
# 원본은 저장소 안에 있다: race/launchers/1a-race-net-profile.sh
ROOT="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/../.." && pwd)"
"$ROOT/race/net/setup_vtd_net.sh"
echo
read -r -p "엔터를 누르면 창을 닫는다 " _
