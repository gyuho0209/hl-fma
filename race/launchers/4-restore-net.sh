#!/usr/bin/env bash
# 배경화면 런처 ④ : 학교망으로 되돌린다
# 원본은 저장소 안에 있다: race/launchers/4-restore-net.sh
ROOT="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/../.." && pwd)"
"$ROOT/race/net/restore_net.sh"
echo
read -r -p "엔터를 누르면 창을 닫는다 " _
