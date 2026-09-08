#!/usr/bin/env bash
# 배경화면 런처 ② : 연결 점검. 아무것도 바꾸지 않는다.
cd "$HOME/vtd_ws_claude" || { echo "!! ~/vtd_ws_claude 없음"; read -r _; exit 1; }
scripts/check_link.sh
echo
read -r -p "엔터를 누르면 창을 닫는다 " _
