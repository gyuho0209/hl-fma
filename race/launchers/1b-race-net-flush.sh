#!/usr/bin/env bash
# 배경화면 런처 ①-B : ip 명령으로 직접 설정. 학교망 유선 주소가 날아간다.
set -u
IFACE="${IFACE:-enp4s0}"
echo "=== 바꾸기 전 ==="
ip -br addr
echo
echo "!! $IFACE 의 주소를 전부 지우고 192.168.50.10/24 만 남긴다."
echo "!! 유선 인터넷이 끊긴다. 되돌리려면 배경화면 ④ 학교망 복귀."
read -r -p "계속하려면 엔터, 취소하려면 Ctrl+C " _
sudo ip addr flush dev "$IFACE"      || echo "!! 주소 삭제 실패"
sudo ip addr add 192.168.50.10/24 dev "$IFACE" || echo "!! IP 설정 실패"
sudo ip link set "$IFACE" up         || echo "!! 링크 UP 실패"
echo
echo "=== 바꾼 뒤 ==="
ip -br addr
echo
echo "--- 192.168.50.11 로 가는 경로 ---"
ip route get 192.168.50.11 2>&1
echo
read -r -p "엔터를 누르면 창을 닫는다 " _
