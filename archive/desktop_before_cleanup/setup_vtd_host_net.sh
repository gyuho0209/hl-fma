#!/usr/bin/env bash
# 대회망 전환 (VTD PC 쪽): 유선 인터페이스를 192.168.50.11/24 로 바꾼다.
#
#   ~/Desktop/setup_vtd_host_net.sh              # enp4s0 에 적용
#   IFACE=eno1 ~/Desktop/setup_vtd_host_net.sh   # 인터페이스 이름이 다를 때
#
# 짝: 제어기 PC 는 ~/Desktop/setup_vtd_net.sh 로 192.168.50.10 을 잡는다.
# 되돌리기(학교망 복귀):  ~/Desktop/restore_net.sh
#
# 학교망 프로파일("유선 연결 1")은 건드리지 않는다.
# 별도 프로파일 "vtd-host" 를 만들어 그것만 올렸다 내린다.
# autoconnect=no 라서 재부팅하면 저절로 학교망으로 돌아온다.
set -u

IFACE="${IFACE:-enp4s0}"
PROFILE="vtd-host"
ADDR="192.168.50.11/24"
PEER="192.168.50.10"          # 제어기 PC

# --- 필요하면 sudo 로 재실행 ---
if [ "$(id -u)" -ne 0 ]; then
    echo "root 권한이 필요하다 - sudo 로 다시 실행한다"
    exec sudo -- "$0" "$@"
fi

command -v nmcli >/dev/null 2>&1 || {
    echo "!! nmcli 가 없다. NetworkManager 환경이 아니다 - 확인 필요"; exit 1; }

# --- 인터페이스 확인. 없으면 목록만 보여주고 안전 종료 ---
if ! ip link show "$IFACE" >/dev/null 2>&1; then
    echo "!! 인터페이스 '$IFACE' 가 없다. 아래에서 유선 이름을 확인할 것."
    echo
    ip -br addr
    echo
    echo "   맞는 이름으로 다시 실행:  IFACE=<이름> $0"
    exit 1
fi

echo "=== 대상 인터페이스: $IFACE ==="
echo "--- 바꾸기 전 ---"
ip -br addr show "$IFACE"
echo

# --- 프로파일 준비 (있으면 갱신, 없으면 생성) ---
if nmcli -t -f NAME connection show | grep -qx "$PROFILE"; then
    echo "  기존 프로파일 '$PROFILE' 갱신"
    nmcli connection modify "$PROFILE" \
        connection.interface-name "$IFACE" \
        ipv4.method manual ipv4.addresses "$ADDR" ipv4.gateway "" \
        ipv4.never-default yes ipv6.method disabled \
        connection.autoconnect no \
        || { echo "!! 프로파일 갱신 실패"; exit 1; }
else
    echo "  프로파일 '$PROFILE' 새로 생성"
    nmcli connection add type ethernet con-name "$PROFILE" ifname "$IFACE" \
        ipv4.method manual ipv4.addresses "$ADDR" \
        ipv4.never-default yes ipv6.method disabled \
        connection.autoconnect no \
        || { echo "!! 프로파일 생성 실패"; exit 1; }
fi

echo "  '$PROFILE' 활성화"
nmcli connection up "$PROFILE" \
    || { echo "!! 활성화 실패 - 랜선이 꽂혀 있는지 확인할 것"; exit 1; }

echo
echo "--- 바꾼 뒤 ---"
ip -br addr show
echo
echo "--- 9910 / 48179 바인딩 확인 (VTD 가 떠 있어야 보인다) ---"
ss -ltn 2>/dev/null | grep -E "9910|48179" || echo "  (아직 VTD 가 안 떠 있다)"

cat <<EOF

========================================================
 이 PC(VTD Host)=192.168.50.11 설정됨, 제어기 PC 는 $PEER
========================================================
 VTD 는 9910/48179 를 0.0.0.0 에 열므로 별도 설정이 필요 없다.
 제어기 PC 에서 접속 확인:
   VTD_HOST=192.168.50.11 VTD_RECONNECT_ATTEMPTS=2 bin/vtd probe_obj 5

 학교망으로 되돌리기:
   ~/Desktop/restore_net.sh
EOF
