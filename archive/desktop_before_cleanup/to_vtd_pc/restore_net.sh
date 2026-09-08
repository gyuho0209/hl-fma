#!/usr/bin/env bash
# 학교망 복귀: 대회망 프로파일을 내리고 원래 유선 프로파일을 다시 올린다.
#
#   ~/Desktop/restore_net.sh
#
# [확인됨 2026-09-07] 이 PC 의 학교망은 DHCP 가 아니라 고정 IP 다.
#     프로파일  "유선 연결 1"   UUID 15fc07d5-6ede-3bb2-859a-397c03f8828a
#     ipv4.method = manual
#     203.253.177.228/16,  gateway 203.253.177.10
# 그래서 "DHCP 로 복귀"가 아니라 "원래 프로파일을 다시 올리기" 가 맞다.
# (setup_vtd_net.sh 가 이 프로파일을 건드리지 않으므로 값이 그대로 남아 있다)
set -u

SCHOOL_UUID="15fc07d5-6ede-3bb2-859a-397c03f8828a"
PROFILES="vtd-race vtd-host"      # 제어기(.10) / VTD Host(.11) 둘 다 내린다

if [ "$(id -u)" -ne 0 ]; then
    echo "root 권한이 필요하다 - sudo 로 다시 실행한다"
    exec sudo -- "$0" "$@"
fi

command -v nmcli >/dev/null 2>&1 || { echo "!! nmcli 가 없다 - 확인 필요"; exit 1; }

if ! nmcli -t -f UUID connection show | grep -qx "$SCHOOL_UUID"; then
    echo "!! 학교망 프로파일(UUID $SCHOOL_UUID)을 못 찾았다."
    echo "   아래 목록에서 유선 프로파일을 골라 직접 올릴 것:"
    echo "     nmcli connection up \"<이름>\""
    echo
    nmcli -t -f NAME,UUID,TYPE,DEVICE connection show
    exit 1
fi

# 대회망 프로파일이 올라가 있으면 먼저 내린다 (없으면 조용히 넘어간다)
for P in $PROFILES; do
    if nmcli -t -f NAME connection show --active | grep -qx "$P"; then
        echo "  '$P' 내림"
        nmcli connection down "$P" || true
    fi
done

echo "  학교망 프로파일 올림"
nmcli connection up uuid "$SCHOOL_UUID" \
    || { echo "!! 활성화 실패 - 랜선이 학교망에 꽂혀 있는지 확인할 것"; exit 1; }

echo
ip -br addr show
echo
echo "--- 기본 경로 ---"
ip route | grep '^default' || echo "  (기본 경로 없음)"

cat <<'EOF'

========================================================
 학교망 복귀됨  (203.253.177.228/16,  GW 203.253.177.10)
========================================================
 인터넷 확인:  ping -c2 203.253.177.10
EOF
