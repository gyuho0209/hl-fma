#!/usr/bin/env bash
# 대회망 연결 검증 — 읽기 전용. 네트워크 설정을 절대 바꾸지 않는다.
#
#   scripts/check_link.sh
#   IFACE=eno1 VTD_IP=192.168.50.11 scripts/check_link.sh
#
# 대회 절차 ③(USB 경로 전달) 전에 돌린다. ⑤ 이후에는 PC를 만지면 실격이므로
# 여기서 전부 끝내야 한다. 8단계를 끝까지 실행하고 마지막 요약만 보면 된다.
# set -e 를 쓰지 않는다 — 중간에 실패해도 나머지 단계를 계속 본다.

IFACE="${IFACE:-enp4s0}"
MY_IP="${MY_IP:-192.168.50.10/24}"
VTD_IP="${VTD_IP:-192.168.50.11}"
PROFILE="${PROFILE:-vtd-race}"
TCP_PORT="${TCP_PORT:-9910}"
UDP_PORT="${UDP_PORT:-9912}"
UDP_WAIT="${UDP_WAIT:-2}"

N_PASS=0
N_FAIL=0
NOTE=""

ok() { printf '[PASS] %s\n' "$1"; N_PASS=$((N_PASS+1)); }
ng() {
    printf '[FAIL] %s\n       -> %s\n' "$1" "$2"
    N_FAIL=$((N_FAIL+1))
    [ -z "$NOTE" ] && NOTE="$3"
}

printf '=== 대회망 연결 점검  %s ===\n\n' "$(date '+%H:%M:%S')"

# --- 1. 활성 NetworkManager 프로파일 -----------------------------------------
ACTIVE="$(nmcli -t -f NAME,DEVICE con show --active 2>/dev/null \
          | awk -F: -v d="$IFACE" '$2==d {print $1}')"
printf '1. %s 활성 프로파일: %s\n' "$IFACE" "${ACTIVE:-<없음>}"
if [ "$ACTIVE" = "$PROFILE" ]; then
    ok "프로파일 = $PROFILE"
else
    ng "프로파일이 $PROFILE 이 아니다 (지금: ${ACTIVE:-없음})" \
       "~/Desktop/setup_vtd_net.sh 실행" \
       "setup_vtd_net.sh"
fi

# --- 2. IP 주소 ---------------------------------------------------------------
ADDRS="$(ip -4 -o addr show dev "$IFACE" 2>/dev/null | awk '{print $4}' | tr '\n' ' ')"
printf '\n2. %s 주소: %s\n' "$IFACE" "${ADDRS:-<없음>}"
if printf '%s' "$ADDRS" | tr ' ' '\n' | grep -qx "$MY_IP"; then
    ok "$MY_IP 있음"
    OTHERS="$(printf '%s' "$ADDRS" | tr ' ' '\n' | grep -vx "$MY_IP" | grep -v '^$' | tr '\n' ' ')"
    [ -n "$OTHERS" ] && printf '       (주의) 다른 주소도 붙어 있다: %s\n' "$OTHERS"
else
    ng "$MY_IP 가 $IFACE 에 없다" \
       "~/Desktop/setup_vtd_net.sh 실행" \
       "setup_vtd_net.sh"
fi

# --- 3. 라우팅 (과거 실패 원인) -----------------------------------------------
RT="$(ip route get "$VTD_IP" 2>&1)"
printf '\n3. %s 로 가는 경로: %s\n' "$VTD_IP" "$RT"
if printf '%s' "$RT" | grep -q "dev $IFACE" && ! printf '%s' "$RT" | grep -q ' via '; then
    ok "$IFACE 로 직접 나간다 (게이트웨이 경유 아님)"
else
    ng "$VTD_IP 가 $IFACE 직결로 안 나간다" \
       "학교망 게이트웨이로 새고 있다 — setup_vtd_net.sh 로 vtd-race 활성화" \
       "라우팅"
fi

# --- 4. ping ------------------------------------------------------------------
printf '\n4. ping %s\n' "$VTD_IP"
PING_OUT="$(ping -c 2 -W 1 "$VTD_IP" 2>&1)"
PING_RC=$?
printf '%s\n' "$PING_OUT" | grep -E 'packets transmitted|rtt' | sed 's/^/       /'
if [ $PING_RC -eq 0 ]; then
    ok "응답 있음"
else
    ng "응답 없음" \
       "랜선 / 상대 PC IP(192.168.50.11/24) / 상대 방화벽 순으로 확인 — 5번 결과와 같이 볼 것" \
       "ping"
fi

# --- 5. ARP 캐시 (L2 / L3 구분) -----------------------------------------------
# 이 PC 에 net-tools(arp) 가 없어서 ip neigh 를 쓴다. 같은 ARP 캐시를 본다.
NEIGH="$(ip neigh show "$VTD_IP" dev "$IFACE" 2>/dev/null)"
# 랜선이 물리적으로 꽂혀 있는지(LOWER_UP)를 같이 본다. 이게 있어야
# "랜선 문제"와 "상대 IP 문제"를 가를 수 있다 — 헛되게 케이블을 다시 꽂지 않도록.
CARRIER="없음"
ip -o link show dev "$IFACE" 2>/dev/null | grep -q 'LOWER_UP' && CARRIER="있음"
printf '\n5. ARP 캐시: %s   (랜선 링크: %s)\n' "${NEIGH:-<비어 있음>}" "$CARRIER"
if printf '%s' "$NEIGH" | grep -q 'lladdr'; then
    ok "MAC 확인됨 — 랜선도 상대 PC 도 살아 있다"
    [ $PING_RC -ne 0 ] && printf '       -> MAC 은 보이는데 ping 이 안 되면 상대 PC 방화벽이다\n'
elif printf '%s' "$NEIGH" | grep -qE 'INCOMPLETE|FAILED'; then
    if [ "$CARRIER" = "있음" ]; then
        ng "ARP 요청은 나갔는데 응답이 없다 (INCOMPLETE)" \
           "랜선은 살아 있다 — 다시 꽂아도 소용없다. 상대 PC 주소가 $VTD_IP/24 인지 확인할 것" \
           "상대IP"
    else
        ng "ARP 무응답 + 랜선 링크 없음 (NO-CARRIER)" \
           "랜선이 안 꽂혔거나 죽었다. 케이블·포트 LED 확인 후 다시" \
           "랜선"
    fi
else
    if [ "$CARRIER" = "있음" ]; then
        ng "ARP 캐시가 비어 있다" \
           "랜선 링크는 있다. 4번 ping 이 ARP 를 유발하므로, 한 번 더 돌려볼 것" \
           "재시도"
    else
        ng "ARP 캐시 비어 있음 + 랜선 링크 없음 (NO-CARRIER)" \
           "랜선이 안 꽂혔거나 죽었다. 케이블·포트 LED 확인 후 다시" \
           "랜선"
    fi
fi

# --- 6. TCP 9910 핸드셰이크만 --------------------------------------------------
printf '\n6. TCP %s:%s 핸드셰이크\n' "$VTD_IP" "$TCP_PORT"
if nc -z -w2 "$VTD_IP" "$TCP_PORT" 2>/dev/null; then
    ok "포트 열림 (데이터는 보내지 않았다)"
else
    ng "포트가 안 열려 있다" \
       "상대 PC 에서 VTD 기동 + 시나리오 Init/Start 가 끝나야 열린다" \
       "9910"
fi

# --- 7. UDP 9912 실수신 --------------------------------------------------------
printf '\n7. UDP %s 수신 (%s초 대기)\n' "$UDP_PORT" "$UDP_WAIT"
UDP_OUT="$(python3 - "$UDP_PORT" "$UDP_WAIT" <<'PY' 2>&1
import socket, sys, time
port, wait = int(sys.argv[1]), float(sys.argv[2])
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
try:
    s.bind(("0.0.0.0", port))
except OSError as e:
    print("BIND_FAIL %s" % e)
    raise SystemExit(2)
s.settimeout(0.2)
total = pkts = 0
src = "-"
end = time.monotonic() + wait
while time.monotonic() < end:
    try:
        d, a = s.recvfrom(65536)
    except socket.timeout:
        continue
    except OSError:
        break
    total += len(d); pkts += 1; src = "%s:%d" % a
print("RECV %d %d %s" % (total, pkts, src))
PY
)"
case "$UDP_OUT" in
    BIND_FAIL*)
        printf '       %s\n' "$UDP_OUT"
        ng "$UDP_PORT 를 bind 하지 못했다" \
           "이미 다른 프로세스가 쓰고 있다: ss -lunp | grep $UDP_PORT" \
           "9912-bind" ;;
    RECV*)
        set -- $UDP_OUT
        BYTES="$2"; PKTS="$3"; SRC="$4"
        printf '       %s 바이트 / %s 패킷 / 송신측 %s\n' "$BYTES" "$PKTS" "$SRC"
        if [ "$BYTES" -gt 0 ] 2>/dev/null; then
            ok "실제 데이터 수신"
        else
            ng "0 바이트 — 소켓은 열렸지만 아무것도 안 온다" \
               "상대 PC 가 아직 안 보내는 중이거나, 목적지 IP 가 우리가 아니다. 우리 코드에 9912 수신부는 없다(정상)" \
               "9912-무수신"
        fi ;;
    *)
        printf '       %s\n' "$UDP_OUT"
        ng "UDP 점검을 못 돌렸다" "python3 확인: command -v python3" "9912-실행" ;;
esac

# --- 8. 요약 -------------------------------------------------------------------
printf '\n============================================\n'
printf ' 결과: PASS %d / FAIL %d\n' "$N_PASS" "$N_FAIL"
if [ "$N_FAIL" -eq 0 ]; then
    printf ' 전부 통과. 절차 ③(USB 경로 전달)로 넘어가도 된다.\n'
else
    printf ' 먼저 볼 것: %s\n' "$NOTE"
    printf ' 위에서 [FAIL] 줄의 -> 안내를 순서대로 처리할 것.\n'
fi
printf '============================================\n'
exit 0
