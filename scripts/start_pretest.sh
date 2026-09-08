#!/usr/bin/env bash
# 사전테스트 시작 — 네트워크 설정 -> 접속 확인 -> 경로 파일 점검 -> 주행.
#
# 이 PC(컨트롤러)와 VTD PC 를 랜선으로 직결해 쓰는 2대 구성을 전제로 한다.
# 재부팅하거나 랜선을 옮겨 꽂으면 IP 가 날아가므로, 현장에서는 항상 이것부터 돌린다.
#
# 사용법:
#   scripts/start_pretest.sh            # 네트워크 + 점검 + 주행 (순항속도 7.9 m/s)
#   scripts/start_pretest.sh 10         # 순항속도 지정
#   scripts/start_pretest.sh --no-drive # 준비만 하고 멈춘다 (주행은 손으로)
#   scripts/start_pretest.sh --flush    # enp4s0 주소를 전부 지우고 192.168.50.10 만 남긴다
#   scripts/start_pretest.sh --no-net   # IP 는 이미 맞다. 확인만 하고 안 건드린다
#
# 환경변수로 바꿀 수 있는 것:
#   IFACE=enp4s0            랜 포트 이름  (ip -br addr 로 확인)
#   MY_IP=192.168.50.10/24  이 PC 주소
#   VTD_HOST=...            상대(VTD) 주소.  안 주면 config.toml 값을 쓴다
#
# VTD 가 이 PC 에서 도는 경우(VTD_HOST 가 로컬)에는 라이선스 서버(lmgrd)까지 확인하고
# race_day.sh 로 넘긴다. 자세한 내용은 docs/local_test.md.
set -u

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
IFACE="${IFACE:-enp4s0}"
MY_IP="${MY_IP:-192.168.50.10/24}"
ROUTE="$ROOT/data/course.route.csv"

SPEED=7.9
DO_NET=1; DO_FLUSH=0; DO_DRIVE=1
for a in "$@"; do
    case "$a" in
        --no-net)   DO_NET=0 ;;
        --flush)    DO_FLUSH=1 ;;
        --no-drive) DO_DRIVE=0 ;;
        -h|--help)  awk 'NR>1 && /^#/ {sub(/^# ?/,""); print; next} NR>1 {exit}' "${BASH_SOURCE[0]}"; exit 0 ;;
        -*)         echo "!! 모르는 옵션: $a  (--help)"; exit 2 ;;
        *)          SPEED="$a" ;;
    esac
done

T0=$(date +%s)
say()  { printf '\n=== %s  (%ds 경과) ===\n' "$1" "$(( $(date +%s) - T0 ))"; }
warn() { printf '  !! %s\n' "$1"; }
die()  { printf '\n!! %s\n' "$1"; shift; for l in "$@"; do printf '   %s\n' "$l"; done; exit 1; }

# 포트가 실제로 접속을 받는지 본다 (ss 는 상대 PC 포트를 못 본다).
port_open() {
    timeout 3 bash -c "exec 3<>/dev/tcp/$1/$2" 2>/dev/null
}

say "1/5  네트워크 ($IFACE)"
ip link show "$IFACE" > /dev/null 2>&1 || die "랜 포트 '$IFACE' 가 없다." \
    "지금 있는 것:  $(ip -br link | awk '{printf "%s ", $1}')" \
    "IFACE=<이름> scripts/start_pretest.sh 로 지정할 것."

# 랜 포트가 관리상 UP 인지 / 원하는 주소가 이미 붙어 있는지.
# 둘 다 맞으면 sudo 를 아예 안 부른다 (암호 물어보는 데서 멈추지 않게).
link_up()  { ip -o link show dev "$IFACE" | sed -n 's/.*<\([^>]*\)>.*/\1/p' | tr ',' '\n' | grep -qx UP; }
have_ip()  { ip -4 -o addr show dev "$IFACE" | awk '{print $4}' | grep -qx "$MY_IP"; }

if [ "$DO_NET" = "0" ]; then
    echo "  건드리지 않음 (--no-net)"
    have_ip || warn "$MY_IP 가 $IFACE 에 없다 - 이대로면 VTD PC 와 통신이 안 될 수 있다"
elif [ "$DO_FLUSH" = "1" ]; then
    echo "  주소 전부 삭제 후 $MY_IP 재설정 (--flush, sudo 필요)"
    sudo ip addr flush dev "$IFACE" || die "주소 삭제 실패 ($IFACE)"
    sudo ip addr add "$MY_IP" dev "$IFACE" || die "IP 설정 실패: $MY_IP"
    sudo ip link set "$IFACE" up || die "랜 포트를 올리지 못했다 ($IFACE)"
elif have_ip && link_up; then
    echo "  $MY_IP 이미 설정돼 있다 - 손댈 것 없음"
else
    link_up || { echo "  랜 포트 올림 (sudo 필요)"; sudo ip link set "$IFACE" up || die "랜 포트를 올리지 못했다 ($IFACE)"; }
    have_ip || { echo "  $MY_IP 추가 (sudo 필요)"; sudo ip addr add "$MY_IP" dev "$IFACE" \
        || die "IP 설정 실패: $MY_IP" "이미 다른 포트에 같은 주소가 있는지 볼 것:  ip -br addr"; }
fi

# 같은 포트에 다른 주소가 남아 있으면 알려만 준다. 지우는 건 --flush 를 시켜야 지운다
# (학교망 주소까지 날아가면 인터넷이 끊긴다).
others="$(ip -4 -o addr show dev "$IFACE" | awk '{print $4}' | grep -vx "$MY_IP" | tr '\n' ' ')"
[ -n "$others" ] && warn "같은 포트에 다른 주소도 있다: $others  (통신이 꼬이면 --flush 로 다시)"
ip -br addr show dev "$IFACE" | sed 's/^/  /'

say "2/5  접속 설정"
# 파이썬 도구와 셸이 같은 값을 보는지 여기서 한 번에 확인한다 (환경변수 > config.toml > 기본값).
. "$ROOT/scripts/_env.sh"
PYTHONPATH="$ROOT/src" python3 -m vtd_tools.config | sed 's/^/  /'

IS_LOCAL=0
case "$VTD_HOST" in
    127.0.0.1|localhost|::1) IS_LOCAL=1 ;;
    *) ip -4 -o addr show | awk '{print $4}' | cut -d/ -f1 | grep -qx "$VTD_HOST" && IS_LOCAL=1 ;;
esac

say "3/5  VTD PC 도달 확인 ($VTD_HOST)"
if [ "$IS_LOCAL" = "1" ]; then
    echo "  VTD_HOST 가 이 PC 다 - 로컬 실행으로 진행한다"
elif ping -c 1 -W 2 "$VTD_HOST" > /dev/null 2>&1; then
    echo "  ping 응답 있음"
else
    die "VTD PC($VTD_HOST) 가 ping 에 응답하지 않는다." \
        "랜선, 상대 PC 의 IP(192.168.50.11/24 여야 한다), 방화벽 순으로 볼 것." \
        "상대 PC 에서:  sudo ip addr add 192.168.50.11/24 dev <포트> && sudo ip link set <포트> up" \
        "IP 를 바꿨으면:  VTD_HOST=<주소> scripts/start_pretest.sh"
fi

say "4/5  경로 파일 확인"
[ -f "$ROUTE" ] || die "경로 파일이 없다: $ROUTE" \
    "받은 waypoint CSV 를 data/course.csv 로 복사한 뒤:" \
    "  scripts/run_course.sh data/course.csv $SPEED"
printf '  %-28s %s 행\n' "$(basename "$ROUTE")" "$(( $(wc -l < "$ROUTE") - 1 ))"
for ext in stops curv turn; do
    f="${ROUTE%.csv}.$ext.csv"
    if [ -f "$f" ]; then
        printf '  %-28s %s 행\n' "$(basename "$f")" "$(( $(wc -l < "$f") - 1 ))"
    else
        warn "$(basename "$f") 없음 - 이 경로용으로 다시 만들 것 (scripts/run_course.sh)"
    fi
done

say "5/5  시뮬레이션"
if [ "$IS_LOCAL" = "1" ]; then
    # 재부팅 후에는 라이선스 서버가 안 떠 있다. 안 띄우면 VTD 가 아예 안 뜬다.
    if pgrep -x lmgrd > /dev/null 2>&1; then
        echo "  라이선스 서버(lmgrd) 떠 있음"
    else
        echo "  라이선스 서버(lmgrd) 기동 - sudo 필요 (sudo 없이 띄우면 벤더데몬이 죽는다)"
        sudo bash -c 'B="/msc/MSC.Software/MSC Licensing/Beryllium"; nohup "$B/lmgrd" \
            -c "$B/license.dat" -l "/msc/MSC.Software/MSC Licensing/LOG/lmgrd.log" \
            -local -2 -p -x lmremove >/dev/null 2>&1 &'
        sleep 3
        pgrep -x lmgrd > /dev/null 2>&1 \
            || die "lmgrd 가 안 떴다." \
                   "락파일이 남았을 수 있다:  sudo rm -f /var/tmp/lockMSC  후 재시도" \
                   "로그: /msc/MSC.Software/MSC Licensing/LOG/lmgrd.log  (docs/local_test.md 1장)"
    fi
    if [ "$DO_DRIVE" = "0" ]; then
        echo ""
        echo "  준비 끝 (--no-drive). VTD 기동부터 주행까지:"
        echo "    scripts/race_day.sh $SPEED"
        exit 0
    fi
    echo "  VTD 기동 + 시나리오 로드 + 주행은 race_day.sh 가 이어서 한다"
    exec "$ROOT/scripts/race_day.sh" "$SPEED"
fi

# 여기부터는 VTD 가 상대 PC 에 있는 경우. VTD 기동은 그쪽 사람이 한다.
TASK_OPEN=0
for p in "$VTD_SCP_PORT" "$VTD_TASK_PORT"; do
    if port_open "$VTD_HOST" "$p"; then
        echo "  포트 $p 열림"
        [ "$p" = "$VTD_TASK_PORT" ] && TASK_OPEN=1
    else
        warn "포트 $p 안 열림"
    fi
done

if [ "$TASK_OPEN" = "0" ]; then
    die "참가자 인터페이스($VTD_HOST:$VTD_TASK_PORT)가 안 열려 있다." \
        "상대 PC 에서 VTD 기동 + 시나리오 Init/Start 가 끝나야 열린다." \
        "상대 PC 에서:  cd ~/vtd_ws_claude && NO_DRIVE=1 scripts/race_day.sh" \
        "열린 뒤 이 PC 에서:  scripts/start_pretest.sh --no-net $SPEED"
fi

if [ "$DO_DRIVE" = "0" ]; then
    echo ""
    echo "  준비 끝 (--no-drive). 주행하려면:"
    echo "    ./bin/vtd drive_ego_route $ROUTE $SPEED"
    exit 0
fi

echo ""
echo "  주행 시작 ($ROUTE, ${SPEED} m/s)"
echo "  이 시점부터는 대회 규정상 컨트롤러 PC 를 조작하면 안 된다."
exec "$ROOT/bin/vtd" drive_ego_route "$ROUTE" "$SPEED" ${DRIVE_ARGS:-}
