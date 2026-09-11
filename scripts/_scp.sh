#!/usr/bin/env bash
# VTD에 SCP 명령 1개를 보낸다.  사용법: ./_scp.sh '<SimCtrl><Start/></SimCtrl>'
#
# **실패하면 0이 아닌 값으로 끝난다.** 예전에는 마지막 줄이
#     ... | grep -E "sendTestMessage|error|ERROR" || true
# 이라서 두 겹으로 실패를 삼켰다.
#   1. `|| true` 가 종료코드를 0으로 덮었다
#   2. grep 패턴이 실제 실패 문구를 안 잡았다. 닿지 않는 호스트에서 나오는 것은
#      `FATAL (PortTCPClient): "PortTCPClient::open: select failed"` 와
#      `could not open client port` 인데 둘 다 error/ERROR 가 아니다.
# 그래서 reload_scenario.sh 가 [1/4]~[4/4] 를 다 찍고 정상 종료하는데 VTD 에는
# 아무것도 안 닿는 일이 생겼다. 성공과 화면이 똑같았다. (2026-09-11 실측)
set -u
. "$(dirname "$0")/_env.sh"

CMD="${1:?사용법: _scp.sh '<SimCtrl><Start/></SimCtrl>'}"
OUT="$(mktemp)"
trap 'rm -f "$OUT"' EXIT

cd "$SCP_GENERATOR" || { echo "!! scpGenerator 폴더가 없다: $SCP_GENERATOR" >&2; exit 1; }
timeout 15 ./scpGenerator -S "$VTD_HOST" -p "$VTD_SCP_PORT" -w -i "$CMD" > "$OUT" 2>&1
rc=$?

# 성공 판정은 **"sendTestMessage" 가 찍혔는가 하나뿐**이다.
# scpGenerator 의 종료코드도, 실패 문구도 판별력이 없다 (2026-09-11 실측, 자체 SCP
# 서버를 띄워 재현):
#                     종료코드  sendTestMessage  could not open
#   즉시 성공              1          1               0
#   재시도 후 성공         1          1               4     <- -w 가 연결될 때까지 재시도한다
#   실패 (안 닿음)       124          0             다수
# 성공해도 1 을 준다. 그리고 -w 는 연결될 때까지 재시도하므로 성공한 경우에도 앞선
# 시도의 "could not open" 이 남는다. 처음 고칠 때(8744490) 종료코드와 실패 문구로
# 판정했더니 성공마다 실패로 읽어 reload_scenario.sh 가 1단계에서 멈췄다.
why=""
if ! grep -q "sendTestMessage" "$OUT"; then
    if [ "$rc" -eq 124 ]; then why="15초 안에 연결 못 함"
    elif grep -qE "FATAL|could not open client port" "$OUT"; then why="연결 실패 (출력에 FATAL/could not open)"
    else why="명령을 보낸 흔적(sendTestMessage)이 없다 (종료코드 $rc)"
    fi
fi

if [ -n "$why" ]; then
    echo "!! SCP 실패: $why" >&2
    echo "!!   보낸 곳: $VTD_HOST:$VTD_SCP_PORT   (config.toml 의 [net] host)" >&2
    echo "!!   명령    : $CMD" >&2
    echo "!!   VTD 가 이 PC 에서 돌면 VTD_HOST=127.0.0.1 로 보내야 한다." >&2
    sed -n '$!{/FATAL\|could not open\|WARNING/p}' "$OUT" | tail -3 | sed 's/^/!!   /' >&2
    exit 1
fi

grep -E "sendTestMessage|error|ERROR" "$OUT"
exit 0
