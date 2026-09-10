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

# 실패 판정 셋. 하나라도 걸리면 실패다.
why=""
[ "$rc" -eq 124 ] && why="15초 안에 안 끝났다 (연결 안 됨)"
[ -z "$why" ] && [ "$rc" -ne 0 ] && why="scpGenerator 종료코드 $rc"
[ -z "$why" ] && grep -qE "FATAL|could not open client port|waiting for connection" "$OUT" \
    && why="연결 실패 (출력에 FATAL/could not open)"

if [ -n "$why" ]; then
    echo "!! SCP 실패: $why" >&2
    echo "!!   보낸 곳: $VTD_HOST:$VTD_SCP_PORT   (config.toml 의 [net] host)" >&2
    echo "!!   명령    : $CMD" >&2
    echo "!!   VTD 가 이 PC 에서 돌면 VTD_HOST=127.0.0.1 로 보내야 한다." >&2
    sed -n '$!{/FATAL\|could not open\|WARNING/p}' "$OUT" | tail -3 | sed 's/^/!!   /' >&2
    exit 1
fi

grep -E "sendTestMessage|error|ERROR" "$OUT" || true
exit 0
