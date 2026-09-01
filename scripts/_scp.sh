#!/usr/bin/env bash
# VTD에 SCP 명령 1개를 보낸다.  사용법: ./_scp.sh '<SimCtrl><Start/></SimCtrl>'
. "$(dirname "$0")/_env.sh"
cd "$SCP_GENERATOR" || exit 1
timeout 15 ./scpGenerator -S "$VTD_HOST" -p "$VTD_SCP_PORT" -w -i "$1" 2>&1 | grep -E "sendTestMessage|error|ERROR" || true
