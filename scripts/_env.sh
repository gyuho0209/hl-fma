#!/usr/bin/env bash
# 셸 스크립트들이 쓰는 VTD 접속 정보.
# 값은 파이썬 쪽과 같은 곳(vtd_tools.config: 환경변수 > config.toml > 기본값)에서 온다.
_ENV_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if _cfg="$(PYTHONPATH="$_ENV_ROOT/src${PYTHONPATH:+:$PYTHONPATH}" python3 -m vtd_tools.config --sh 2>/dev/null)"; then
    eval "$_cfg"
else                                   # 파이썬을 못 쓰는 상황이면 기본값으로
    VTD_HOST="${VTD_HOST:-127.0.0.1}"
    VTD_RDB_PORT="${VTD_RDB_PORT:-48190}"
    VTD_SCP_PORT="${VTD_SCP_PORT:-48179}"
    VTD_ROOT="${VTD_ROOT:-/home/auto/VIRES/VTD.2025.2}"
    SCP_GENERATOR="$VTD_ROOT/Runtime/Tools/ScpGenerator"
    RDB_SNIFFER="$VTD_ROOT/Runtime/Tools/RDBSniffer/rdbSniffer"
fi
