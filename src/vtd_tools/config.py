#!/usr/bin/env python3
"""VTD 접속/설치 설정을 한곳에서 결정한다.

우선순위:  환경변수  >  config.toml  >  기본값

워크스페이스 루트의 `config.toml` 로 덮어쓴다 (VTD_CONFIG 로 다른 파일 지정 가능):

    [net]
    host = "192.168.0.42"     # VTD가 다른 PC에서 돌 때
    task_port = 9910

    [vtd]
    root = "/opt/VIRES/VTD.2025.2"

셸에서 쓰려면:  eval "$(python3 -m vtd_tools.config --sh)"
지금 값을 보려면: python3 -m vtd_tools.config
"""
import os
import sys
import tomllib
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent.parent      # 워크스페이스 루트

# (섹션, 키, 환경변수, 기본값, 형변환)
_SPEC = [
    ("net", "host",               "VTD_HOST",               "127.0.0.1", str),
    ("net", "rdb_port",           "VTD_RDB_PORT",           48190,       int),
    ("net", "scp_port",           "VTD_SCP_PORT",           48179,       int),
    ("net", "task_port",          "VTD_TASK_PORT",          9910,        int),
    ("net", "connect_timeout",    "VTD_CONNECT_TIMEOUT",    5.0,         float),
    ("net", "recv_timeout",       "VTD_RECV_TIMEOUT",       2.0,         float),
    ("net", "reconnect_delay",    "VTD_RECONNECT_DELAY",    1.0,         float),
    # 0 이면 무한 재시도
    ("net", "reconnect_attempts", "VTD_RECONNECT_ATTEMPTS", 10,          int),
    ("vtd", "root",               "VTD_ROOT",               "/home/auto/VIRES/VTD.2025.2", str),
    ("vtd", "xodr",               "VTD_XODR",               "",          str),   # 빈 값 = root 기준 기본 경로
    ("paths", "data",             "VTD_DATA",               "",          str),   # 빈 값 = <루트>/data
]


def _config_file():
    p = os.environ.get("VTD_CONFIG")
    return Path(p).expanduser() if p else ROOT / "config.toml"


def _load_file():
    f = _config_file()
    if not f.is_file():
        return {}
    with open(f, "rb") as fh:
        return tomllib.load(fh)


def load():
    """설정 dict 를 만든다.  {'host': ..., 'rdb_port': ..., ...}"""
    doc = _load_file()
    out = {}
    for section, key, env, default, cast in _SPEC:
        raw = os.environ.get(env)
        if raw is None:
            raw = doc.get(section, {}).get(key, default)
        try:
            out[key] = cast(raw)
        except (TypeError, ValueError):
            raise SystemExit("설정값이 잘못됐습니다: %s.%s = %r (%s 이어야 함)"
                             % (section, key, raw, cast.__name__))
    return out


_C = load()

HOST = _C["host"]
RDB_PORT = _C["rdb_port"]            # RDB 스트림 (차량 상태)
SCP_PORT = _C["scp_port"]            # SCP 명령
TASK_PORT = _C["task_port"]          # 참가자 인터페이스 (Ego 조종)
CONNECT_TIMEOUT = _C["connect_timeout"]
RECV_TIMEOUT = _C["recv_timeout"]
RECONNECT_DELAY = _C["reconnect_delay"]
RECONNECT_ATTEMPTS = _C["reconnect_attempts"]

VTD_ROOT = Path(_C["root"]).expanduser()
XODR = (Path(_C["xodr"]).expanduser() if _C["xodr"]
        else VTD_ROOT / "Runtime/Tools/ROD/DefaultProject/Odr/HL_FMA_VTD_LivingLab.xodr")
DATA = (Path(_C["data"]).expanduser() if _C["data"]
        else (ROOT / "data" if (ROOT / "data").is_dir() else Path.cwd() / "data"))


def _sh():
    """셸에서 eval 할 수 있는 형태로 출력."""
    from vtd_tools import paths
    items = [
        ("VTD_HOST", HOST), ("VTD_RDB_PORT", RDB_PORT),
        ("VTD_SCP_PORT", SCP_PORT), ("VTD_TASK_PORT", TASK_PORT),
        ("VTD_ROOT", VTD_ROOT), ("VTD_XODR", XODR), ("VTD_DATA", DATA),
        ("SCP_GENERATOR", paths.SCP_GENERATOR.parent), ("RDB_SNIFFER", paths.RDB_SNIFFER),
    ]
    for k, v in items:
        print("%s='%s'" % (k, str(v).replace("'", "'\\''")))


def _show():
    src = _config_file()
    print("설정 파일: %s%s" % (src, "" if src.is_file() else "  (없음 - 기본값 사용)"))
    for section, key, env, default, _cast in _SPEC:
        mark = "  <- 환경변수 %s" % env if env in os.environ else ""
        print("  %-8s %-20s = %-30s%s" % (section, key, _C[key], mark))
    print("  파생     xodr                 = %s" % XODR)
    print("  파생     data                 = %s" % DATA)


if __name__ == "__main__":
    _sh() if "--sh" in sys.argv else _show()
