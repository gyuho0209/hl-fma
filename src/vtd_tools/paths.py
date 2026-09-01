#!/usr/bin/env python3
"""프로젝트 안의 경로와 VTD 설치 경로.

값 자체는 vtd_tools.config 가 정한다 (환경변수 > config.toml > 기본값).
여기서는 그 값으로 실제 경로를 조립하고, 어느 폴더에서 실행하든 같은 파일을
가리키도록 찾아주는 함수를 제공한다.
(예전에는 "../data/..." 상대경로라 scripts/ 안에서 실행할 때만 동작했다.)
"""
from pathlib import Path

from vtd_tools import config

PKG_DIR = Path(__file__).resolve().parent        # src/vtd_tools
ROOT = config.ROOT                               # 워크스페이스 루트

# --- 워크스페이스 안 ---------------------------------------------------------
DATA = config.DATA
SURVEY = ROOT / "survey"
DOCS = ROOT / "docs"

# --- VTD 설치 ---------------------------------------------------------------
VTD_ROOT = config.VTD_ROOT
XODR = config.XODR
SCENARIO_DIR = VTD_ROOT / "Data/Projects/SampleProject/Scenarios"
SCP_GENERATOR = VTD_ROOT / "Runtime/Tools/ScpGenerator/scpGenerator"
RDB_SNIFFER = VTD_ROOT / "Runtime/Tools/RDBSniffer/rdbSniffer"


def find(name):
    """입력 파일: 지금 폴더에 있으면 그것을, 없으면 data/ 안의 같은 이름을 쓴다."""
    p = Path(name).expanduser()
    if p.is_absolute() or p.exists():
        return str(p)
    return str(DATA / p)


def out(name):
    """출력 파일: 이름만 주면 data/ 에 쓰고, 경로를 주면 그대로 쓴다."""
    p = Path(name).expanduser()
    if p.is_absolute() or len(p.parts) > 1:
        return str(p)
    return str(DATA / p)


def data(name):
    """data/ 안의 파일 경로 (문자열)."""
    return str(DATA / name)
