#!/usr/bin/env python3
"""도구 실행기.  사용법: python -m vtd_tools <도구> [인자...]"""
import runpy
import sys
from pathlib import Path

_HIDDEN = {"__init__", "__main__", "config", "net", "paths"}


def tools():
    return sorted(p.stem for p in Path(__file__).resolve().parent.glob("*.py")
                  if p.stem not in _HIDDEN)


def _summary(name):
    """모듈 docstring 첫 줄을 소스에서 직접 읽는다 (import 하지 않는다)."""
    src = (Path(__file__).resolve().parent / (name + ".py")).read_text(errors="replace")
    for q in ('"""', "'''"):
        i = src.find(q)
        if i < 0:
            continue
        body = src[i + 3:].lstrip("\n")
        return body.split("\n", 1)[0].strip().rstrip('"' + "'")
    return ""


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    names = tools()
    if not argv or argv[0] in ("-h", "--help", "help"):
        print("사용법: vtd <도구> [인자...]\n")
        print("사용 가능한 도구:")
        for t in names:
            print("  %-18s %s" % (t, _summary(t)))
        return 0
    name = argv[0]
    if name not in names:
        print("모르는 도구: %s   (vtd --help 로 목록 확인)" % name, file=sys.stderr)
        return 2
    sys.argv = [name] + argv[1:]
    runpy.run_module("vtd_tools." + name, run_name="__main__", alter_sys=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
