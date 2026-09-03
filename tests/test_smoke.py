#!/usr/bin/env python3
"""VTD 없이도 돌릴 수 있는 기본 점검.

    python3 -m unittest discover -s tests -v
"""
import csv
import os
import struct
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src"))

from vtd_tools import paths          # noqa: E402
from vtd_tools.__main__ import tools  # noqa: E402


class TestLayout(unittest.TestCase):
    def test_paths_point_into_workspace(self):
        self.assertEqual(paths.ROOT, ROOT)
        self.assertTrue(paths.DATA.is_dir(), "data/ 폴더가 없다")

    def test_find_prefers_data_dir(self):
        """이름만 줘도 data/ 안에서 찾아야 한다 (어느 폴더에서 실행하든)."""
        self.assertEqual(paths.find("path_alt.csv"), str(paths.DATA / "path_alt.csv"))

    def test_out_puts_bare_name_in_data_dir(self):
        self.assertEqual(paths.out("x.csv"), str(paths.DATA / "x.csv"))
        self.assertEqual(paths.out("/tmp/x.csv"), "/tmp/x.csv")

    def test_every_module_compiles(self):
        mods = sorted((ROOT / "src" / "vtd_tools").glob("*.py"))
        r = subprocess.run([sys.executable, "-m", "py_compile"] + [str(m) for m in mods],
                           capture_output=True, text=True)
        self.assertEqual(r.returncode, 0, r.stderr)

    def test_dispatcher_lists_tools(self):
        self.assertIn("xodr_signals", tools())
        self.assertNotIn("paths", tools())


class TestPacketLog(unittest.TestCase):
    """--log 로 남긴 패킷 덤프를 probe_obj 가 그대로 되읽는가 (사전테스트 자료 수집용)."""

    PKT, SLOT, OFF = 1109, 36, 24
    F = struct.Struct("<Iffffffff")

    def _dump(self, path, frames=4):
        """차량·보행자·라바콘 하나씩 든 프레임을 frames 개 쓴다."""
        objs = [(7, 4.394, 1.808, 1.352), (9, 0.60, 0.70, 1.80), (11, 0.30, 0.30, 0.32)]
        with open(path, "wb") as f:
            for n in range(frames):
                pkt = bytearray(self.PKT)
                struct.pack_into("<6f", pkt, 0, 10.0 * n, 0.0, 0.0, 0.0, 0.0, 0.0)
                for k, (oid, L, W, H) in enumerate(objs):
                    self.F.pack_into(pkt, self.OFF + k * self.SLOT,
                                     oid, 20.0 + 10.0 * n, 0.0, 0.0, 0.0, 0.0, L, W, H)
                struct.pack_into("<I", pkt, 1104, 5)
                pkt[1108] = 1
                f.write(pkt)
        return len(objs)

    def test_csv_roundtrip(self):
        with tempfile.TemporaryDirectory() as d:
            log = Path(d) / "obj.bin"
            n_obj = self._dump(log, frames=4)
            r = subprocess.run([sys.executable, "-m", "vtd_tools", "probe_obj", str(log), "--csv"],
                               capture_output=True, text=True,
                               env={**os.environ, "PYTHONPATH": str(ROOT / "src")})
            self.assertEqual(r.returncode, 0, r.stderr)
            rows = list(csv.DictReader(r.stdout.splitlines()))

        self.assertEqual(len(rows), 4 * n_obj, "프레임x슬롯 수가 안 맞는다\n" + r.stdout[:400])
        self.assertEqual([x["kind"] for x in rows[:3]], ["차량", "보행자", "장애물"])
        self.assertEqual(rows[0]["ego_x"], "0.000")
        self.assertEqual(rows[-1]["ego_x"], "30.000", "마지막 프레임이 안 읽혔다")
        # 거리는 ego 와 물체가 같은 속도로 가므로 모든 프레임에서 20 m 로 같아야 한다
        self.assertTrue(all(x["dist"] == "20.000" for x in rows if x["id"] == "7"), rows[:4])


class TestDataFiles(unittest.TestCase):
    def test_route_csvs_have_expected_columns(self):
        for name in ("path_alt.csv", "path03_raw.csv"):
            with open(paths.DATA / name) as f:
                cols = csv.DictReader(f).fieldnames
            self.assertTrue({"x", "y", "traveled"} <= set(cols), "%s: %s" % (name, cols))


@unittest.skipUnless(paths.XODR.exists(), "xodr 파일이 없어 건너뜀 (VTD 미설치)")
class TestAgainstXodr(unittest.TestCase):
    """xodr 파싱 결과가 저장돼 있는 CSV 와 같은지 (회귀 방지)."""

    def _regen(self, module, expected):
        with tempfile.NamedTemporaryFile(suffix=".csv") as tmp:
            r = subprocess.run([sys.executable, "-m", "vtd_tools", module,
                                *( [str(paths.XODR)] if module == "xodr_signals" else [] ),
                                tmp.name],
                               capture_output=True, text=True,
                               env={**__import__("os").environ,
                                    "PYTHONPATH": str(ROOT / "src")})
            self.assertEqual(r.returncode, 0, r.stderr)
            self.assertEqual(Path(tmp.name).read_text(),
                             (paths.DATA / expected).read_text())

    def test_signals_world_reproducible(self):
        self._regen("xodr_signals", "signals_world.csv")

    def test_stoplines_world_reproducible(self):
        self._regen("xodr_stoplines", "stoplines_world.csv")


if __name__ == "__main__":
    unittest.main()
