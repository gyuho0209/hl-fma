#!/usr/bin/env python3
"""VTD 없이도 돌릴 수 있는 기본 점검.

    python3 -m unittest discover -s tests -v
"""
import csv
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
