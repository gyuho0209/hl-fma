#!/usr/bin/env python3
"""gen_course (연습용 코스 생성기) 점검.

    python3 -m unittest discover -s tests -v

맵(.xodr)이 있어야 도는 것은 따로 표시해 두었다. 없으면 건너뛴다.
"""
import json
import subprocess
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src"))

from vtd_tools import paths            # noqa: E402
from vtd_tools import gen_course as G   # noqa: E402


def run(*args, tool="gen_course"):
    """도구를 돌리고 (종료코드, JSON) 을 준다."""
    r = subprocess.run([sys.executable, "-m", "vtd_tools", tool] + list(args),
                       capture_output=True, text=True,
                       env={"PYTHONPATH": str(ROOT / "src"), "PATH": "/usr/bin:/bin"})
    return r.returncode, json.loads(r.stdout)


def run_text(*args, tool="map_block"):
    r = subprocess.run([sys.executable, "-m", "vtd_tools", tool] + list(args),
                       capture_output=True, text=True,
                       env={"PYTHONPATH": str(ROOT / "src"), "PATH": "/usr/bin:/bin"})
    return r.returncode, r.stdout


class TestArgs(unittest.TestCase):
    """입력 파싱은 맵 없이도 돈다."""

    def test_defaults(self):
        cfg, bad = G.parse_args([])
        self.assertEqual(bad, [])
        self.assertIsNone(cfg["seed"])
        self.assertFalse(cfg["sparse"])

    def test_equals_form_and_flags(self):
        cfg, bad = G.parse_args(["--seed=3", "--sparse", "--allow-revisit"])
        self.assertEqual(bad, [])
        self.assertEqual(cfg["seed"], 3)
        self.assertTrue(cfg["sparse"] and cfg["revisit"])

    def test_collects_every_defect_at_once(self):
        """한 번에 다 모아서 알려줘야 한다 (하나 고치고 또 돌리는 일이 없도록)."""
        cfg, bad = G.parse_args(["--seed", "3.5", "--nope"])
        self.assertEqual(len(bad), 2, bad)


@unittest.skipUnless(paths.XODR.exists(), "xodr 파일이 없어 건너뜀 (VTD 미설치)")
class TestPrecheck(unittest.TestCase):
    """F6 - 경로를 만들기 전에 걸러야 한다."""

    def test_missing_seed(self):
        code, o = run("--min-m", "500")
        self.assertEqual(code, 2)
        self.assertEqual(o["failure_code"], "F6")
        self.assertEqual(o["status"], "INVALID_INPUT")

    def test_all_defects_reported_together(self):
        code, o = run("--seed", "3.5", "--min-m", "900", "--max-m", "400", "--n", "0")
        self.assertEqual(code, 2)
        self.assertGreaterEqual(len(o["missing"]), 4, o["missing"])

    def test_unknown_start_road(self):
        code, o = run("--seed", "1", "--start-road", "99999")
        self.assertEqual(code, 2)
        self.assertIn("99999", " ".join(o["missing"]))


@unittest.skipUnless(paths.XODR.exists(), "xodr 파일이 없어 건너뜀 (VTD 미설치)")
class TestGenerate(unittest.TestCase):

    def test_same_seed_same_course(self):
        """난수를 안 쓰므로 두 번 돌리면 파일이 같아야 한다."""
        out = str(paths.DATA / "test_gen")
        code, a = run("--seed", "100", "--out", out)
        self.assertEqual(code, 0, a)
        first = Path(a["routes"][0]["file"]).read_text()
        code, b = run("--seed", "100", "--out", out)
        self.assertEqual(code, 0, b)
        self.assertEqual(first, Path(b["routes"][0]["file"]).read_text())
        Path(b["routes"][0]["file"]).unlink()

    def test_length_is_inside_the_range(self):
        """성공했다고 했으면 재현 경로 길이가 실제로 범위 안이어야 한다."""
        out = str(paths.DATA / "test_gen_len")
        code, o = run("--seed", "105", "--min-m", "800", "--max-m", "1400", "--out", out)
        self.assertEqual(code, 0, o)
        r = o["routes"][0]
        self.assertLessEqual(800.0, r["length_m"])
        self.assertLessEqual(r["length_m"], 1400.0)
        self.assertLessEqual(r["max_wp_offset_m"], G.WP_TOL_M)
        self.assertEqual(Path(r["file"]).read_text().splitlines()[0], "seq,x,y")
        for f in (r["file"], r["json"]):
            Path(f).unlink()

    def test_coords_come_from_the_node_table_verbatim(self):
        """좌표는 계산이 아니라 조회다 - CSV 문자열이 노드 테이블 문자열과 같아야 한다."""
        out = str(paths.DATA / "test_gen_node")
        code, o = run("--seed", "104", "--out", out)
        self.assertEqual(code, 0, o)
        r = o["routes"][0]
        side = json.loads(Path(r["json"]).read_text())

        from vtd_tools import map_block, xodr_graph
        net = xodr_graph.Net()
        _table, rows = map_block.nodes(net)
        by_id = {n["node_id"]: n for n in rows}

        csv_rows = [line.split(",") for line in
                    Path(r["file"]).read_text().splitlines()[1:]]
        self.assertEqual(len(csv_rows), len(side["route"]["waypoints"]))
        for (_seq, x, y), wp in zip(csv_rows, side["route"]["waypoints"]):
            node = by_id.get(wp["node_id"])
            self.assertIsNotNone(node, wp["node_id"])
            self.assertEqual((x, y), (node["x_s"], node["y_s"]))

        # road_sequence 의 인접 쌍이 실제로 인접 리스트에 있는가
        seq = side["route"]["road_sequence"]
        as_node = lambda t: (t[:-1], 1 if t[-1] == "+" else -1)
        for a, b in zip(seq, seq[1:]):
            self.assertIn(as_node(b), net.successors(as_node(a)), "%s -> %s" % (a, b))

        for f in (r["file"], r["json"]):
            Path(f).unlink()

    def test_selection_log_shows_the_formula(self):
        """[B] 선택 로그가 분기마다 후보와 계산식을 남겨야 재현 절차가 보인다."""
        out = str(paths.DATA / "test_gen_log")
        code, o = run("--seed", "104", "--out", out)
        self.assertEqual(code, 0, o)
        r = o["routes"][0]
        side = json.loads(Path(r["json"]).read_text())
        branches = [l for l in side["selection_log"] if "index=(seed" in l]
        self.assertGreater(len(branches), 1, side["selection_log"])
        self.assertTrue(all(c["ok"] for c in side["checks"]), side["checks"])
        self.assertEqual(len(side["checks"]), 5)
        for f in (r["file"], r["json"]):
            Path(f).unlink()

    def test_min_junctions_is_honoured(self):
        out = str(paths.DATA / "test_gen_j")
        code, o = run("--seed", "100", "--min-junctions", "6", "--out", out)
        self.assertEqual(code, 0, o)
        self.assertGreaterEqual(o["routes"][0]["junctions"], 6)
        for f in (o["routes"][0]["file"], o["routes"][0]["json"]):
            Path(f).unlink()

    def test_impossible_length_fails_without_writing(self):
        """조건을 못 맞추면 CSV 를 만들지 않고, 근거 있는 제안을 붙여야 한다."""
        out = str(paths.DATA / "test_gen_fail")
        code, o = run("--seed", "5", "--min-m", "20000", "--max-m", "21000", "--out", out)
        self.assertEqual(code, 1)
        self.assertEqual(o["status"], "FAILED")
        self.assertIn(o["failure_code"], ("F5", "F8"))
        self.assertGreater(len(o["suggestions"]), 0)
        self.assertGreater(o["explored"]["steps_attempted"], 0)
        self.assertFalse(list(paths.DATA.glob("test_gen_fail*")), "실패했는데 파일이 생겼다")


@unittest.skipUnless(paths.XODR.exists(), "xodr 파일이 없어 건너뜀 (VTD 미설치)")
class TestMapBlock(unittest.TestCase):
    """[고정 맵] 블록 - 잘라 뽑아도 node_id 가 전체 기준으로 같아야 한다."""

    def test_subset_keeps_global_node_ids(self):
        code, sub = run_text("--start", "30", "--hops", "2")
        self.assertEqual(code, 0)
        rows = [l for l in sub.splitlines() if l.startswith("N")]
        self.assertTrue(rows)
        first = rows[0].split(" | ")

        from vtd_tools import map_block, xodr_graph
        _t, allrows = map_block.nodes(xodr_graph.Net())
        by_id = {n["node_id"]: n for n in allrows}
        self.assertEqual(by_id[first[0]]["x_s"], first[6])
        self.assertEqual(by_id[first[0]]["y_s"], first[7])

    def test_three_blocks_present(self):
        code, sub = run_text("--start", "30", "--hops", "2")
        self.assertEqual(code, 0)
        for head in ("## 인접 리스트", "## 노드 테이블", "## road 길이"):
            self.assertIn(head, sub)


if __name__ == "__main__":
    unittest.main()
