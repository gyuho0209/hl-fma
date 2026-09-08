#!/usr/bin/env python3
"""재연결 로직을 로컬(127.0.0.1)에서 시험한다. VTD 없이 돌아간다.

    python3 -m unittest discover -s tests -v
"""
import csv
import os
import socket
import subprocess
import sys
import threading
import tempfile
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "tests"))

import fake_vtd                                   # noqa: E402
from vtd_tools import net                         # noqa: E402

# 가짜 서버는 항상 루프백에 뜬다. host 를 안 주면 net.Client 가 config.HOST 로
# 채우는데, 대회 준비 중에는 그게 VTD PC 주소(192.168.50.11)라 있지도 않은 곳으로
# 붙으러 가서 connect_timeout 을 다 쓰고 깨진다. 여기서 못박는다.
FAST = dict(host="127.0.0.1", retry_delay=0.05, attempts=100, connect_timeout=1.0,
            recv_timeout=0.3, log=False)


def free_port():
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    p = s.getsockname()[1]
    s.close()
    return p


def pump(conn, seconds, sink=None):
    """seconds 동안 계속 읽는다. 받은 바이트 수를 돌려준다."""
    end = time.time() + seconds
    got = 0
    while time.time() < end:
        d = conn.recv(65536)
        if d:
            got += len(d)
            if sink is not None:
                sink.append(d)
    return got


class TestConfig(unittest.TestCase):
    def test_default_host_is_loopback(self):
        """config.toml 도 환경변수도 없을 때의 기본값이 루프백이어야 한다.

        config.HOST 를 그냥 보면 안 된다. 그건 toml 까지 반영한 최종값이라,
        이 PC 의 config.toml 이 VTD PC 를 가리키는 동안 늘 깨진다.
        """
        env = {**os.environ, "PYTHONPATH": str(ROOT / "src"),
               "VTD_CONFIG": str(Path(tempfile.gettempdir()) / "vtd_no_such_config.toml")}
        env.pop("VTD_HOST", None)
        r = subprocess.run([sys.executable, "-c",
                            "from vtd_tools import config; print(config.HOST)"],
                           capture_output=True, text=True, env=env)
        self.assertEqual(r.stdout.strip(), "127.0.0.1", r.stderr)

    def test_env_overrides_config(self):
        env = {**os.environ, "PYTHONPATH": str(ROOT / "src"),
               "VTD_HOST": "10.1.2.3", "VTD_TASK_PORT": "12345"}
        r = subprocess.run([sys.executable, "-c",
                            "from vtd_tools import config;"
                            "print(config.HOST, config.TASK_PORT)"],
                           capture_output=True, text=True, env=env)
        self.assertEqual(r.stdout.strip(), "10.1.2.3 12345", r.stderr)

    def test_toml_overrides_default(self):
        with tempfile.NamedTemporaryFile("w", suffix=".toml", delete=False) as f:
            f.write('[net]\nhost = "10.9.9.9"\nrdb_port = 1234\n')
            cfg = f.name
        try:
            env = {**os.environ, "PYTHONPATH": str(ROOT / "src"), "VTD_CONFIG": cfg}
            env.pop("VTD_HOST", None)
            r = subprocess.run([sys.executable, "-c",
                                "from vtd_tools import config;"
                                "print(config.HOST, config.RDB_PORT)"],
                               capture_output=True, text=True, env=env)
            self.assertEqual(r.stdout.strip(), "10.9.9.9 1234", r.stderr)
        finally:
            os.unlink(cfg)

    def test_shell_and_python_agree(self):
        """scripts/_env.sh 가 파이썬과 같은 값을 본다."""
        r = subprocess.run(["bash", "-c",
                            '. "%s/scripts/_env.sh" && echo "$VTD_HOST $VTD_RDB_PORT"' % ROOT],
                           capture_output=True, text=True,
                           env={**os.environ, "VTD_HOST": "10.4.4.4", "VTD_RDB_PORT": "4711"})
        self.assertEqual(r.stdout.strip(), "10.4.4.4 4711", r.stderr)


class TestClient(unittest.TestCase):
    def test_gives_up_when_nothing_listens(self):
        t0 = time.time()
        with self.assertRaises(net.ConnectionLost):
            net.Client(free_port(), host="127.0.0.1", attempts=3, retry_delay=0.05,
                       connect_timeout=0.5, log=False).connect()
        self.assertLess(time.time() - t0, 5.0)

    def test_retries_until_server_appears(self):
        """서버가 늦게 떠도 붙는다 (VTD를 나중에 켜는 경우)."""
        port = free_port()                      # 아직 아무도 안 듣고 있다
        made = {}

        def late_start():
            made["srv"] = fake_vtd.TaskServer(port)
            made["srv"].start()

        timer = threading.Timer(0.5, late_start)
        timer.start()
        self.addCleanup(timer.cancel)
        t0 = time.time()
        conn = net.Client(port, **FAST).connect()
        waited = time.time() - t0
        self.addCleanup(conn.close)
        self.addCleanup(lambda: made["srv"].stop() if "srv" in made else None)
        self.assertGreater(waited, 0.4, "기다리지 않고 바로 붙었다 (재시도를 안 한 것)")
        self.assertGreater(pump(conn, 0.5), 0, "붙은 뒤 데이터가 안 온다")

    def test_reconnects_when_server_drops(self):
        srv = fake_vtd.TaskServer(drop_after=0.3, drops=1)
        srv.start()
        self.addCleanup(srv.stop)
        fired = []
        conn = net.Client(srv.port, on_reconnect=lambda: fired.append(1), **FAST).connect()
        self.addCleanup(conn.close)
        before = pump(conn, 0.25)
        pump(conn, 1.0)                       # 이 사이에 서버가 끊는다
        after = pump(conn, 0.5)               # 재연결 뒤에도 계속 받아야 한다
        self.assertEqual(srv.drops_done, 1)
        self.assertEqual(conn.reconnects, 1, "재연결이 일어나지 않았다")
        self.assertEqual(len(fired), 1, "on_reconnect 콜백이 안 불렸다")
        self.assertGreater(before, 0)
        self.assertGreater(after, 0, "재연결 뒤에 데이터가 안 온다")
        self.assertGreaterEqual(srv.connections, 2)

    def test_reconnects_across_port_outage(self):
        """포트가 잠시 완전히 닫혀도(리로드 중) 기다렸다 다시 붙는다."""
        srv = fake_vtd.TaskServer(drop_after=0.3, drops=1, outage=0.8)
        srv.start()
        self.addCleanup(srv.stop)
        conn = net.Client(srv.port, **FAST).connect()
        self.addCleanup(conn.close)
        pump(conn, 2.2)
        self.assertEqual(conn.reconnects, 1)
        self.assertGreater(pump(conn, 0.4), 0, "포트 복구 뒤에 데이터가 안 온다")

    def test_sendall_reconnects_and_reports(self):
        srv = fake_vtd.TaskServer(drop_after=0.3, drops=1)
        srv.start()
        self.addCleanup(srv.stop)
        conn = net.Client(srv.port, **FAST).connect()
        self.addCleanup(conn.close)
        ok = fails = 0
        end = time.time() + 1.5
        while time.time() < end:
            if conn.sendall(b"\x00" * 9):
                ok += 1
            else:
                fails += 1
            time.sleep(0.01)
        self.assertGreaterEqual(conn.reconnects, 1)
        self.assertGreater(ok, 0)
        self.assertGreater(srv.recv_bytes, 0, "서버가 제어 패킷을 못 받았다")


class TestToolsEndToEnd(unittest.TestCase):
    """실제 도구를 가짜 서버에 붙여 돌린다."""

    def _run(self, args, port_env, port, timeout=60):
        env = {**os.environ,
               "PYTHONPATH": str(ROOT / "src"),
               "VTD_HOST": "127.0.0.1",
               port_env: str(port),
               "VTD_RECONNECT_DELAY": "0.1",
               "VTD_RECONNECT_ATTEMPTS": "100"}
        return subprocess.run([sys.executable, "-m", "vtd_tools"] + args,
                              capture_output=True, text=True, timeout=timeout, env=env)

    def test_drive_ego_survives_a_drop(self):
        srv = fake_vtd.TaskServer(drop_after=1.0, drops=1)
        srv.start()
        self.addCleanup(srv.stop)
        r = self._run(["drive_ego", "0.05", "1.5", "3", "0"], "VTD_TASK_PORT", srv.port)
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(srv.drops_done, 1)
        self.assertGreaterEqual(srv.connections, 2, "재접속하지 않았다")
        self.assertIn("재연결", r.stdout + r.stderr)
        self.assertIsNotNone(srv.last_ctrl, "제어 패킷이 서버에 안 왔다")
        st, ac, sg = srv.last_ctrl
        self.assertAlmostEqual(st, 0.05, places=5)
        self.assertAlmostEqual(ac, 1.5, places=5)
        self.assertIn("수신", r.stdout)

    def test_record_route_survives_a_drop(self):
        srv = fake_vtd.RdbServer(drop_after=1.0, drops=1, player="New Player")
        srv.start()
        self.addCleanup(srv.stop)
        with tempfile.TemporaryDirectory() as d:
            out = os.path.join(d, "rec.csv")
            r = self._run(["record_route", "New Player", out, "3", "1.0"],
                          "VTD_RDB_PORT", srv.port)
            self.assertEqual(r.returncode, 0, r.stderr)
            self.assertGreaterEqual(srv.connections, 2, "재접속하지 않았다")
            lines = Path(out).read_text().strip().split("\n")
        self.assertEqual(lines[0], "simTime,x,y,z,heading,speed,traveled")
        self.assertGreater(len(lines) - 1, 5, "기록된 점이 너무 적다")


if __name__ == "__main__":
    unittest.main()


class TestDriveEgoRouteReconnect(unittest.TestCase):
    """제어 루프(drive_ego_route)가 주행 중 끊겨도 이어서 달리는지."""

    def _drive_with_outage(self, n_points, *, outage, drop_after, speed=12.0, timeout=150):
        """path_alt 를 n_points 만큼 잘라 달리다 outage 초 동안 끊는다. (stdout, srv) 반환."""
        with open(ROOT / "data" / "path_alt.csv") as f:
            rows = list(csv.DictReader(f))[:n_points]
        route = [(float(r["x"]), float(r["y"]), float(r["traveled"])) for r in rows]
        srv = fake_vtd.TaskServer(0, route=route, speed=speed,
                                  drop_after=drop_after, drops=1, outage=outage,
                                  continuous=True)
        srv.start()
        self.addCleanup(srv.stop)

        with tempfile.TemporaryDirectory() as d:
            short = Path(d) / "short.csv"
            with open(short, "w", newline="") as f:
                w = csv.DictWriter(f, fieldnames=rows[0].keys())
                w.writeheader(); w.writerows(rows)
            env = {**os.environ, "PYTHONPATH": str(ROOT / "src"), "PYTHONUNBUFFERED": "1",
                   "VTD_HOST": "127.0.0.1", "VTD_TASK_PORT": str(srv.port),
                   "VTD_RECONNECT_DELAY": "0.2", "VTD_RECONNECT_ATTEMPTS": "200"}
            p = subprocess.Popen([sys.executable, "-m", "vtd_tools", "drive_ego_route",
                                  str(short), str(speed)],
                                 stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                 text=True, env=env, cwd=d)
            try:
                out, _ = p.communicate(timeout=timeout)
            except subprocess.TimeoutExpired:
                p.kill(); out, _ = p.communicate()
        return out, srv

    def _assert_drove_on(self, out):
        """재연결 뒤에도 주행 로그가 이어지는지."""
        after = out.split("재연결 -", 1)[1]
        self.assertGreater(len([l for l in after.splitlines() if "횡오차" in l]), 3,
                           "재연결 뒤 주행이 이어지지 않았다\n" + after[:1000])

    def test_keeps_driving_across_an_outage(self):
        out, srv = self._drive_with_outage(150, outage=1.2, drop_after=4.0)
        self.assertEqual(srv.drops_done, 1, out[-2000:])
        self.assertGreaterEqual(srv.connections, 2, "재접속하지 않았다\n" + out[-2000:])
        self.assertIn("재연결 -", out, out[-2000:])
        self.assertNotIn("이탈", out, "재연결 뒤 경로를 놓쳤다\n" + out[-2000:])
        self.assertNotIn("데이터 수신 끊김", out, out[-2000:])
        self._assert_drove_on(out)

    def test_keeps_driving_across_a_long_outage(self):
        """단절이 길면 차가 인덱스 전진 창보다 멀리 나간다.

        주행 루프는 한 프레임에 인덱스를 80점까지만 앞으로 민다. 재연결에서 인덱스를
        다시 잡지 않으면, 끊긴 동안 (80점 + OFFTRACK 25 m) 넘게 나간 차는 창 안에서
        제 위치를 못 찾아 허위 '경로 이탈' 로 끝난다.
        12 m/s * 11초 = 132 m 로 그 한계를 넘긴다.
        """
        out, srv = self._drive_with_outage(350, outage=11.0, drop_after=5.0)
        self.assertEqual(srv.drops_done, 1, out[-2000:])
        self.assertNotIn("이탈", out, "긴 단절 뒤 경로를 놓쳤다\n" + out[-2000:])
        self._assert_drove_on(out)
