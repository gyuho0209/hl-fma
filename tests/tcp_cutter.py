#!/usr/bin/env python3
"""실제 VTD 앞에 끼워 넣어 연결만 끊어 보는 TCP 중계기.

VTD는 그대로 두고(리로드도 안 하고) 참가자 연결만 잘라서 재연결을 시험한다.
포트가 config 로 빠져 있으니 도구는 중계기 쪽을 보게만 하면 된다.

    python3 tests/tcp_cutter.py --listen 19910 --to 9910 --cut-after 10 --cuts 1 &
    VTD_TASK_PORT=19910 ./bin/vtd drive_ego_route path_alt.csv 12
"""
import socket
import sys
import threading
import time

HOST = "127.0.0.1"


class Cutter(threading.Thread):
    def __init__(self, listen_port, to_port, *, host=HOST, cut_after=None, cuts=0):
        super().__init__(daemon=True)
        self.to_port = to_port
        self.host = host
        self.cut_after = cut_after
        self.cuts_left = cuts
        self.cuts_done = 0
        self.sessions = 0
        self.bytes_down = 0          # VTD -> 도구
        self.bytes_up = 0            # 도구 -> VTD
        self.stopped = threading.Event()
        self._listen = socket.socket()
        self._listen.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._listen.bind((HOST, listen_port))
        self._listen.listen(2)
        self._listen.settimeout(0.2)
        self.port = self._listen.getsockname()[1]

    def run(self):
        while not self.stopped.is_set():
            try:
                down, _ = self._listen.accept()
            except socket.timeout:
                continue
            except OSError:
                return
            self.sessions += 1
            threading.Thread(target=self._session, args=(down,), daemon=True).start()

    def _session(self, down):
        try:
            up = socket.create_connection((self.host, self.to_port), timeout=5)
        except OSError as e:
            print("상류(%s:%d) 접속 실패: %s" % (self.host, self.to_port, e), flush=True)
            down.close()
            return
        stop = threading.Event()

        def pump(a, b, which):
            a.settimeout(0.2)
            while not stop.is_set() and not self.stopped.is_set():
                try:
                    d = a.recv(65536)
                except socket.timeout:
                    continue
                except OSError:
                    break
                if not d:
                    break
                try:
                    b.sendall(d)
                except OSError:
                    break
                if which == "down":
                    self.bytes_down += len(d)
                else:
                    self.bytes_up += len(d)
            stop.set()

        threading.Thread(target=pump, args=(up, down, "down"), daemon=True).start()
        threading.Thread(target=pump, args=(down, up, "up"), daemon=True).start()

        t0 = time.time()
        while not stop.is_set() and not self.stopped.is_set():
            if (self.cut_after is not None and self.cuts_left > 0
                    and time.time() - t0 >= self.cut_after):
                self.cuts_left -= 1
                self.cuts_done += 1
                print(">>> 연결을 끊는다 (%d회째)" % self.cuts_done, flush=True)
                break
            time.sleep(0.05)
        stop.set()
        for s in (up, down):
            try:
                s.close()
            except OSError:
                pass

    def stop(self):
        self.stopped.set()
        try:
            self._listen.close()
        except OSError:
            pass


def _cli():
    def opt(name, cast, default):
        return cast(sys.argv[sys.argv.index(name) + 1]) if name in sys.argv else default
    c = Cutter(opt("--listen", int, 0), opt("--to", int, 9910),
               cut_after=opt("--cut-after", float, None), cuts=opt("--cuts", int, 1))
    c.start()
    print("중계기: 127.0.0.1:%d -> 127.0.0.1:%d" % (c.port, c.to_port), flush=True)
    try:
        while True:
            time.sleep(2)
            print("  세션 %d, 끊음 %d, 아래로 %d B, 위로 %d B"
                  % (c.sessions, c.cuts_done, c.bytes_down, c.bytes_up), flush=True)
    except KeyboardInterrupt:
        c.stop()


if __name__ == "__main__":
    _cli()
