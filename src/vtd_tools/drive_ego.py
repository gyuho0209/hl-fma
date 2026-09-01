#!/usr/bin/env python3
"""
VTD 00_HL_VTD 참가자 인터페이스 테스트 클라이언트.

Ego(아이오닉6)를 TCP 9910으로 직접 조종한다.
프로토콜 (headerless, little-endian):
    서버 -> 클라 : 1109 B  DataPacket.  선두 24B = ego float x, y, z, h, p, r (관성좌표)
    클라 -> 서버 :    9 B  CtrlPacket.  float steeringTgt[rad], float accelTgt[m/s^2], uint8 turnSignal(0=off,1=좌,2=우)

사용법:
    vtd drive_ego                 # 가속 1.5 m/s^2, 조향 0, 20초
    vtd drive_ego 0.05 2.0 30     # 조향 0.05rad, 가속 2.0, 30초
    vtd drive_ego 0 -3.0 5        # 감속(브레이크)
"""
import struct, threading, time, sys

from vtd_tools import config, net

steering = float(sys.argv[1]) if len(sys.argv) > 1 else 0.0
accel    = float(sys.argv[2]) if len(sys.argv) > 2 else 1.5
dur      = float(sys.argv[3]) if len(sys.argv) > 3 else 20.0
signal   = int(sys.argv[4])   if len(sys.argv) > 4 else 0

state = {"x": 0.0, "y": 0.0, "n": 0, "stop": False, "resync": False}

def _on_reconnect():
    state["resync"] = True          # 재연결하면 반쯤 읽은 패킷은 버려야 한다

s = net.connect_or_exit(config.TASK_PORT, name="참가자", recv_timeout=1.0,
                        on_reconnect=_on_reconnect,
                        hint="VTD가 켜져 있고 Init/Start 된 상태여야 함")

def reader():
    buf = b""
    while not state["stop"]:
        d = s.recv(65536)
        if state["resync"]:                     # 송신 쪽 스레드가 재연결했다
            state["resync"], buf, d = False, b"", None   # 패킷 경계가 깨졌으니 버린다
        if d is None:                           # 데이터 없음 또는 방금 재연결
            continue
        buf += d
        while len(buf) >= 1109:                 # DataPacket 한 개
            pkt, buf = buf[:1109], buf[1109:]
            state["x"], state["y"] = struct.unpack_from("<ff", pkt, 0)
            state["n"] += 1

threading.Thread(target=reader, daemon=True).start()

pkt = struct.pack("<ffB", steering, accel, signal)
print("전송: steering=%.4f rad, accel=%.3f m/s^2, turnSignal=%d, %.0f초" % (steering, accel, signal, dur))
end = time.time() + dur
last = 0.0
while time.time() < end:
    s.sendall(pkt)                              # 50 Hz로 계속 보내야 유지된다
    if time.time() - last > 1.0:
        last = time.time()
        print("  ego x=%9.2f  y=%9.2f  (수신 %d패킷%s)"
              % (state["x"], state["y"], state["n"],
                 ", 재연결 %d회" % s.reconnects if s.reconnects else ""))
    time.sleep(0.02)

state["stop"] = True
s.close()
print("종료. (연결이 끊기면 accel/steering은 0으로 복귀한다)")
