#!/usr/bin/env python3
"""9910 참가자 패킷의 신호등 필드(offset 1104 uint32, 1108 uint8)를 ego 좌표와 함께 기록."""
import struct, sys, time

from vtd_tools import config, net

DUR = float(sys.argv[1]) if len(sys.argv) > 1 else 60.0
buf = b""; t0 = time.time(); last = None

def _on_reconnect():
    global buf
    buf = b""                                # 반쯤 읽은 패킷은 버린다

s = net.connect_or_exit(config.TASK_PORT, name="참가자", on_reconnect=_on_reconnect,
                        hint="VTD가 Init/Start 된 상태여야 함")
print("%-8s %-9s %-9s %-12s %-6s" % ("wall", "ego_x", "ego_y", "u32@1104", "u8@1108"))
while time.time() - t0 < DUR:
    d = s.recv(65536)
    if d is None: continue               # 데이터 없음 또는 방금 재연결
    buf += d
    while len(buf) >= 1109:
        pkt, buf = buf[:1109], buf[1109:]
        x, y = struct.unpack_from("<ff", pkt, 0)
        u32, = struct.unpack_from("<I", pkt, 1104)
        u8,  = struct.unpack_from("<B", pkt, 1108)
        cur = (u32, u8)
        if cur != last:                      # 값이 바뀔 때만 출력
            last = cur
            print("%8.1f %9.2f %9.2f %12d %6d" % (time.time()-t0, x, y, u32, u8))
s.close()
