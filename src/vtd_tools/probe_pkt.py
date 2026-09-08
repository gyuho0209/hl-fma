#!/usr/bin/env python3
"""9910 패킷 크기와 슬롯 수를 '가정 없이' 실측한다.

1109 바이트 / 30 슬롯을 전제하지 않는다. 다른 PC 의 VTD 나 다른 버전에 붙였을 때
스펙이 같은지 확인하는 용도다.

    vtd probe_pkt                       # 12초 측정
    VTD_HOST=192.168.50.11 vtd probe_pkt   # 다른 서버에 대고

어떻게 재나
  Ego 를 살살 굴려 좌표가 변하게 한 뒤, 후보 간격마다 앞 8바이트를 float 2개로 읽어
    (1) 유한하고 (2) 지도 범위 안이고 (3) 프레임간 변화가 작고 (4) 시간에 따라 변하는가
  네 조건을 다 만족하는 가장 작은 간격이 패킷 크기다.
  (4) 가 있어야 0 으로 채워진 오브젝트 슬롯 영역이 우연히 통과하는 것을 막는다.

주의: 제어를 보내므로 차가 조금 움직인다. 주행 전에 쓰거나, 쓴 뒤 리로드할 것.
"""
import statistics
import struct
import sys
import time

from vtd_tools import config, net

DUR = float(sys.argv[1]) if len(sys.argv) > 1 else 12.0

s = net.connect_or_exit(config.TASK_PORT, name="측정",
                        hint="VTD가 Init/Start 된 상태여야 함")
raw = bytearray()
t0 = time.time()
while time.time() - t0 < DUR:
    s.sendall(struct.pack("<ffB", 0.02, 0.8, 0))       # 살살 굴려 좌표를 변하게
    d = s.recv(262144)
    if d:
        raw += d
    time.sleep(0.02)
elapsed = time.time() - t0
s.sendall(struct.pack("<ffB", 0.0, -3.5, 0))
s.close()

print("수신 %d 바이트 / %.2f 초 = 초당 %.0f 바이트\n" % (len(raw), elapsed, len(raw) / elapsed))


def score(stride):
    xs, ys, ok, prev = [], [], 0, None
    for off in range(0, len(raw) - stride, stride):
        x, y = struct.unpack_from("<ff", raw, off)
        if not (x == x and y == y and abs(x) < 20000 and abs(y) < 20000):
            return 0, 0.0
        if prev and (abs(x - prev[0]) > 5 or abs(y - prev[1]) > 5):
            return 0, 0.0
        prev = (x, y)
        xs.append(x)
        ys.append(y)
        ok += 1
    if ok < 30:
        return 0, 0.0
    return ok, statistics.pstdev(xs) + statistics.pstdev(ys)


hits = []
for stride in range(64, 8192):
    ok, move = score(stride)
    if ok and move > 0.05:
        hits.append((stride, ok, move))

if not hits:
    sys.exit("주기를 못 찾았습니다. 차가 안 움직였거나(Start 확인) 측정 시간이 짧습니다.")

base = hits[0][0]
print("조건을 만족한 간격: %s" % ", ".join(str(h[0]) for h in hits[:8]))
print("  -> 가장 작은 값이 패킷 크기다. 나머지는 그 정수배(패킷을 건너뛰며 봐도 맞는다).\n")

print("패킷 크기      = %d 바이트" % base)
print("초당 패킷 수   = %.1f (%.0f Hz)" % (len(raw) / elapsed / base, len(raw) / elapsed / base))
body = base - 24 - 5                                   # ego 24B, 신호등 5B 를 뺀 나머지
slots = body / 36.0
print("오브젝트 영역  = %d - 24(ego) - 5(신호등) = %d 바이트" % (base, body))
print("슬롯 수        = %d / 36 = %s"
      % (body, ("%d 개 (정수)" % slots) if abs(slots - round(slots)) < 1e-9
         else "%.3f  ** 정수가 아니다 - 필드 구성이 다르다 **" % slots))

if base != 1109:
    print("\n!! 이 저장소의 코드는 1109 바이트 / 30 슬롯 전제로 쓰여 있다.")
    print("!! drive_ego_route.py 의 PACKET / OBJ_COUNT 계열 상수를 다시 봐야 한다.")
