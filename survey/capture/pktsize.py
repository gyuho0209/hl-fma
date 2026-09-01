"""패킷 크기를 '가정 없이' 실측한다.
방법 A: 바이트율 / 프레임율
방법 B: 스트라이드 주사 - 후보 간격마다 앞 8바이트를 float 2개로 읽어
        (1) 유한하고 (2) 지도 범위 안이고 (3) 프레임간 변화가 작고 (4) 시간에 따라 변하는가
        네 조건을 다 만족하는 간격이 진짜 패킷 크기다. (4)가 있어야 0으로 채워진
        오브젝트 슬롯 영역이 우연히 통과하는 것을 막는다.
"""
import socket, struct, time, statistics, sys

DUR = float(sys.argv[1]) if len(sys.argv) > 1 else 12.0
s = socket.create_connection(("127.0.0.1", 9910), timeout=5); s.settimeout(2)
raw = bytearray(); t0 = time.time(); n_recv = 0
while time.time() - t0 < DUR:
    s.sendall(struct.pack("<ffB", 0.02, 0.8, 0))      # 살살 굴려서 좌표가 변하게
    try:
        d = s.recv(262144)
    except socket.timeout:
        continue
    if not d: break
    raw += d; n_recv += 1
    time.sleep(0.02)
el = time.time() - t0
s.sendall(struct.pack("<ffB", 0.0, -3.5, 0)); s.close()

print("수신 %d 바이트 / %.2f 초 / recv 호출 %d회" % (len(raw), el, n_recv))
print("초당 %.0f 바이트" % (len(raw)/el))
for hz in (50, 60, 100):
    print("   %d Hz 가정 -> 패킷 %.1f B" % (hz, len(raw)/el/hz))

def score(S):
    xs, ys, ok = [], [], 0
    prev = None
    for off in range(0, len(raw) - S, S):
        try: x, y = struct.unpack_from("<ff", raw, off)
        except Exception: break
        if not (abs(x) < 20000 and abs(y) < 20000 and x == x and y == y): return 0, 0
        if prev and (abs(x-prev[0]) > 5 or abs(y-prev[1]) > 5): return 0, 0
        prev = (x, y); xs.append(x); ys.append(y); ok += 1
    if ok < 30: return 0, 0
    move = statistics.pstdev(xs) + statistics.pstdev(ys)
    return ok, move

print("\n스트라이드 주사 (조건 4개 모두 통과 + 좌표가 실제로 변하는 것):")
cands = []
for S in range(64, 8192):
    ok, move = score(S)
    if ok and move > 0.05:
        cands.append((S, ok, move))
for S, ok, move in cands[:12]:
    slots = (S - 29) / 36.0
    print("   간격 %5d B  블록 %4d개  좌표변화 %6.2f   -> (S-29)/36 = %s"
          % (S, ok, move, ("%.0f 슬롯 (정수)" % slots) if abs(slots-round(slots)) < 1e-9 else "%.2f (정수 아님)" % slots))
if not cands:
    print("   후보 없음")
