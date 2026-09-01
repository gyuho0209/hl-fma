# 읽기 전용: 9910 에서 object 배열이 채워진 첫 프레임을 잡아 전 필드를 덤프한다.
import socket, struct, time
F = struct.Struct("<Iffffffff")
s = socket.create_connection(("127.0.0.1", 9910), timeout=5); s.settimeout(3)
buf=b""; t0=time.time(); best=None; nseen=0
while time.time()-t0 < 25:
    try: d = s.recv(65536)
    except socket.timeout: continue
    if not d: break
    buf += d
    while len(buf) >= 1109:
        p, buf = buf[:1109], buf[1109:]
        objs=[F.unpack_from(p, 24+i*36) for i in range(30)]
        live=[o for o in objs if o[0]!=0]
        if live:
            nseen += 1
            if best is None or len(live) > len(best[1]): best=(p, live)
s.close()
if not best:
    print("25초 동안 object 슬롯이 한 번도 안 채워졌다."); raise SystemExit
p, live = best
ex, ey = struct.unpack_from("<ff", p, 0)
print("object 가 잡힌 프레임 %d개 / 최대 %d대\n" % (nseen, len(live)))
print("Ego (%.2f, %.2f)\n" % (ex, ey))
print("%-4s %-6s %10s %10s %8s %9s %8s %8s %8s %8s %7s" %
      ("슬롯","id","x","y","z","heading","speed","length","width","height","거리"))
import math
for i in range(30):
    o = F.unpack_from(p, 24+i*36)
    if o[0]==0: continue
    oid,ox,oy,oz,oh,osp,ol,ow,oht = o
    print("%-4d %-6d %10.2f %10.2f %8.2f %9.4f %8.2f %8.3f %8.3f %8.3f %7.1f"
          % (i, oid, ox,oy,oz,oh,osp,ol,ow,oht, math.hypot(ox-ex,oy-ey)))
print("\n슬롯 raw hex:")
for i in range(30):
    if F.unpack_from(p, 24+i*36)[0]==0: continue
    print("  slot%02d off=%4d  %s" % (i, 24+i*36, p[24+i*36:24+i*36+36].hex(" ",4)))
