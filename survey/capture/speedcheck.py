# 읽기 전용: object 의 speed 필드가 스칼라인지 X성분인지, 위치 미분과 비교해 판정한다.
import socket, struct, time, math
F = struct.Struct("<Iffffffff")
s = socket.create_connection(("127.0.0.1", 9910), timeout=5); s.settimeout(3)
buf=b""; prev={}; rows=[]
t0=time.time()
while time.time()-t0 < 20:
    try: d=s.recv(65536)
    except socket.timeout: continue
    if not d: break
    buf += d
    while len(buf) >= 1109:
        p, buf = buf[:1109], buf[1109:]
        if len(buf) >= 1109: continue          # 최신 프레임만
        now = time.time()
        for i in range(30):
            oid,ox,oy,oz,oh,osp,ol,ow,oh2 = F.unpack_from(p, 24+i*36)
            if oid == 0 or ow < 1.2: continue   # 차량만
            if oid in prev:
                px,py,pt = prev[oid]
                dt = now - pt
                if 0.15 < dt < 1.0:
                    dx, dy = ox-px, oy-py
                    rows.append((oid, osp, math.hypot(dx,dy)/dt, dx/dt, dy/dt, oh))
                    prev[oid] = (ox,oy,now)
            else:
                prev[oid] = (ox,oy,now)
s.close()
if not rows:
    print("차량 표본 없음 (80m 안에 차량이 없었다)"); raise SystemExit
print("표본 %d개\n" % len(rows))
print("%-5s %9s %11s %11s %11s %9s" % ("id","보고speed","|Δ위치|/Δt","Δx/Δt","Δy/Δt","heading"))
for r in rows[:14]:
    print("%-5d %9.3f %11.3f %11.3f %11.3f %9.4f" % r)
import statistics as st
e_mag = st.median(abs(r[1]-r[2]) for r in rows)
e_x   = st.median(abs(r[1]-r[3]) for r in rows)
e_y   = st.median(abs(r[1]-r[4]) for r in rows)
print("\n보고값과의 중앙값 오차:  |Δ위치|/Δt = %.3f   Δx/Δt = %.3f   Δy/Δt = %.3f" % (e_mag, e_x, e_y))
best = min((e_mag,"스칼라 속도"), (e_x,"X 성분"), (e_y,"Y 성분"))
print("=> %s (오차 %.3f m/s)" % (best[1], best[0]))
