# 고정 조향을 주고 실제 선회반경을 재서, VTD 가 어디까지 받아주는지 본다.
import socket, struct, math, sys, time
sys.path.insert(0, "/home/auto/vtd_ws_claude/src")

def circle_fit(P):                       # 대수적 원 맞춤
    n=len(P); sx=sy=sxx=syy=sxy=sxxx=syyy=sxyy=sxxy=0.0
    for x,y in P:
        sx+=x; sy+=y; sxx+=x*x; syy+=y*y; sxy+=x*y
        sxxx+=x*x*x; syyy+=y*y*y; sxyy+=x*y*y; sxxy+=x*x*y
    C=n*sxx-sx*sx; D=n*sxy-sx*sy; E=n*sxxx+n*sxyy-(sxx+syy)*sx
    G=n*syy-sy*sy; H=n*sxxy+n*syyy-(sxx+syy)*sy
    den=2*(C*G-D*D)
    if abs(den)<1e-12: return float('inf')
    a=(E*G-D*H)/den; b=(C*H-D*E)/den
    return math.hypot(P[0][0]-a, P[0][1]-b)

def run(steer, accel=1.0, dur=14.0):
    s=socket.create_connection(("127.0.0.1",9910),timeout=5); s.settimeout(2)
    pkt=struct.pack("<ffB", steer, accel, 0)
    buf=b""; P=[]; t0=time.time(); last=0.0
    while time.time()-t0 < dur:
        s.sendall(pkt)
        try: d=s.recv(65536)
        except socket.timeout: d=b""
        buf+=d
        while len(buf)>=1109:
            p,buf=buf[:1109],buf[1109:]
            if len(buf)<1109:
                x,y=struct.unpack_from("<ff",p,0)
                if time.time()-t0>5.0 and time.time()-last>0.15:   # 과도구간 5초 버림
                    last=time.time(); P.append((x,y))
        time.sleep(0.02)
    s.sendall(struct.pack("<ffB",0.0,-3.5,0)); s.close()
    return P

L=2.95
print("%8s %10s %12s %12s" % ("보낸 조향","이론 반경","실측 반경","해당 조향각"))
for st in (float(a) for a in sys.argv[1:]):
    P=run(st)
    R=circle_fit(P) if len(P)>12 else float('inf')
    eff=math.atan(L/R) if R<1e5 else 0.0
    print("%8.3f %10.2f %12s %12.3f" % (st, L/math.tan(st) if st>0 else 0,
          ("%.2f"%R) if R<1e5 else "직진", eff))
    time.sleep(1)
