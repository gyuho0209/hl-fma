# 커브에서 실제로 도는 저속(목표 3 m/s)을 유지하며 고정 조향의 선회반경을 잰다.
import socket, struct, math, sys, time
def circle_fit(P):
    n=len(P); sx=sy=sxx=syy=sxy=sxxx=syyy=sxyy=sxxy=0.0
    for x,y in P:
        sx+=x; sy+=y; sxx+=x*x; syy+=y*y; sxy+=x*y
        sxxx+=x**3; syyy+=y**3; sxyy+=x*y*y; sxxy+=x*x*y
    C=n*sxx-sx*sx; D=n*sxy-sx*sy; E=n*sxxx+n*sxyy-(sxx+syy)*sx
    G=n*syy-sy*sy; H=n*sxxy+n*syyy-(sxx+syy)*sy
    den=2*(C*G-D*D)
    if abs(den)<1e-12: return float('inf'), 0
    a=(E*G-D*H)/den; b=(C*H-D*E)/den
    rs=[math.hypot(x-a,y-b) for x,y in P]
    R=sum(rs)/len(rs)
    return R, max(abs(r-R) for r in rs)      # 반경, 맞춤 잔차

def run(steer, target=3.0, dur=22.0):
    s=socket.create_connection(("127.0.0.1",9910),timeout=5); s.settimeout(2)
    buf=b""; P=[]; v=0.0; prev=None; t0=time.time(); last=0.0; vs=[]
    while time.time()-t0 < dur:
        try: d=s.recv(65536)
        except socket.timeout: d=b""
        buf+=d
        while len(buf)>=1109:
            p,buf=buf[:1109],buf[1109:]
            if len(buf)<1109:
                x,y=struct.unpack_from("<ff",p,0); now=time.time()
                if prev and now-prev[2]>0.02:
                    v=0.7*v+0.3*(math.hypot(x-prev[0],y-prev[1])/(now-prev[2]))
                prev=(x,y,now)
                if now-t0>8.0 and now-last>0.15:      # 과도구간 8초 버림
                    last=now; P.append((x,y)); vs.append(v)
        s.sendall(struct.pack("<ffB", steer, max(-3.0,min(2.0, 1.2*(target-v))), 0))
        time.sleep(0.02)
    s.sendall(struct.pack("<ffB",0.0,-3.5,0)); s.close()
    return P, (sum(vs)/len(vs) if vs else 0)

L=2.95
print("%8s %10s %11s %8s %9s %10s" % ("조향","자전거모델","실측반경","잔차","평균속도","횡가속도"))
for st in (float(a) for a in sys.argv[1:]):
    P,vv=run(st)
    R,res=circle_fit(P) if len(P)>15 else (float('inf'),0)
    print("%8.3f %10.2f %11s %8.2f %9.2f %10.2f" % (st, L/math.tan(st),
        ("%.2f"%R) if R<1e4 else "직진", res, vv, (vv*vv/R) if R<1e4 else 0))
    time.sleep(1)
