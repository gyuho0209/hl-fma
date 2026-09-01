# 정지 상태에서 슬롯을 캡처해 '어디까지 보이는가'를 잰다. 제어는 보내지 않는다.
import socket, struct, math, csv, time
F=struct.Struct("<Iffffffff")
man={}
for r in csv.DictReader(open("/tmp/claude-1000/-home-auto-vtd-ws-claude/14f2a977-b44c-4cf4-a50b-7b422fc3c919/scratchpad/ruler_manifest.csv")):
    man[(round(float(r["x"]),1), round(float(r["y"]),1))] = (r["name"], float(r["station"]), float(r["radial_from_start"]))
s=socket.create_connection(("127.0.0.1",9910),timeout=5); s.settimeout(3)
buf=b""; best=None; t0=time.time()
while time.time()-t0<20:
    try: d=s.recv(262144)
    except socket.timeout: continue
    if not d: break
    buf+=d
    while len(buf)>=1109:
        p,buf=buf[:1109],buf[1109:]
        live=[F.unpack_from(p,24+i*36) for i in range(30)]
        n=sum(1 for o in live if o[0]!=0)
        if best is None or n>best[0]: best=(n,p)
s.close()
n,p=best; ex,ey=struct.unpack_from("<ff",p,0)
print("Ego (%.2f, %.2f)   유효 슬롯 %d / 30\n" % (ex,ey,n))
print("%5s %5s %10s %10s %8s %8s  %s" % ("슬롯","id","x","y","거리","z","명세서 대조"))
prev=-1; ok=True
for i in range(30):
    oid,ox,oy,oz,oh,osp,ol,ow,oht = F.unpack_from(p,24+i*36)
    if oid==0: continue
    d=math.hypot(ox-ex,oy-ey)
    key=(round(ox,1),round(oy,1))
    lbl=man.get(key)
    if lbl is None:
        # 근사 매칭
        cand=[(math.hypot(ox-k[0],oy-k[1]),v) for k,v in man.items()]
        cd,cv=min(cand)
        lbl=cv if cd<1.5 else None
    if d<prev-0.01: ok=False
    prev=d
    print("%5d %5d %10.2f %10.2f %8.1f %8.2f  %s" % (i,oid,ox,oy,d,oz,
        ("%s station=%.0f 예상거리 %.1f" % lbl) if lbl else "(라바콘 아님 - Lead Vehicle 등)"))
print("\n슬롯이 거리 오름차순인가: %s" % ("예" if ok else "**아니오**"))
seen=[v for k,v in man.items()]
