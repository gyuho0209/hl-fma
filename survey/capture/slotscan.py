"""패킷 안에서 '0이 아닌 바이트 구간'이 어디에 있는지만 본다.
36바이트 격자를 전제하지 않고, 비영 구간의 시작/끝을 그대로 보고한다."""
import socket, struct, time
s = socket.create_connection(("127.0.0.1", 9910), timeout=5); s.settimeout(3)
buf=b""; best=None; t0=time.time()
while time.time()-t0 < 20:
    try: d=s.recv(262144)
    except socket.timeout: continue
    if not d: break
    buf += d
    while len(buf) >= 1109:
        p,buf = buf[:1109], buf[1109:]
        nz = sum(1 for b in p[24:1104] if b)
        if best is None or nz > best[0]: best=(nz,p)
s.close()
if not best: print("패킷 없음"); raise SystemExit
nz,p = best
print("패킷 길이 1109, 오브젝트 영역(24~1103) 비영 바이트 %d개\n" % nz)
runs=[]; st=None
for i in range(24,1104):
    if p[i] and st is None: st=i
    elif not p[i] and st is not None:
        runs.append((st,i)); st=None
if st is not None: runs.append((st,1104))
merged=[]
for a,b in runs:
    if merged and a-merged[-1][1] <= 8: merged[-1]=(merged[-1][0],b)
    else: merged.append((a,b))
print("%8s %8s %8s   %s" % ("시작","끝","길이","36바이트 격자와 맞는가"))
for a,b in merged:
    k=(a-24)/36.0
    print("%8d %8d %8d   시작이 24+36*%s %s" % (a,b,b-a, "%.2f"%k,
        "-> 슬롯 %d 경계에 정렬" % k if abs(k-round(k))<0.35 else "-> 어긋남"))
print("\n꼬리 5바이트(1104~1108): %s" % p[1104:1109].hex(" "))
print("맨 앞 24바이트(ego): %s" % p[0:24].hex(" ",4))
print("\n오브젝트 영역 크기 = 1104-24 = %d,  /36 = %.4f" % (1104-24,(1104-24)/36))
