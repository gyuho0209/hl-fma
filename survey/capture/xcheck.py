# 9910 의 sig_state 와 플러그인 JSONL 의 위상을 같은 순간에 찍어 비교한다 (읽기 전용).
import socket, struct, json, glob, os, time, subprocess

LOG = max(glob.glob("/home/auto/VIRES/VTD.2025.2/Data/Setups/Current/logs/*.jsonl"),
          key=os.path.getmtime)
print("JSONL:", os.path.basename(LOG))

RAW = {0:"OFF",1:"red",2:"?2",3:"green",4:"?4",5:"yellow",6:"blink"}
OUT = {0:"미할당",1:"적색",2:"황색",3:"녹색",4:"좌회전",5:"녹색+좌회전",6:"점멸"}

def last_frame():
    # 큰 파일이라 끝에서 4MB 만 읽어 마지막 완전한 줄을 취한다
    sz = os.path.getsize(LOG)
    with open(LOG, "rb") as f:
        f.seek(max(0, sz - 4_000_000))
        chunk = f.read()
    lines = [l for l in chunk.split(b"\n") if l.startswith(b"{") and l.rstrip().endswith(b"}")]
    if not lines: return None
    return json.loads(lines[-1])

s = socket.create_connection(("127.0.0.1", 9910), timeout=5); s.settimeout(3)
buf = b""
def one():
    global buf
    while True:
        while len(buf) >= 1109:
            p, buf = buf[:1109], buf[1109:]
            if len(buf) < 1109:
                return struct.unpack_from("<I", p, 1104)[0], struct.unpack_from("<B", p, 1108)[0]
        buf += s.recv(65536)

print()
print("%-9s %-7s %-13s | %-22s | %-22s" % ("simTime","9910id","9910state","가설A: 맵 signal 3","가설B: ctrl 3 (sig 30/31/34)"))
print("-"*100)
seenA=set(); seenB=set(); seen9=set()
for i in range(26):
    sid, sst = one()
    fr = last_frame()
    if fr is None: print("JSONL 읽기 실패"); break
    tl = {t["id"]: t for t in fr["trafficLights"]}
    a = tl.get(3); b = tl.get(30)
    pa = a["activePhaseType"] if a else None
    pb = b["activePhaseType"] if b else None
    seen9.add(sst); seenA.add(pa); seenB.add(pb)
    print("%-9.3f %-7d %-13s | %-22s | %-22s" % (
        fr["simTime"], sid, "%d(%s)" % (sst, OUT.get(sst,"?")),
        "%s(%s) ctrlId=%s" % (pa, RAW.get(pa,"?"), a["ctrlId"] if a else "-"),
        "%s(%s) ctrlId=%s" % (pb, RAW.get(pb,"?"), b["ctrlId"] if b else "-")))
    time.sleep(2.0)
s.close()
print("\n9910 이 보낸 상태 집합 :", sorted(seen9))
print("맵 signal 3 의 위상집합 :", sorted(x for x in seenA if x is not None))
print("ctrl3(sig30) 의 위상집합:", sorted(x for x in seenB if x is not None))
