#!/usr/bin/env python3
"""전방 카메라 화면의 노면 색으로 제한속도를 판단한다 (적색 포장 = 보호구역).

어린이보호구역은 노면이 적색으로 포장돼 있다. 이건 지도(xodr)에 없고 눈에만 보이므로
전방 카메라 화면을 직접 본다. VTD IG 창(참가자 전방 카메라 `mainRS`)을 x11grab 으로
잡아서, 화면 아래쪽 노면 영역(ROI)의 붉은 픽셀 비율만 센다.

    적색 포장   -> 30 km/h 미만 (V_ZONE, 기본 8.0 m/s = 28.8 km/h)
    회색 아스팔트 -> 50 km/h      (V_OPEN, 기본 13.9 m/s)

혼자 돌려서 판정을 눈으로 보거나(보정), 주행 프로그램에 얹어서 쓴다.

    vtd road_cam                       # 1초에 한 줄, 지금 판정 출력
    vtd road_cam --list                # 잡을 수 있는 창 목록
    vtd road_cam --snapshot /tmp/a.png # ROI 를 그린 한 장을 저장 (ROI 맞출 때)
    vtd road_cam --roi 0.25,0.60,0.50,0.35
    vtd drive_ego_route course.route.csv 12 --camera    # 주행에 얹기

파이썬 표준 라이브러리만 쓴다. 화면 캡처는 ffmpeg(x11grab), 창 찾기는 xdotool 이 한다.
"""
import os
import re
import shutil
import subprocess
import sys
import threading
import time

# --- 무엇을 잡을 것인가 ---
# 참가자용 전방 카메라 렌더서피스가 mainRS 다 (mainRS_Broadcast 는 중계용 3인칭이라
# 노면 판정에 쓰면 안 된다). 창 제목이 셋업마다 다를 수 있어 정규식으로 찾는다.
WINDOW_PAT  = os.environ.get("VTD_CAM_WINDOW", r"mainRS(?!_Broadcast)")
DISPLAY     = os.environ.get("DISPLAY", ":1")

# --- 어디를 볼 것인가 ---
# 창 크기에 대한 비율 (x, y, w, h). 아래쪽 가운데 = 바로 앞 노면.
# 하늘·건물·차선 흰색이 섞이면 판정이 흔들리므로 좁게 잡는다.
ROI         = (0.25, 0.60, 0.50, 0.35)
GRAB_W, GRAB_H = 64, 36        # 이 크기로 줄여서 받는다 (2304픽셀이면 색 판정에 충분)
FPS         = 10

# --- 무엇을 붉다고 볼 것인가 ---
RED_MARGIN  = 25       # r 이 g,b 보다 이만큼 크면 붉은 픽셀
DARK_CUT    = 40       # 채널 평균이 이보다 어두우면 그 픽셀은 세지 않는다 (그림자)
BRIGHT_CUT  = 235      # 이보다 밝으면 안 센다 (차선 흰색, 하늘)
MIN_VALID   = 0.25     # 유효 픽셀이 이 비율 미만이면 판단 보류
RED_ON      = 0.45     # 붉은 픽셀 비율이 이 이상 -> 보호구역 진입
RED_OFF     = 0.25     # 이 아래로 떨어지면 해제 (히스테리시스)
HOLD_FRAMES = 5        # 이만큼 연속 같은 판정이어야 상태를 바꾼다 (0.5초 @10fps)
STALE_SEC   = 1.5      # 마지막 프레임이 이보다 오래됐으면 '모름'

# --- 판정 결과 ---
V_ZONE = float(os.environ.get("VTD_CAM_V_ZONE", 8.0))    # m/s, 적색 포장 (30 km/h 미만)
V_OPEN = float(os.environ.get("VTD_CAM_V_OPEN", 13.9))   # m/s, 회색 아스팔트 (50 km/h)

ZONE_RED, ZONE_GRAY = "보호구역", "일반도로"


def _run(cmd):
    try:
        p = subprocess.run(cmd, capture_output=True, text=True, timeout=5)
    except (OSError, subprocess.TimeoutExpired):
        return ""
    return p.stdout


def windows(pattern=None):
    """제목이 pattern 에 맞는 창을 [(id, name, x, y, w, h), ...] 로 돌려준다.

    xdotool search 는 정규식을 자기가 처리하지만 lookahead 를 못 쓰는 판이 있어서,
    이름을 전부 받아서 파이썬 re 로 거른다."""
    if not shutil.which("xdotool"):
        return []
    out = _run(["xdotool", "search", "--onlyvisible", "--name", "."])
    rx = re.compile(pattern) if pattern else None
    found = []
    for wid in out.split():
        name = _run(["xdotool", "getwindowname", wid]).strip()
        if rx and not rx.search(name):
            continue
        g = _run(["xdotool", "getwindowgeometry", "--shell", wid])
        d = dict(re.findall(r"^(\w+)=(-?\d+)$", g, re.M))
        if not {"X", "Y", "WIDTH", "HEIGHT"} <= set(d):
            continue
        w, h = int(d["WIDTH"]), int(d["HEIGHT"])
        if w < 100 or h < 100:            # 아이콘·툴바 같은 건 뺀다
            continue
        found.append((wid, name, int(d["X"]), int(d["Y"]), w, h))
    found.sort(key=lambda t: t[4] * t[5], reverse=True)     # 큰 창부터
    return found


def roi_pixels(geo, roi=ROI):
    """창 기하 (x,y,w,h) 와 비율 ROI 로부터 화면상의 절대 픽셀 영역을 만든다."""
    _wid, _name, wx, wy, ww, wh = geo
    fx, fy, fw, fh = roi
    x = wx + int(ww * fx)
    y = wy + int(wh * fy)
    w = max(16, int(ww * fw) // 2 * 2)      # x11grab 은 짝수 크기를 좋아한다
    h = max(16, int(wh * fh) // 2 * 2)
    return x, y, w, h


def classify(buf):
    """rgb24 프레임에서 (붉은 픽셀 비율, 유효 픽셀 비율) 을 센다."""
    n = len(buf) // 3
    if n == 0:
        return 0.0, 0.0
    red = valid = 0
    for i in range(0, n * 3, 3):
        r, g, b = buf[i], buf[i + 1], buf[i + 2]
        m = (r + g + b) // 3
        if m < DARK_CUT or m > BRIGHT_CUT:
            continue
        valid += 1
        if r >= g + RED_MARGIN and r >= b + RED_MARGIN:
            red += 1
    if valid == 0:
        return 0.0, 0.0
    return red / valid, valid / n


class RoadCam:
    """전방 카메라 노면색을 백그라운드에서 계속 읽는다.

    주행 중에 쓰는 건 limit_mps() 하나다. 카메라가 죽었거나 아직 판정이 안 서면
    None 을 돌려준다 - 그때는 부르는 쪽이 원래 속도계획을 그대로 쓴다(fail-open).
    카메라 고장으로 차가 서 버리는 게 제한속도 초과보다 나쁘기 때문이다."""

    def __init__(self, pattern=WINDOW_PAT, roi=ROI, fps=FPS, verbose=False):
        self.pattern, self.roi, self.fps, self.verbose = pattern, roi, fps, verbose
        self.zone = None            # ZONE_RED / ZONE_GRAY / None(모름)
        self.frac = 0.0             # 마지막 붉은 픽셀 비율
        self.last = 0.0             # 마지막 프레임 시각
        self.frames = 0
        self.error = None
        self._streak = 0            # 지금 후보 판정이 몇 프레임 연속인지
        self._cand = None
        self._stop = threading.Event()
        self._proc = None
        self._th = None

    # --- 캡처 ---
    def _spawn(self):
        wins = windows(self.pattern)
        if not wins:
            self.error = "창을 못 찾았다 (%s). vtd road_cam --list 로 확인할 것" % self.pattern
            return None
        geo = wins[0]
        x, y, w, h = roi_pixels(geo, self.roi)
        self.error = None
        self.window = geo[1]
        cmd = ["ffmpeg", "-loglevel", "error", "-nostdin",
               "-f", "x11grab", "-draw_mouse", "0",
               "-framerate", str(self.fps), "-video_size", "%dx%d" % (w, h),
               "-i", "%s+%d,%d" % (DISPLAY, x, y),
               "-vf", "scale=%d:%d" % (GRAB_W, GRAB_H),
               "-pix_fmt", "rgb24", "-f", "rawvideo", "-"]
        if self.verbose:
            print("  캡처: 창 %r 의 화면영역 %dx%d+%d+%d" % (geo[1], w, h, x, y))
        try:
            return subprocess.Popen(cmd, stdout=subprocess.PIPE,
                                    stderr=subprocess.DEVNULL, bufsize=0)
        except OSError as e:
            self.error = "ffmpeg 실행 실패: %s" % e
            return None

    def _loop(self):
        need = GRAB_W * GRAB_H * 3
        while not self._stop.is_set():
            if self._proc is None:
                self._proc = self._spawn()
                if self._proc is None:
                    self._stop.wait(2.0)        # 창이 아직 없다 - 조금 뒤 다시
                    continue
            buf = self._proc.stdout.read(need)
            if len(buf) < need:                 # ffmpeg 가 죽었다 (창이 닫혔거나 옮겨졌거나)
                try:
                    self._proc.kill()
                except OSError:
                    pass
                self._proc = None
                self.error = "캡처가 끊겼다 - 다시 붙는다"
                continue
            self._feed(buf)

    def _feed(self, buf):
        frac, valid = classify(buf)
        self.frac, self.last, self.frames = frac, time.time(), self.frames + 1
        if valid < MIN_VALID:
            return                              # 너무 어둡거나 하얗다 - 판정 보류
        # 히스테리시스: 들어갈 때와 나올 때 문턱이 다르다.
        if self.zone == ZONE_RED:
            cand = ZONE_GRAY if frac < RED_OFF else ZONE_RED
        else:
            cand = ZONE_RED if frac >= RED_ON else ZONE_GRAY
        if cand == self._cand:
            self._streak += 1
        else:
            self._cand, self._streak = cand, 1
        # 한 프레임 튀는 것(앞차 브레이크등, 붉은 간판)으로 속도가 바뀌면 안 된다.
        if self._streak >= HOLD_FRAMES and cand != self.zone:
            self.zone = cand

    # --- 쓰는 쪽 ---
    def start(self):
        self._th = threading.Thread(target=self._loop, daemon=True)
        self._th.start()
        return self

    def stop(self):
        self._stop.set()
        if self._proc is not None:
            try:
                self._proc.kill()
            except OSError:
                pass

    def fresh(self):
        return self.last > 0 and (time.time() - self.last) < STALE_SEC

    def limit_mps(self):
        """지금 지켜야 할 속도 [m/s]. 모르면 None."""
        if self.zone is None or not self.fresh():
            return None
        return V_ZONE if self.zone == ZONE_RED else V_OPEN

    def note(self):
        """주행 로그 한 줄에 끼울 짧은 문자열."""
        if not self.fresh():
            return " [카메라 없음]"
        if self.zone is None:
            return " [카메라 판정중 %.0f%%]" % (self.frac * 100)
        return " [%s %.0fkm/h 적%.0f%%]" % (self.zone, self.limit_mps() * 3.6, self.frac * 100)

    def wait_ready(self, timeout=8.0):
        """첫 판정이 설 때까지 기다린다. 선 채로 시작해야 첫 몇 초를 헛달리지 않는다."""
        t0 = time.time()
        while time.time() - t0 < timeout:
            if self.zone is not None:
                return True
            if self.error and "실패" in self.error:
                return False
            time.sleep(0.1)
        return False


# --- 단독 실행 (보정·점검용) ---
def _snapshot(path, pattern, roi):
    wins = windows(pattern)
    if not wins:
        sys.exit("창을 못 찾았다: %s   (vtd road_cam --list)" % pattern)
    wid, name, wx, wy, ww, wh = wins[0]
    fx, fy, fw, fh = roi
    box = "drawbox=x=%d:y=%d:w=%d:h=%d:color=lime:t=3" % (
        int(ww * fx), int(wh * fy), int(ww * fw), int(wh * fh))
    cmd = ["ffmpeg", "-y", "-loglevel", "error", "-f", "x11grab",
           "-video_size", "%dx%d" % (ww, wh), "-i", "%s+%d,%d" % (DISPLAY, wx, wy),
           "-vframes", "1", "-vf", box, path]
    subprocess.run(cmd, check=False)
    print("창 %r (%dx%d) 한 장 저장: %s   (초록 사각형이 ROI)" % (name, ww, wh, path))


def main():
    argv = sys.argv[1:]
    pattern, roi, snap = WINDOW_PAT, ROI, None
    for i, a in enumerate(argv):
        if a == "--window" and i + 1 < len(argv):
            pattern = argv[i + 1]
        elif a == "--roi" and i + 1 < len(argv):
            roi = tuple(float(v) for v in argv[i + 1].split(","))
        elif a == "--snapshot" and i + 1 < len(argv):
            snap = argv[i + 1]

    if "--list" in argv:
        found = windows(None)
        if not found:
            print("보이는 창이 없다 (DISPLAY=%s). VTD 가 떠 있는지 확인할 것." % DISPLAY)
            return
        print("DISPLAY=%s 의 창 (큰 것부터):" % DISPLAY)
        for wid, name, x, y, w, h in found:
            mark = "  <- 지금 패턴(%s)에 걸림" % pattern if re.search(pattern, name) else ""
            print("  %-10s %5dx%-5d +%-5d+%-5d  %s%s" % (wid, w, h, x, y, name, mark))
        return

    if snap:
        _snapshot(snap, pattern, roi)
        return

    cam = RoadCam(pattern, roi, verbose=True).start()
    print("노면색 판정 시작 (Ctrl+C 로 중단).  적색>=%.0f%% -> %s, <%.0f%% -> %s"
          % (RED_ON * 100, ZONE_RED, RED_OFF * 100, ZONE_GRAY))
    try:
        while True:
            time.sleep(1.0)
            if cam.error:
                print("  !! %s" % cam.error)
                continue
            print("  붉은픽셀 %5.1f%% | 판정 %-6s | 제한 %s | 프레임 %d"
                  % (cam.frac * 100, cam.zone or "보류",
                     ("%.1f m/s (%.0f km/h)" % (cam.limit_mps(), cam.limit_mps() * 3.6))
                     if cam.limit_mps() else "-", cam.frames))
    except KeyboardInterrupt:
        pass
    finally:
        cam.stop()


if __name__ == "__main__":
    main()
