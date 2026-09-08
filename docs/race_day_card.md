# 대회 당일 카드 — A4 1장

인쇄해서 옆에 두는 판이다. 화면에서 복사·붙여넣기 하는 판은
`docs/race_day_cheatsheet.md` (= 바탕화면 `대회용치트키.md`).

## 주행 시작 후 아무것도 치지 않는다. 치면 실격이다. 나를 포함해 전원.

준비 59초. 15분은 랜선 연결 시점부터.
VTD 는 운영측 PC 에서 돈다. 우리는 제어기 PC 만 만진다. 우리가 쓰는 포트는 9910 하나다.

---

## 인자 규칙 — 두 명령이 정반대다

    set_ego_start        경로 CSV만.  두 번째 인자 주지 말 것
    reload_scenario.sh   EgoRoute.xml 반드시 명시.  생략하면 NewPlayer 가 조용히 로드됨

당일 절차에는 둘 다 안 나온다. 연습에서만 쓴다.

---

## 0) 랜선 연결 직후 — 링크 점검 (3초)

    cd ~/vtd_ws_claude
    scripts/check_link.sh

6번 TCP 9910 한 줄만 본다. [PASS] 면 진행.
`-> setup_vtd_net.sh` 가 보이면 우리 쪽 네트워크. 먼저 고친다.
`9912 수신부는 없다(정상)` 와 4번 ping 실패는 무시한다.

## 1) 경로 CSV 받기

    ls /media/$USER/
    cp "/media/$USER/<USB이름>/<받은파일명>.csv" data/course.csv
    head -3 data/course.csv

## 2) 경로 생성 (59초, VTD 안 켜져 있어도 된다)

    scripts/run_course.sh data/course.csv 7.9
    ls -1 data/course.route.{stops,curv,turn}.csv

`이상 없음` 과 파일 세 줄이 다 나와야 진행.

## 3) 9910 확인

    ss -tnp 2>/dev/null | grep ':9910' | grep -v moduleManager

아무것도 안 나와야 한다. 나오면 주행 프로그램이 이미 붙어 있다.
`pgrep -af` 는 자기 명령줄을 잡으므로 쓰지 않는다.
VTD 준비 여부는 이 명령으로 알 수 없다. 0)단계 6번으로 판단한다.

## 4) 주행

    ./bin/vtd drive_ego_route data/course.route.csv 7.9

여기서부터 키보드에서 손을 뗀다.

---

## 이상 상황 판단표

| 증상 | 확인할 것 | 행동 |
|---|---|---|
| check_link 에 FAIL 섞임 | 6번 한 줄만 | PASS 면 진행 |
| `seq N 이 X m 떨어져 있다` | N 이 1 인가 | 2 이후·20 m 이하면 진행 |
| `경로에서 N m 떨어져 있습니다` | N 값 | 25~40 이면 seq 1 을 도로 쪽으로 옮겨 2)단계 재실행. seq 1 삭제 금지. 수백이면 운영측 호출 |
| 주행 중 `재연결 성공 (N회째)` 반복 | 확인하지 않는다 | **아무것도 치지 않는다. 치면 실격.** 차는 계속 간다 |
| `ls /media/$USER/` 가 빔 | `lsblk -f` | `udisksctl mount -b /dev/sdX1`. 안 보이면 운영측 호출 |
| 주행 로그에 `!!` 대체 경고 | stops/curv 이름이 경로 이름과 맞나 | 즉시 중단, run_course.sh 재실행(59초). 그냥 달리면 정지선이 전부 어긋난다 |

---

## 시간 예산 (900초)

준비 62초 = 링크 점검 3 + 경로 생성 59.

    1150 m 급   주행 194초   1회차 합계 256초   3회까지 가능
    1450 m 급   주행 236초   1회차 합계 298초
    2800 m 급   주행 459초   1회차 합계 521초   1회가 한계

재주행 1회 추가 = 리로드 24초 + 주행. 완주 후에는 리로드가 필수.
신호 위상에 따라 완주 시간이 ±5초 흔들린다.
