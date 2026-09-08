# race/ — 대회 당일에 손이 닿는 것 전부

전에는 이것들이 바탕화면에만 있었다. 바탕화면은 git 밖이라 PC 가 날아가거나
화면을 치우면 그대로 사라진다. 원본을 여기로 들여놓고, **바탕화면에는 바로가기와
심볼릭 링크만** 남겼다. 아이콘 이름·순서·동작은 전과 같다.

## 무엇이 어디에 있나

| 바탕화면에서 보이는 것 | 실제 원본 |
|---|---|
| `① 대회망 설정 (권장)` | `race/launchers/1a-race-net-profile.sh` → `race/net/setup_vtd_net.sh` |
| `① 대회망 설정 (ip 직접)` | `race/launchers/1b-race-net-flush.sh` |
| `② 연결 점검` | `race/launchers/2-check-link.sh` → `scripts/check_link.sh` |
| `③ 사전테스트 실행` | `race/launchers/3-start-pretest.sh` → `scripts/start_pretest.sh` |
| `④ 학교망 복귀` | `race/launchers/4-restore-net.sh` → `race/net/restore_net.sh` |
| `대회용치트키.md` | `docs/race_day_cheatsheet.md` (심볼릭 링크) |
| `setup_vtd_net.sh` 등 3개 | `race/net/` (심볼릭 링크) |
| `to_vtd_pc/` | `race/to_vtd_pc/pack.sh` 가 만든다 |

`.desktop` 원본은 `race/launchers/desktop/` 에 있다.

## 아이콘이 사라졌을 때 / 새 PC 에 세팅할 때

```bash
cd ~/vtd_ws_claude
race/launchers/install.sh
```

바로가기 5개를 다시 깔고 심볼릭 링크 4개를 다시 건다. 저장소를 다른 경로에 두어도
`Exec` 를 그 경로로 맞춰서 깐다. 아이콘에 "신뢰할 수 없음" 이 뜨면
우클릭 → **실행 허용** 을 한 번 눌러준다.

> `대회용치트키.md` 는 심볼릭 링크다. 편집기에 따라 저장할 때 링크를 실제 파일로
> 바꿔버리는 것이 있으니, 내용을 고칠 때는 `docs/race_day_cheatsheet.md` 를 직접 연다.

## VTD PC 로 넘길 꾸러미

```bash
race/to_vtd_pc/pack.sh                 # ~/Desktop/to_vtd_pc 에 만든다
race/to_vtd_pc/pack.sh /media/$USER/<USB>   # USB 에 바로
```

`README.txt` + 시나리오 XML + `setup_vtd_host_net.sh` + `restore_net.sh` 를 모은다.
망 전환 스크립트는 만들 때마다 `race/net/` 원본을 복사하므로 사본이 어긋나지 않는다.

여기 있는 `HL_FMA_VTD_LivingLab_EgoRoute.xml` 은 **시험용 객체를 뺀 배포용 판**이다.
`scenarios/` 쪽에는 시험용 차량(TestCarA1/A2 등)이 들어간 판이 따로 있다.

## 대회망 IP

| | 주소 |
|---|---|
| VTD PC | `192.168.50.11` |
| 제어기 PC (이 PC) | `192.168.50.10` |
| 마스크 | `255.255.255.0` |
| 쓰는 포트 | **9910 하나** |

`①-A` 는 `vtd-race` 라는 별도 NetworkManager 프로파일을 만들어 그것만 올렸다 내린다.
`autoconnect=no` 라서 **재부팅하면 저절로 학교망으로 돌아온다.**
`①-B` 는 `ip addr flush` 로 직접 잡는 방식이라 유선 인터넷이 끊긴다. `①-A` 가 안 될 때만 쓴다.

## 당일 순서

```
랜선 연결 → ① 대회망 설정 → ② 연결 점검 (6번 TCP 9910 이 PASS 인지만)
          → 그다음부터는 docs/race_day_cheatsheet.md 1부를 따라 친다
```

`③ 사전테스트 실행` 은 사전테스트 날 전용이다. 본대회에서는 치트키 1부를 따라간다.
