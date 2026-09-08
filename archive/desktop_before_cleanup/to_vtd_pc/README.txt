========================================================================
 VTD PC 용 꾸러미 — 2026-09-07
 만든 곳: 제어기 PC (wego), ~/vtd_ws_claude
========================================================================

이 폴더는 "VTD 를 돌릴 PC" 에서 할 일만 모은 것이다.
제어기 PC 쪽은 이미 준비돼 있으므로 여기서 할 게 없다.

  대회망 IP :  VTD PC = 192.168.50.11  /  제어기 PC = 192.168.50.10
               서브넷 마스크 255.255.255.0

------------------------------------------------------------------------
 1) 시나리오 XML 을 VTD 설치 폴더에 넣는다   ★ 제일 빠뜨리기 쉬움
------------------------------------------------------------------------

HL_FMA_VTD_LivingLab_EgoRoute.xml 을 아래 경로에 복사한다.

    <VTD설치경로>/Data/Projects/SampleProject/Scenarios/

이 PC(제어기) 기준으로는 이 경로였다:

    /home/wego/VIRES/VTD.2025.2/Data/Projects/SampleProject/Scenarios/

VTD PC 의 설치 경로가 다르면 (예: /home/auto/VIRES/VTD.2025.2) 그쪽에 맞춘다.
설치 경로 확인:

    ls -d ~/VIRES/VTD.2025.2  ||  find / -maxdepth 4 -name vtdStart.sh 2>/dev/null

복사:

    cp HL_FMA_VTD_LivingLab_EgoRoute.xml \
       <VTD설치경로>/Data/Projects/SampleProject/Scenarios/

왜 필요한가:
  제어기 PC 가 보내는 SCP 명령이
      <SimCtrl><LoadScenario filename="HL_FMA_VTD_LivingLab_EgoRoute.xml"/></SimCtrl>
  인데, 이 filename 은 "VTD PC 안의 파일 이름" 을 가리킨다.
  VTD PC 에 이 파일이 없으면 로드가 조용히 실패한다.

  (이 파일은 HL_FMA_VTD_LivingLab_NewPlayer.xml 에서 New Player 를 뺀 것이다.
   VTD PC 에 vtd_ws_claude 가 있다면 거기서 `bin/vtd make_ego_scenario` 로
   직접 만들 수도 있지만, 파일 하나 복사가 더 간단하다.)

------------------------------------------------------------------------
 2) 실행 권한을 다시 준다        ★ USB 를 거치면 날아간다
------------------------------------------------------------------------

FAT32/exFAT USB 나 Windows 를 거치면 실행 비트가 사라진다.

    chmod +x setup_vtd_host_net.sh restore_net.sh
    bash -n setup_vtd_host_net.sh && bash -n restore_net.sh    # 문법 확인

------------------------------------------------------------------------
 3) restore_net.sh 의 SCHOOL_UUID 를 이 PC 것으로 바꾼다   ★ 필수
------------------------------------------------------------------------

restore_net.sh 안의

    SCHOOL_UUID="15fc07d5-6ede-3bb2-859a-397c03f8828a"

는 "제어기 PC 의 유선 프로파일 UUID" 다. VTD PC 는 값이 다르다.

  (a) 이 PC 의 프로파일 목록을 본다:

        nmcli -t -f NAME,UUID,TYPE,DEVICE connection show

      출력 예:  유선 연결 1:15fc07d5-...:802-3-ethernet:enp4s0
                             ^^^^^^^^^^ 이게 UUID
      802-3-ethernet 이면서 유선 장치(enpXsY / enoN)에 붙은 줄을 고른다.

  (b) 그 UUID 로 파일을 고친다:

        nano restore_net.sh      # SCHOOL_UUID= 줄만 교체

안 바꾸고 실행해도 시스템이 망가지지는 않는다.
UUID 를 못 찾으면 스크립트가 프로파일 목록만 보여주고 안전하게 끝난다.

------------------------------------------------------------------------
 4) 대회망으로 전환한다
------------------------------------------------------------------------

    sudo ./setup_vtd_host_net.sh
        # 인터페이스 이름이 enp4s0 이 아니면:
        # sudo IFACE=<이름> ./setup_vtd_host_net.sh
        # 인터페이스가 없으면 목록만 보여주고 안전 종료한다.

확인:

    ip -br addr show          # 유선에 192.168.50.11/24 가 붙었는지

이 스크립트는 기존 학교망 프로파일을 건드리지 않는다.
"vtd-host" 라는 별도 프로파일을 만들어 그것만 올린다.
autoconnect=no 라서 재부팅하면 저절로 학교망으로 돌아온다.

되돌리기:

    sudo ./restore_net.sh

------------------------------------------------------------------------
 5) VTD 를 띄운다
------------------------------------------------------------------------

    # 라이선스 서버 (재부팅했으면 반드시 먼저)
    #   포트/경로는 PC 마다 다르다. vtdStart.sh 의 LM_LICENSE_FILE 참고:
    grep -m1 LM_LICENSE_FILE <VTD설치경로>/bin/vtdStart.sh
    pgrep -a lmgrd || echo "lmgrd 미기동 - 먼저 띄울 것"

    cd <VTD설치경로>/bin && ./vtdStart.sh -select      # 셋업은 00_HL_VTD

    # 자동으로 뜬 Scenario Editor 는 닫는다 (시나리오 파일을 덮어쓴다)
    pkill -f "ScenarioEditor/scenarioEditor"

------------------------------------------------------------------------
 6) 외부에서 접속 가능한지 확인한다
------------------------------------------------------------------------

    ss -ltn | grep -E "9910|48179"

  0.0.0.0:9910  / 0.0.0.0:48179  여야 한다.
  127.0.0.1:9910 이면 외부에서 못 붙는다
  (Config/HLVTD/hl_vtd_config.json 의 "bindIp" 가 "0.0.0.0" 인지 확인).

  방화벽:
    sudo ufw status          # inactive 여야 편하다
    systemctl is-active firewalld

------------------------------------------------------------------------
 이후는 제어기 PC 가 한다
------------------------------------------------------------------------

제어기 PC 에서:
    scripts/reload_scenario.sh HL_FMA_VTD_LivingLab_EgoRoute.xml   # 원격 SCP
    bin/vtd probe_obj 5                                            # 접속 확인
    bin/vtd drive_ego_route data/course.route.csv 7.9 --log ...    # 주행

제어기에서 probe_obj 가 실패할 때 어느 PC 문제인지:

    timed out            -> 제어기 쪽 네트워크 (IP/랜선)
    No route to host     -> 제어기 IP 가 192.168.50.10 이 아님
    Connection refused   -> 망은 정상. 이 PC(VTD) 가 안 떴거나 Start 안 됨
    접속되는데 패킷 없음 -> Init/Start 직후 지연. 10~20초 뒤 재시도
========================================================================
