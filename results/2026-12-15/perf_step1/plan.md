# 12-15 최적화 1단계 재기: 조건과 순서 (판 전에 적음)

판정은 없다(재기만). 비교 대상은 `docs/perf/cpu_baseline_1214.md`의 8단계 pode3 "격리 뒤 서 있음"(20:26 ~ 20:28)이다.

## 조건
- 로봇: pode3 한 대, P-3(0.64, 0.10, 90°)에서 움직이지 않는다. 관제를 띄우지 않고 goal도 보내지 않는다.
- 코드: 로봇에 깔린 main `d1ae9fe7`(md5 확인). 저장소 코드 파일은 바꾸지 않는다.
- 띄우기: 키트 `robots.sh start`가 운반 로봇에 쓰는 줄 그대로를 한 대에만 쓴다.
  - bag: `./bag_record.sh start pode3 1215_perf1`(BAG_COSTMAP 없음 = 시연 프로필 0, 90 MB 조각 기본)
  - 스택: `NAV_CTL=a3g AISLE_FIRST=1 NO_JSP=1 DOCK_STUB=1 PEER_ROBOTS=pode1,pode2,pode3 ./start.sh pode3 0.64 0.10 1.5708`
  - 카메라: PC에서 `ssh -tt pinky@192.168.0.202 'bash -s -- 192.168.0.252 4002' < pode/pode_vision/scripts/camera_tx.sh`(PC 쪽 수신 노드는 띄우지 않는다)
  - PC: 디스커버리 서버 0번만. RViz는 띄우지 않는다(PC 구독이 로봇 송신 몫을 더하지 않게).
- 8단계 기준선과 다른 점: joint_state_publisher 끔, 관제 · 다른 로봇 없음, RViz 없음, 회전 넘김 문턱 0.4(서 있을 때는 쓰이지 않음).

## 순서
1. 프로세스별 CPU: `cpu_log.py` 150 s(1 s 간격). `--match`는 `scripts/common.sh`의 MATCH. 그 사이 `ps --sort=-pcpu` 상위 30줄 · `top -b`(5 s 간격 둘째 화면)를 두 번. 빠진 프로세스가 있으면 더해 다시 잰다.
2. 토픽 초당 횟수: 1이 끝난 뒤 PC에서 10 s씩(1의 창과 겹치지 않게). joint_states가 없는지도 본다.
3. py-spy: 파이썬 노드마다 30 s, 하나씩(`/tmp/perf1215`에 pip --target으로 깔고 끝나면 지운다).
4. Nav2 노드별: 로봇 배포 사본 `real_pode.launch.py`의 `FIXED` `use_composition`을 이 판에서만 false로 바꿔 띄우고, IDLE이 되면 바로 되돌린다(md5 확인). 120 s 잰 뒤 composition 켬으로 다시 띄워 60 s 잰다.
5. 정리: start.sh가 띄운 것(stop.sh) · bag · 카메라 · 디스커버리 서버를 pid로 내리고, `/tmp/perf1215`를 지우고, 키트 md5와 ROS 프로세스 0을 확인한다.

## 셈
- `tools/perf/cpu_summary.py` 출력 그대로 둔다. 다만 이 스크립트는 같은 이름(comm)의 프로세스(`ros2` = launch · bag, `python3` = cmd_watchdog)를 더하지 않고 평균 내므로, pid별 표(`scripts/pid_summary.py`)를 함께 낸다.
