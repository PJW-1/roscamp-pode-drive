# TT-56 Pi 4 pode_fsm CPU 실측 (pode2, 2026-12-02)

Pi4_CPU_여유 계획 6절의 실물 측정이다. 측정 전에 정한 것은 [prereg.md](prereg.md)에 있다.
pode_fsm CPU 줄이기(P1 입력 옆 노드 + P2 QoS 이벤트 콜백 끔, main 병합 `42099c50`)가 Pi 4에서 얼마나 줄였는지 본다.

## 한 줄 결과

- **P1 · P2는 Pi 4에서도 효과가 있다.** pode_fsm 프로세스 CPU(한 코어 기준)는 정지 40 → 34 %(−6 포인트, −15 %), 주행 81 → 60 %(−21 포인트, −26 %)다.
- 지금 판(p12)을 두 번 재서 0.2 포인트 안으로 같았다. 판 사이 흔들림보다 차이가 훨씬 크다.
- 보드 전체(4코어 평균)는 주행 82.5 → 76~78 %, 정지 66 → 64 %다. 주기 놓침("Control loop missed") 경고는 세 판 모두 0번이고 쓰로틀도 없었다(`0x0`).

## 판

모두 pode2(192.168.0.201), RPP(FollowPathGoal), SPEED 0.12, bag 켬. 판마다 Nav2 · pode_fsm이 IDLE이 된 뒤 60 s 서 있고 O_OUT (0.18, 0.62) ↔ E-3 (0.64, 0.24) 2바퀴를 돈다.
주행은 **pode_fsm을 거친다**([scripts/fsm_laps.py](scripts/fsm_laps.py)). 관제 heartbeat(5 Hz)를 흉내 내고 `/pode2/move_to`(nav_goal)를 보내면 pode_fsm이 MOVING이 돼 Nav2 `navigate_to_pose`로 간다.
Nav2 goal을 바로 보내면 pode_fsm이 IDLE이라 P1이 줄이는 피드백 처리가 생기지 않는다.

| 판 | 로봇 코드 | pode_fsm | 출발 | 구간 |
|---|---|---|---|---|
| `1202_cpu_p12_1` | `b5b952df`(pode_fsm = main `c9a33ecd`) | P1 · P2 있음 | P-1 북쪽 | 4/4 SUCCEEDED |
| `1202_cpu_nop12` | `f5dc2d16`(main에서 `42099c50`만 되돌림, `exp/tt56-no-p12-2026-12-02`) | P1 · P2 없음 | E-3 | 4/4 SUCCEEDED |
| `1202_cpu_p12_2` | `b107da32`(pode_fsm = main) | P1 · P2 있음 | E-3 | 4/4 SUCCEEDED |

- 되돌린 판은 TT-54 `is_active` 확인과 배터리 Float32를 그대로 둔다. pode_fsm에서 main과 다른 곳은 5개 파일(+32/−90)이다. PC에서 `test_ros_fsm.py` · `test_nav_active.py` 47개 통과.
- 판마다 로봇 빌드 로그(`colcon` stdout의 `copying pode_fsm/...`)로 pode_fsm 34개 파일이 실제로 설치됐는지 확인했다. 아래 "같이 본 것"의 배포 결함 때문이다.

## 숫자 ([analysis/report.txt](analysis/report.txt))

평균 / p50, 프로세스는 한 코어 기준 %(pidstat 1 s), 보드는 4코어 평균 %(cpu_log 1 s).

| 판 | 창 | pode_fsm | Nav2 컨테이너 | 녹화기(ros2 bag) | 보드 | 온도 |
|---|---|---|---|---|---|---|
| p12_1 | 정지 55 s | 33.7 / 34.0 | 95.4 / 96.0 | 9.6 / 10.0 | 63.6 / 63.6 | 60.8~64.7 °C |
| nop12 | 정지 55 s | 39.9 / 40.0 | 100.2 / 100.0 | 9.8 / 10.0 | 65.9 / 65.8 | 68.1~71.1 °C |
| p12_2 | 정지 55 s | 33.9 / 34.0 | 99.8 / 100.0 | 9.8 / 10.0 | 64.3 / 64.4 | 69.6~72.5 °C |
| p12_1 | 주행 40 s | 59.7 / 63.0 | 111.5 / 113.0 | 11.5 / 12.0 | 76.4 / 78.0 | 64.2~67.6 °C |
| nop12 | 주행 47 s | 81.0 / 86.0 | 117.8 / 119.0 | 11.3 / 11.0 | 82.5 / 84.5 | 70.6~74.0 °C |
| p12_2 | 주행 45 s | 59.8 / 63.0 | 116.7 / 119.0 | 11.7 / 12.0 | 77.7 / 79.5 | 72.0~75.4 °C |

- 측정 전에는 pode_fsm 값을 cpu_log 프로세스 CPU로 적기로 했지만(prereg), 녹화기 몫도 같은 도구로 보려고 pidstat 값을 표에 썼다. 같은 창의 cpu_log 주행 평균은 59.3 / 81.0 / 59.7 %로 결론이 같다(Codex 검토로 확인).
- 창: 정지 = "정지 시작" + 5 s ~ "정지 끝", 주행 = 첫 구간 시작 ~ 마지막 구간 끝. 로봇 시계는 PC보다 +0.28 s여서 보정했다(`robot/pode2/logs/clock_*.txt`).
- 첫 판만 P-1에서 출발해 첫 구간이 다르다. 첫 구간을 빼도(`FROM_LEG=1`) pode_fsm 주행은 60.6 / 81.9 / 60.3 %로 결론이 같다.
- 온도는 판마다 올라갔지만(첫 판 60 °C대, 뒤 두 판 70 °C대) p12_2가 nop12보다 뜨거운데도 pode_fsm은 p12_1과 같았다.
- 주행 중 상위 프로세스(한 코어 기준): Nav2 컨테이너 114~120, pode_fsm 60~83, bringup 28~29, sllidar 18~21, pidstat 7.
- 11-26 실측(top, 관제 운반 주행)의 pode_fsm은 정지 38.7 %, 주행 55~57 %였다. 이번 nop12(줄이기 전)는 정지 40 %, 주행 81 %로 주행이 더 높다.
  도구(top 대 pidstat), 주행 방식(관제 follow_path 대 nav_goal), 그 뒤 들어간 기능이 달라 직접 비교하지 않는다.
- 측정 도구 몫(한 코어 기준): cpu_log 10.6 %, pidstat 7 %. 녹화기(ros2 bag)는 10~12 %, python3 중 나머지 7 %는 `cmd_watchdog.py`다.
- **판정(12-02 사용자 결정):** pode_fsm 25 % 목표는 후보 효과를 따지지 않고 거꾸로 센 잠정치라 판정에 쓰지 않는다. 계획의 진짜 기준(주기 놓침 0, 보드 여유 10 % 이상)으로 **통과**다(주기 놓침 0번, p12 주행 보드 idle 22~24 %). P3 · P4는 보류하고, MPPI나 RL을 실물 기본으로 올려 여유가 모자랄 때 다시 본다.
- 계획 0절 목표와 견주면(추정): pode_fsm 주행 25 % 이하는 60 %라 못 채웠다. 운영 조건 idle(녹화기 없이 운영할 때의 idle)은 p12 주행 보드 76.4~77.7 %(idle 22.3~23.6 %)에
  운영 때는 없는 몫을 idle에 더해 구한다: 측정 도구(cpu_log · pidstat) 약 4.4 %p, 녹화기 약 2.9 %p. 그러면 29.5~31 %로 목표 30 % 언저리다. 같은 판에서 바로 잰 값이 아니라 더한 값이다.
- 판 수는 조건마다 1~2판이다. PC에서 잰 −23 %를 Pi 4로 옮기지 않고 Pi 4 숫자를 그대로 적는다.

## 같이 본 것

- **배포 결함(고침, `fix/deploy-rollback-mtime-2026-12-02` `4c312454`):** `deploy.sh`는 `git archive`(모든 파일 시각 = 커밋 시각)를 `rsync -a`로 옮겼다.
  더 새 커밋을 빌드한 로봇에 옛 커밋을 배포하면 소스가 빌드 결과보다 오래돼 colcon이 새로 설치하지 않는다. 이번에 `f5dc2d16`(12:08 커밋) 뒤 `b107da32`(12:00 커밋)를 배포했을 때 pode_fsm이 되돌린 판 그대로 남았다.
  `build/pode_fsm`, `install/pode_fsm`을 지우고 다시 빌드한 뒤 34개 파일이 소스와 같은 것을 확인하고 p12_2를 쟀다. 앞 두 판은 시간 순서대로 배포해 영향이 없었다(빌드 로그로 확인).
- **pode_fsm 자체 복구:** 세 판 모두 구간 하나가 끝날 때 `MOVING -> RECOVERING wait` → 1초 안에 `IDLE`이 한 번 찍혔다(p12_1 lap1 B, nop12 lap2 B, p12_2 lap1 A). 구간 결과는 SUCCEEDED였다. 원인은 보지 않았다.
- `stop.sh`가 `joint_state_publisher`를 20 s 안에 끄지 못해 실패로 나오는 것은 MPPI 실측 때와 같다. 판마다 ssh로 남은 프로세스가 없는 것을 확인했다.

## 파일

- `prereg.md` 측정 전 결정, `scripts/` 실행(`run_l1.sh`, `fsm_laps.py`)과 분석(`tt56_report.py`), `runs/` 판 로그와 구간 기록
- `robot/pode2/<판>` bag(`.mcap.zst`), `robot/pode2/logs/` cpu_log CSV · pidstat · bag 로그 · launch 로그(`.zst`), 시계 차이와 cpu_log 시작 시각
- 다시 내기: `zstd -d robot/pode2/logs/*.zst` 뒤
  `TZ=Asia/Seoul TT56_RUNS=runs TT56_ROBOT=robot/pode2/logs python3 scripts/tt56_report.py 1202_cpu_p12_1 1202_cpu_nop12 1202_cpu_p12_2`
