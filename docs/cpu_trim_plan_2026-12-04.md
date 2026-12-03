# 12-04 실물 CPU 줄이기 판 계획 (pode2, 준비만 함 · 돌리지 않음)

- 이 문서는 판을 돌리기 전에 커밋한다. 판정 기준은 새로 만들지 않고 기존 문서에서 옮긴다. 결과를 본 뒤 이 문서의 기준을 고치지 않는다.
- 판을 돌리는 것, 배포, 로봇 설정 바꾸기는 사용자가 말할 때만 한다.
- 근거: 후보 조사 `docs/cpu_trim_usage_2026-12-04.md`, 12-03 결과 `origin/exp/mppi-0b6-2026-12-03`의 `results/2026-12-03/mppi_0b6/real_plan/README.md` 7 · 8절과 `analysis/spikes/README.md`, 로봇 확인 `docs/robot_cpu_check_2026-12-04.md`.
- 스크립트: `results/2026-12-04/cpu_trim/scripts/order_g.sh`. 12-03 `order_g.sh`(`exp/mppi-0b6-2026-12-03` `642a6ac2`)의 사본이다. 옵션을 주지 않으면 로봇 · PC에 보내는 명령이 원본과 같다(5절).

## 1. 무엇을 가르나

1. 감시 ssh 접속이 50 ms 넘는 호출을 만드는가. 12-03 주문 판 다섯(초과 4 · 4 · 8 · 1 · 2개)의 초과 16 + 3개가 모두 감시 고리의 ssh 접속 시각과 같은 초에 났다(README 8절, [확정]). 원인인지는 [추측]이다.
2. 저장소에서 끌 수 있는 후보(로봇 bag 일부, `cpu_log.py`)를 끄면 계산 시간과 주기 놓침이 기준 안에 드는가.
3. 로봇에서만 바꿀 수 있는 후보(`joint_state_publisher`, 데스크톱 세션)는 사용자가 정한 뒤에만 판에 넣는다(6절).

## 2. 판 순서

모두 같은 주문(R-001, `DOCK_STUB=1`, 관제 + 가짜 팔), 로봇 P-1 (0.12, 0.10) 북쪽 출발, RViz 켬(C1 · C2와 같다), 장애물 없음. 판 하나에 약 5분이다(C1: 20:13:11 시작 ~ 20:17 끝).

| # | TAG | 옵션(`order_g.sh` 앞에 붙임) | 바뀌는 것 | 목적 |
|---|---|---|---|---|
| 1 | `1204_mux1` | `SSH_MUX=1` | 감시 ssh가 접속 하나를 계속 쓴다. bag · `cpu_log.py` · `top`은 C1과 같다 | 가르기 1 |
| 2 | `1204_mux2` | `SSH_MUX=1` | 1과 같다 | 1의 반복 |
| 3 | `1204_trim1` | `SSH_MUX=1 BAG_LEAN=1 CPU_LOG=0` | 로봇 bag에서 `scan` · `particle_cloud` · DIAG 토픽을 빼고 `cpu_log.py`를 돌리지 않는다(`top`은 돈다) | 가르기 2 |
| 4 | `1204_trim2` | `SSH_MUX=1 BAG_LEAN=1 CPU_LOG=0` | 3과 같다 | 3의 반복 |
| 5 | `1204_trim_rpp` | `SSH_MUX=1 BAG_LEAN=1 CPU_LOG=0 CTL=RPP` | 3과 같은 스택, Nav2 goal 구간을 RPP가 몬다 | 주기 놓침 비교 기준(3절) |

- 판 수 제안: 조건마다 2판이다. 12-03 판마다 초과 수가 1 ~ 8개로 흔들려 한 판의 0개는 근거가 약하다. 시간은 다섯 판에 약 30분이다.
- 분기 A: 1번 판의 top에 16 ~ 17 s 간격 몰림(`sshd` · `polkitd` · `dbus-daemon` 등)이 그대로 있으면, 2번 대신 `TAG=1204_watch7 WATCH_S=7`(접속 공유 없음) 한 판을 돈다. 몰림 간격이 약 8.6 s로 바뀌고 초과 자리가 따라 옮겨 가면 감시 접속이 원인이다(README 8절).
- 분기 B: 사용자가 로봇 쪽 후보를 바꿨으면(6절) 그 뒤 3번 조건으로 2판(`1204_robot1` · `1204_robot2`)을 더 돈다. 로봇 쪽을 바꾸기 전 판과 뒤 판을 섞어 견주지 않는다.
- 3 ~ 5번의 `BAG_LEAN=1`은 로봇의 `bag_record.sh`가 이 브랜치 판이어야 한다. 스크립트는 로봇 파일에 `BAG_LEAN`이 없으면 시작 전에 멈춘다. 배포하지 않으면 3 ~ 5번은 `BAG_LEAN=1` 대신 `BAG=0`으로 돌 수 있다(로봇 bag 없음, 계산 시간은 PC bag과 로그로 판정).

명령(PC, 이 브랜치 작업 폴더에서. 디스커버리 서버와 PC 관제 작업공간은 12-03과 같다):

```bash
cd results/2026-12-04/cpu_trim/scripts
TAG=1204_mux1 SSH_MUX=1 ./order_g.sh
TAG=1204_mux2 SSH_MUX=1 ./order_g.sh
TAG=1204_trim1 SSH_MUX=1 BAG_LEAN=1 CPU_LOG=0 ./order_g.sh
TAG=1204_trim2 SSH_MUX=1 BAG_LEAN=1 CPU_LOG=0 ./order_g.sh
TAG=1204_trim_rpp SSH_MUX=1 BAG_LEAN=1 CPU_LOG=0 CTL=RPP ./order_g.sh
# 미리 보기(ssh 없이 명령만): 앞에 DRY=1
```

- 주문이 끝나 로봇이 P-1에 서면 Ctrl+C로 끝낸다(원본과 같다). 끝낼 때 Nav2 PAUSE → `stop.sh` → 기록 가져오기 → `timing_report.py` · `g_valid.py`가 돈다.
- `OVER_SLOW_STOP`은 기본(1: 50 ms 넘는 호출이 감시에 보이면 판을 멈춤)으로 둔다. 12-03 주문 판 2 · 3 · C1 · C2의 `OVER_SLOW_STOP=0`은 그 판들에 대한 사용자 결정이었다. 12-04에도 0으로 돌지는 사용자가 정한다(7절 1번).

## 3. 판정 (옮김. 새 문턱을 만들지 않는다)

계산 시간 상한(설계 `docs/mppi_delay_comp_design_2026-12-03.md` 9절, `exp/mppi-0b6-2026-12-03` 브랜치. 이 브랜치 `docs/mppi_delay_comp_real_plan_2026-12-03.md` 4절에 같은 값):

> `compute_ms`는 기존 Pi 4 기준 그대로: p95 25 ms 이하, 50 ms 초과 0(`docs/mppi_real_measure_2026-12-01.md` 4절).
> 예측 평균 0.05 ms 이하, 0.5 ms를 넘는 호출이 전체의 1 % 이하.

주기 놓침(`docs/mppi_delay_comp_real_plan_2026-12-03.md` 4절이 옮긴 `docs/mppi_sim_tune_criteria_2026-12-02.md` 8절의 한 항목):

> 주기 놓침 경고가 RPP보다 3번 넘게 많지 않다.

- 대상은 `G`(`FollowPathMPPI_G`)다. 판마다 판정한다.
- `compute_ms`는 로봇 bag이 있으면 `timing_report.py --bag robot/<TAG> --controller FollowPathMPPI_G --max-p95 25 --max-over-slow 0`(스크립트가 판 끝에 돌린다), 로봇 bag이 없으면 같은 인자로 `--bag runs/pcbag_<TAG>`다.
- 예측 시간은 launch 로그의 요약 줄(`delay_comp FollowPathMPPI_G: ... predict_us_mean= predict_over_500us=`)로 본다. 요약 줄이 없으면(PAUSE 실패) "모름"이다(12-03과 같다).
- 주기 놓침을 무엇으로 셀지는 기존 문서가 주문 판에 대해 정하지 않았다. 구간 판 계획(`docs/mppi_delay_comp_real_plan_2026-12-03.md` 4.1절 3번)은 구간 창 안 경고만 controller별로 세자고 했고 그것도 정할 것으로 남아 있다. 12-03 README는 주문 판 · C1 · C2를 launch 로그 전체 줄 수로 적었다. 두 셈을 모두 적는다: (가) launch 로그 전체의 "Control loop missed its desired rate" 줄 수, (나) `G`(5번은 RPP)가 모는 Nav2 goal 구간 창 안의 줄 수. 판정에 어느 쪽을 쓸지는 판 전에 사용자가 정한다(7절 7번). 비교 대상은 같은 조건의 RPP 판(5번)이다. 1 · 2번에는 같은 조건의 RPP 판이 없어 이 항목은 "견줄 RPP 없음"으로 적는다.
- 판정 밖 기록: 보드 CPU 평균 · p95와 프로세스별 CPU(`top_avg.py`, 창은 run 로그의 "관제 시작"부터 Ctrl+C 앞까지), 몰림 초 수, 온도 · `throttled`.

## 4. 멈추는 조건 (원본 그대로)

- 쓰로틀 비트(`vcgencmd get_throttled`의 아래 4비트)가 켜지면 판을 멈춘다.
- `OVER_SLOW_STOP=1`이면 launch 로그에 50 ms 넘는 창 줄이 새로 보일 때 판을 멈춘다.
- 감시가 로봇 답을 세 번 잇달아 받지 못하면 멈춘다.
- 접촉 · 이상한 움직임은 사람이 Ctrl+C로 멈춘다.

## 5. 사본에서 바꾼 것과 가짜 실행 확인

- 저장소 자리(`REPO`): 폴더 깊이가 하나 줄어 `../../../..`로 바꿨다. `g_valid.py`는 원본이 이 브랜치에 없어 `scripts/`에 사본을 두었다(`bagio.py`와 함께, 원본 `642a6ac2`. `g_valid.py`는 `bagio.py`를 찾는 자리 한 줄만 바꿈).
- 새 옵션 둘. 둘 다 기본값이면 원본과 같다.
  - `BAG_LEAN`(기본 0): 1이면 로봇 bag을 `BAG_MPPI_G=1 BAG_LEAN=1 ./bag_record.sh`로 켠다(DIAG를 주지 않는다). `BAG=1`이어야 한다. 로봇 `bag_record.sh`에 `BAG_LEAN`이 없으면 시작 전에 멈춘다.
  - `CPU_LOG`(기본 1): 0이면 로봇에서 `cpu_log.py`를 켜지도, 끄지도, 가져오지도 않는다. `top`은 그대로다.
  - 기본값이 아닌 옵션이 있으면 시작 줄 뒤에 "CPU 옵션: ..." 한 줄을 남긴다.
- 확인(가짜 실행, ssh 없음):
  - 원본과 사본을 `DRY=1`로 돌려 경로만 바꿔 견줬다. 옵션 없음 · `RVIZ=0` · `BAG=0` · `CTL=RPP` · `OVER_SLOW_STOP=0`에서 출력이 같다. `SSH_MUX=1` · `WATCH_S=7`은 "CPU 옵션" 한 줄만 더해진다.
  - 시험 `results/2026-12-04/cpu_trim/scripts/test_order_g.py`(11개): 옵션 없음의 로봇 명령이 원본 목록과 같음, `BAG_LEAN=1`은 bag 시작 줄만, `CPU_LOG=0`은 `cpu_log.py` 줄만 바뀜, 나쁜 값은 아무것도 보내기 전에 거절, 감시 · 멈춤 코드(`stop_run` · `health_watch`)가 원본과 한 글자도 다르지 않음(sha256).
  - 원본에서 물려받은 것: `DRY=1`도 끝날 때 PC의 `runs/.fleet_<TAG>.pid`를 지운다. 같은 TAG로 진짜 판이 도는 중에는 미리 보기를 돌리지 않는다.
  - `bag_record.sh`의 `BAG_LEAN`: `tools/test/test_bag_record.py`에 시험 6개를 더했다(옵션 없음 · 0 · 빈 값은 녹화 명령이 그대로, 1은 `scan` · `particle_cloud`만 빠짐, 나쁜 값 거절).
  - 사본 `g_valid.py`와 이 브랜치 `timing_report.py`를 C1 bag에 돌려 README 7절 값(호출 335, p50 11.82 · p95 26.36 · 최대 62.04 ms, 초과 1, 요약 줄 없음)과 같음을 확인했다.

## 6. 로봇에서만 바꿀 수 있는 후보 (계획만. 사용자가 정함)

바꾸기 전에 `docs/robot_cpu_check_2026-12-04.md`의 확인을 먼저 한다.

| 후보 | 바꾸는 법 | 되돌리는 법 | 잃을 수 있는 것 |
|---|---|---|---|
| `joint_state_publisher` | (가) 로봇 `~/pinky_pro`의 `upload_robot.launch.py`에서 `jsp_node`를 빼고 그 패키지를 다시 빌드. (나) 우리 launch에 제조사 bringup 내용을 옮겨 적고 그 노드만 뺀 옵션을 새로 만든다(이 브랜치에는 넣지 않았다) | (가) 파일을 되돌리고 다시 빌드. (나) 옵션을 주지 않는다 | 바퀴 · 캐스터 링크 TF. 우리 코드는 쓰지 않는다(`docs/cpu_trim_usage_2026-12-04.md` 2절). 제조사 도구가 쓰는지는 로봇 확인 3절 |
| 데스크톱 세션 | `sudo systemctl set-default multi-user.target` 뒤 재부팅 | `sudo systemctl set-default graphical.target` 뒤 재부팅 | 로봇 화면의 바탕화면. 화면에 무엇을 띄우는 제조사 프로그램이 데스크톱에 기대는지는 로봇 확인 1 · 5절 |
| `bluetoothd` | `sudo systemctl disable --now bluetooth` | `sudo systemctl enable --now bluetooth` | 블루투스 기기(쓰는지 사용자 확인) |

- 바꾸면 그 날 판 기록(README)에 무엇을 언제 바꿨는지 적는다. 세 대 판이나 다른 시험 전에 되돌릴지도 정한다.

## 7. 정할 것

1. `OVER_SLOW_STOP`: 12-04 판도 0(끝까지 돌고 초과 수를 센다)으로 할지, 기본 1(첫 초과에 멈춤)로 할지.
2. 판 수: 조건마다 2판(2절)으로 할지. 두 판 모두 기준 안이어야 그 조건을 "기준 안"으로 적을지.
3. `BAG_LEAN=1`을 쓰려면 이 브랜치의 `tools/real_pode`를 pode2에 배포해야 한다. 바뀐 로봇 파일은 `bag_record.sh` 하나다(옵션을 주지 않으면 동작이 같다). 배포하지 않으면 3 ~ 5번을 `BAG=0`으로 돌지.
4. `CPU_LOG=0`으로 스레드별 CPU 기록을 잃어도 되는지(`top`의 프로세스별 기록은 남는다).
5. 6절의 로봇 쪽 후보를 바꿀지, 바꾼다면 어느 것을 언제.
6. 5번 RPP 판을 돌지. 돌지 않으면 주기 놓침 항목은 "견줄 RPP 없음"이다.
7. 주기 놓침 판정에 3절의 (가) 판 전체 수와 (나) 구간 창 안 수 가운데 어느 것을 쓸지.
