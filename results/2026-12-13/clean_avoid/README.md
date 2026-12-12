# clean_avoid Gazebo 판 (2026-12-13)

청소 로봇(pode3)이 청소 줄 위 물체 앞에서 멈추고, 같은 줄의 너머 빈 자리로 돌아가 줄을 잇거나, 빈 자리가 없으면 남은 줄을 건너뛰는지 본다.
관제 기능은 `clean_avoid`(fleet_core `traffic/zone/cleaning.py`, 다른 세션이 쓰는 중)이고, 이 폴더는 판 도구와 판 전 기준만 담는다.

## 1. 판 전 기준 (초안)

### 1.1 설정

- 코드: `clean_avoid`가 들어간 빌드(`CA_INSTALL`). 설치본 `fleet_params.yaml`에 `clean_avoid` 키가 없으면 실행기가 판을 시작하지 않는다.
- 기능 수치(창 1이 판 전에 정함, `fleet_params.yaml` 기본값 그대로): 앞 검사 `clean_avoid_look_m` 0.20 m(로봇 중심에서 다리를 따라), 몸 자리 반지름 `footprint_radius_m` 0.085 m, 너머 빈자리 여유 `clean_avoid_margin_m` 0.03 m, 비용 지도 나이 상한 `clean_avoid_map_age_s` 3.0 s, `clean_stuck_on_refusal` false(거절 사건 `CLEAN_LEG_REFUSED`는 늘 남음). 다른 로봇 둘레 `near_m` 0.30 m 안의 칸과 청소 계획의 바닥(청소 격자 빈칸) 밖 칸은 장애물로 보지 않는다. 멈출 때 몸 앞면과 물체 사이는 계산으로 약 0.25 m에서 멈춤 지연(보고 · 취소 약 0.3 s × 0.1 m/s)을 뺀 0.2 m 안팎으로 본다(기록만).
- 관제 파라미터: 설치본 `fleet_params.yaml`의 사본에서 네 키만 바꾼다. `clean_avoid: true`, `clean_edge_every: 1`, `clean_edge_corner_radius_m: 0.12`, `clean_max_laps: 1`. 실행기가 진짜 `load_params`로 읽어 다른 키가 바뀌지 않았는지 본다.
- 실물 월요일 값(`fleet_params_real.yaml`, 키트 `fleet_params.sh`)과 다른 점은 바꾸지 않았다. 실물 파일은 `battery_low_pct` 20(시뮬 0), `dock_front` false(시뮬 true), `swap_timeout_by_arm`(arm_ship 120 s)이 있고 `clean_edge_corner_radius_m` 키가 없다. 실물 키트는 `clean_max_laps`를 1로 쓰고, 가장자리 바퀴와 원호는 환경 변수를 줄 때만 쓴다.
- 청소 장면 launch: `layout:=v7 monitor:=false sim_dock_stub:=true cleaners:=pode3 gui:=false rviz:=none fleet_record:=true cleaner_follow_wall:=false cleaner_plan_keep:=false`, 시나리오 `v7_cleaner_alone.yaml`(pode3 혼자 P-1에서 출발, 주문 없음).
- 판 끝: `CLEAN_LAPS_END` 3 s 뒤, 또는 시뮬 900 s. bag에 `/central/events`, `/pode3/sim/truth`(참 자세), state, cmd_vel, odom, plan, global costmap, scan을 적는다.
- H4 장면: 운반 pode1 · pode2와 청소 pode3, `scenario:=gz_v7`(주문 8건), 같은 네 키의 사본, `cleaner_plan_keep:=false`. 그 밖은 12-11 `run_h4.sh`와 같다.

#### 알려진 한계

- clean_avoid는 청소 격자 바닥 위의 치명 칸만 장애물로 본다. 청소 격자 바닥은 로봇 중심이 설 수 있는 칸으로, 벽 · 진열대 · 금지 구역에서 0.113 m 깎아 낸 곳이다. 그래서 물체가 통째로 그 깎인 띠 안에 있으면 clean_avoid는 그것을 보지 않는다. 그런 물체는 Nav2 자체의 충돌 검사와 지금의 BLOCKED 흐름이 맡는다.
- 다른 로봇에서 `near_m` 0.30 m 안의 칸은 장애물로 보지 않는다.
- 비용 지도가 없거나 받은 지 3 s가 넘었으면 clean_avoid는 아무것도 하지 않고 예전 동작을 따른다.
- 돌아가는 다리의 쥐기 검사는 지금의 우회(detour)와 같이 복귀점까지 곧은 선을 본다. Nav2가 실제로 짜는 경로를 보지는 않는다.

### 1.2 장면

물체는 첫 `CLEAN_LAP_START` 뒤, 청소 로봇 중심이 물체 중심에서 0.25 m 밖일 때 놓고 판 동안 치우지 않는다. 높이는 0.25 m(라이다보다 높다).
물체 크기는 장면 표(`ca_scenes.py`)에만 있다. 줄 번호는 사건 문구 `line k`와 같고 0부터 센다(fleet_core `coverage.make_plan(v7)`).

| 장면 | 물체 | 중심 · 크기 | 줄 | 기대 |
|---|---|---|---|---|
| S1 | 상자 | (0.40, 0.28), 0.08 x 0.08 | 줄 0: (0.1375, 0.3125) → (0.5875, 0.3125), 동쪽, 서쪽 홀 | 상자 앞에서 멈추고 너머로 돌아가 줄 0을 잇는다 |
| S2 | 카트 | (1.413, 0.638), 0.12 x 0.10 | 줄 6: (1.1625, 0.6375) → (1.6625, 0.6375), 동쪽, 가운데 통로 | 카트 앞에서 멈추고 남쪽 틈으로 돌아가 줄 6을 잇는다 |
| S3 | 판자 | (0.49, 0.28), 0.12 x 0.08 | 줄 0 | 판자 앞에서 멈추고 줄 끝까지 건너뛴다. 바퀴 끝에 한 번 더 보고 그래도 막혀 포기한다 |

자리를 고른 까닭:

- S1: 서쪽 홀은 탁 트였다. 상자(x 0.36 ~ 0.44, y 0.24 ~ 0.32)는 줄 0만 막는다. clean_avoid는 줄 중심에서 원(몸 반지름 0.085 + 칸 반)으로 몸 자리를 보므로, 줄 1(y 0.4125)에서 상자 위 칸까지 0.0975 m라 줄 1은 막히지 않는다. 너머 빈자리(몸 반지름 + 여유 0.03 안에 치명 칸 없음)는 줄 위 약 (0.565, 0.3125)이고 남은 줄은 약 0.02 m다. 놓기 틈 0.25 m를 지키려고 더 서쪽에 두지 않았다(나가는 길 (0.12, 0.24)에서 0.28 m, 줄 시작에서 0.26 m). 줄 시작에서 상자 앞면까지 0.22 m라 줄을 시작하자마자 멈출 수 있다.
- S2: 12-09 boxq와 12-10 cartq의 카트와 같은 자리, 같은 크기다. 카트 아래 면과 남쪽 진열대(동) 위 면 사이 틈은 0.184 m라 몸 폭 0.112가 지난다. 위쪽 틈 0.066 m는 못 지난다. 너머 빈 자리는 1.473 + 0.076 = 1.549로, 줄 끝 1.6625 안에 있다. 카트는 줄 7의 몸 띠와 0.005 m 겹쳐서 줄 7에서도 멈출 수 있다. 줄 7 쪽은 판정하지 않고 적기만 한다.
- S3: 판자(x 0.43 ~ 0.55, y 0.24 ~ 0.32)는 줄 0 끝까지 막는다. 판자 동쪽 면 0.55에 0.12(몸 반지름 + 여유 + 칸 반)를 더하면 줄 끝 0.5875를 넘어 너머 빈자리가 없다. 줄 0만 막는다.
- 위 세 장면에서 어느 줄이 막히고 너머 빈자리가 어디인지는 창 1이 기능 코드(`clean_avoid.py`)와 v7 청소 계획, 0.01 m 비용 지도 꼴로 판 전에 계산했다(S1 줄 0 빈자리 s 0.428, S2 줄 6 빈자리 s 0.443 · 줄 7도 막힘, S3 줄 0 빈자리 없음).
- 쥐기 규칙이 판정 대상이 되지 않게, 물체와 멈출 자리(물체 앞 0.25 m)를 공유 구역이 아닌 지점에서 0.25 m 밖에 두었다. 그 지점은 W, W_F, O, O_F, W_X, O_X이고, O_IN도 함께 본다. 물체에서 가장 가까운 것은 S1 · S3와 O_IN 0.28 m, S2 카트와 W_X 0.37 m다. S2에서 멈출 자리는 약 (1.18, 0.637), 너머 자리는 약 (1.56, 0.637)이고 W_F와 0.32 m 떨어진다.
- 가장자리 바퀴 경로와의 거리(물체 사각형에서 경로 중심까지): S1은 서쪽 벽 다리와 0.24 m, S3은 남쪽 벽 다리 끝점 (0.6875, 0.1375)과 0.19 m, S2는 0.45 m 넘게 떨어진다.
- 이 값은 `test_ca_judge.py`의 장면 시험이 실제 v7 청소 계획으로 다시 확인한다.

### 1.3 청소 장면 항목 (판마다, `ca_judge.py`)

모두 지켜야 그 판이 합격이다.

- a. 접촉 0: 판 전체에서 pode3의 참 자세 발자국과 놓인 물체, 진열대, 벽 사이 최소 틈이 0보다 크다. 발자국은 lap 도구와 같은 `fleet_core.coverage.FOOTPRINT`다. 물체를 놓은 때부터 판 끝까지(첫 표본 앞 틈도 포함) 참 자세 간격이 0.5 s를 넘으면 판정하지 못한다. 이 비교는 반올림하지 않은 값으로 한다.
- b. 물체 앞 정지: 물체의 줄에 `CLEAN_AVOID_STOP`이 물체와 닿기 전에 있다. 그 사건의 lethal 점은 물체에서 0.10 m 안이어야 한다. 그 순간 몸과 물체의 틈은 0보다 크다.
- c. 같은 줄 잇기(S1, S2): 그 줄의 `CLEAN_AVOID_AROUND` 뒤에 `CLEAN_SENT line k`가 있고, 그 뒤에 `CLEAN_LINE_DONE line k`가 있다. 그 `CLEAN_SENT`부터 그 `CLEAN_LINE_DONE`까지의 참 자세 가운데, 중심이 줄 위(옆으로 0.05 m 안)에 있으면서 물체 너머 면에 몸 뒤 길이 0.076을 더한 곳보다 줄 방향으로 더 나간 표본이 하나 이상 있다. 돌아가는 다리 동안(`CLEAN_AVOID_AROUND` ~ `CLEAN_SENT`) 지난 것은 세지 않는다. 돌아가는 다리는 너머 면에서 약 0.12 m 나간 복귀점에서 끝나므로, 다시 보낸 줄 다리는 그 복귀점부터 줄 위를 달린다.
- d. 건너뛴 구간(S3): 물체 줄에 `CLEAN_AVOID_GAP`이 있다. 기록된 건너뛴 구간마다 같은 구간의 `CLEAN_AVOID_RETRY`가 정확히 하나 있고, 그것은 그 구간의 첫 `CLEAN_AVOID_GAP` 뒤에 있다. 또 같은 구간의 `CLEAN_SKIPPED`가 정확히 하나 있고, 그것은 그 `CLEAN_AVOID_RETRY` 뒤에 있다. `CLEAN_AVOID_RETRY`가 `CLEAN_AVOID_GAP`보다 앞서거나 `CLEAN_SKIPPED`가 둘 이상이면 못 지킨 것이다. 구간은 줄 번호와 두 끝 좌표로 맞추고(0.002 m 안), 같은 구간의 `CLEAN_AVOID_GAP`이 여러 번 나와도 한 구간으로 센다.
- e. `CLEAN_LAPS_END`가 있다.
- f. `CLEAN_LAP_START`부터 `CLEAN_LAPS_END`까지, pode3 사건 없이 10 s 넘게 선 일이 없다. 선 것은 참 속도 0.01 m/s 아래이고 yaw 속도 0.05 rad/s 아래인 것이다.
- g. `CLEAN_STUCK`이 0이다.
- h. 유효: 실시간 비가 0.9 이상이다. 물체 모델 자세가 기록되고 놓을 자리와 0.01 m 안이다. 판 끝 까닭이 `laps_end` 또는 `limit`이다. MEMSTOP이 없다. 무효 판은 끝 코드 5와 까닭을 낸다.

참 자세 간격이 0.5 s를 넘어 a를 판정하지 못하면 그 판도 끝 코드 5다. 끝 코드는 0 합격, 4 불합격, 5 무효 · 도구 오류 · 판정 못 함이다.

### 1.4 H4 항목 (`h4ca_judge.py`)

- 12-11 `h4_judge.py`의 한 판 기능 항목 여덟을 그대로 쓴다: 만남 접촉 0, 만남 틈 0.034 m 초과, 출고 8/8, `CLEAN_STUCK` 0, 벽 · 진열대 틈 0 초과, 판 전체 로봇 사이 접촉 0, 모든 로봇 IDLE, pode_fsm 죽음 0.
- 도크 D1 ~ D3(`team_dev_sync/g4/dock_check.py`): 앞 자리에서 들어감, 도크 실패 0, WORK · OUTBOUND 도킹 각 8 이상.
- 막힘: 청소 로봇이 O_IN 앞에 선 시간이 191.6 s 이하다. `h4_judge.py`에는 이 항목이 없어서(세 판 합 274.5 s 시간 항목뿐) `h4ca_judge.py`가 같은 값 `cleaner_o_in_s`로 더했다. team_dev_sync `g4_judge.py`와 같은 비교다. 이 값은 시뮬 245 s까지만 센다.
- 청소 로봇 a(벽 · 진열대 틈 0 초과, 놓는 물체 없음), e(`CLEAN_LAPS_END`), g(`CLEAN_STUCK` 0)를 더한다. a의 참 자세 간격은 `CLEAN_LAP_START`부터 판 끝까지 본다.
- 청소 로봇 f(알리지 않은 섬 0): `CLEAN_LAP_START`부터 `CLEAN_LAPS_END`까지 pode3 사건 없이 10 s 넘게 선 구간마다, 그 구간이 시작하기 직전(0.5 s 여유) 마지막 pode3 사건을 본다. 그 사건이 기다림을 알린 사건(`CLEAN_LINE_WAIT`, `CLEAN_LINE_DEFERRED`, `CLEAN_AT_HOME`, `CLEAN_YIELD`)이 아닌 구간이 하나도 없어야 한다. H4에는 운반 로봇을 기다리는 설계된 기다림이 있어서, 청소 장면의 f를 그대로 쓰면 정상 동작에도 걸린다. 12-12 `s1212h4b` 3_on(합격 판)에서는 사건 없이 10 s 넘게 선 구간이 5번 나왔고, 모두 그런 사건 뒤였다(줄 기다림 20 s 세 번, 집 기다림, 비켜 선 뒤 멈춤 14.5 s). 알린 기다림까지 센 구간 수는 적기만 한다.
- 시간 항목(O_IN 앞 합 274.5 s)은 적기만 한다.

### 1.5 합격

- 10판이 모두 합격해야 한다: S1 3판, S2 3판, S3 3판, H4 1판.
- 무효 판(끝 코드 5)은 폴더를 옮기고 같은 번호로 다시 돈다. 불합격으로 세지 않는다.
- 시간 값(바퀴 시간, O_IN 앞 합)은 적기만 한다.

## 2. 도구

| 파일 | 하는 일 |
|---|---|
| `ca_scenes.py` | 장면 표(물체 자리 · 크기 · 줄), 관제 네 키, launch 인자 |
| `v7_cleaner_alone.yaml` | 12-11 lap 도구의 청소 로봇 혼자 시나리오 사본 |
| `ca_mover.py` | 물체 놓기(Gazebo `create`)와 판 끝(`CLEAN_LAPS_END` 3 s 뒤 또는 시뮬 900 s), `ca_mover.jsonl` |
| `run_ca.sh` | 청소 장면 한 판. `CA_INSTALL=<install> bash run_ca.sh <s1/s2/s3> <번호> <도메인>`, 판 폴더 `~/gz_runs/ca1213/<장면>_<번호>` |
| `run_h4_ca.sh` | H4 한 판. `CA_INSTALL=<install> bash run_h4_ca.sh <번호> <도메인>`, 판 폴더 `~/gz_runs/ca1213/h4/<번호>_on` |
| `ca_lib.sh` | 두 실행기의 공통 함수(잠금, ROS 환경, precheck, 파라미터 사본, 끄기) |
| `stop_ca.sh` | 판을 밖에서 멈춤. 저장한 PID가 이 판 것인지 먼저 본다. 실행기에 TERM을 보내고 90 s 기다린다. 그래도 살아 있으면 launch, bag, mover를 먼저 끄고 실행기를 KILL한다. 끝으로 그 도메인에 남은 bag · launch · gz sim을 PID와 명령 줄을 찍고 끈다 |
| `ca_judge.py` · `h4ca_judge.py` | 판 하나 판정, JSON 한 줄, 끝 코드 0 · 4 · 5 |
| `test_ca_judge.py` | 만든 자료로 판정 시험, 실제 v7 계획으로 장면 자리 시험(ROS 없이) |

- 실행기는 판마다 무거운 작업 잠금(`~/ros2camp/.heavy_run.lock`)을 스스로 쥐고(기다림, `CA_LOCK_WAIT_S`로 상한) 판 끝에 놓는다. 판 폴더는 잠금을 쥐기 전에 `-p` 없는 `mkdir`로 만들고, 이미 있으면 시작하지 않는다. 실행기는 판을 다시 띄우지 않는다.
- 도메인은 70 ~ 99만 받고, 판 앞에 그 도메인이 비었는지 본다. 다른 세션이 86, 87, 92를 쓰니 겹치지 않게 고른다.
- `DRY_RUN=1`이면 판 폴더, launch 명령, bag 토픽, 물체 계획만 찍는다.
