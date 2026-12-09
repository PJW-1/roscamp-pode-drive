# 회전 안전 · 넓힌 앞길 검사 Gazebo 판 전 기준 (2026-12-10, 집 PC)

판을 돌리기 전에 이 문서를 커밋한다. 결과를 본 뒤에는 이 기준을 바꾸지 않는다. 바꿔야 할 일이 생기면 결과 문서에 따로 적고, 이 문서는 그대로 둔다.

## 1. 무엇을 보나

- 코드: 브랜치 `feat/rotate-safe-2026-12-10`. 설계는 `docs/rotate_safe_design_2026-12-10.md`(16절 코드 검토 반영까지)다.
- A 회전 안전(`rotate_guard`)과 B 넓힌 앞길 검사(`ahead_all_legs`)를 켰을 때, 카트 옆에서 제자리로 돌다 닿는 일(12-09 `boxq_2` −6.6 mm, `boxq_5` −3.9 mm)이 없어지는지 본다. 거짓 BLOCKED이 늘지 않는지도 본다.
- 청소 관제 코드(C)는 바꾸지 않는다. 12-09 고침 3 값(`clean_box_skip` · `clean_box_nav` · `clean_box_retry` · `clean_box_stuck_max` 3 · `clean_box_nav_quit`)을 그대로 쓴다. 각 스위치가 몇 번 켜지는지 세어 적기만 한다.

## 2. 빌드

| 이름 | 커밋 | 쓰는 칸 |
|---|---|---|
| `base` | `eff4883f`(분기점, `feat/cleaner-simplify-2026-12-09` 끝) | `lap_main` |
| `new` | 이 문서를 넣은 커밋(그 커밋의 코드) | 그 밖 모두 |

빌드는 `scripts/build_ws.sh`(git archive로 커밋 트리만 꺼내 `colcon build --symlink-install`)로 한다. 판 폴더 `run_meta.txt`에 도구 커밋을 적는다.

## 3. 칸

모든 청소 장면은 12-09와 같은 관제 공통 값(`clean_max_laps` 1, `clean_edge_every` 0)과 launch 값(`scenes.launch_args("lapm")`: v7, 청소 로봇 pode3, `cleaner_follow_wall` true)을 쓴다. 카트는 0.12 × 0.10 × 0.25 m(x가 긴 쪽)이고, 판 동안 치우지 않는다.

| 차례 | 칸 | 장면 · 카트 중심 | 빌드 | 덮어쓰기 | 판 수 |
|---|---|---|---|---|---|
| ① | `cartq_new` | 청소 혼자, 카트 지금 자리(12-09 `boxq`와 같음) (1.413, 0.638) | new | 아래 "청소 new" | 5 |
| ② | `lap_new` | 청소 혼자, 카트 없음 | new | 청소 new | 5 |
| ② | `lap_off` | 같음 | new | 청소 new에서 pode_fsm 덮어쓰기만 뺌 | 3 |
| ② | `lap_main` | 같음 | base | 없음(main 값, 12-09 `lapm`과 같음) | 3 |
| ③ | `tfix_new` | 운반 pode1 · pode2, 주문 2건, 카트 (1.20, 0.882) 급행 차선(W_X → O_X 고정 경로) 가운데, 판 처음에 놓음 | new | 아래 "운반 new" | 5 |
| ④ | `tnav_new` | 운반 같음, 카트 (0.86, 0.1375): E-3 → Q2 Nav2 다리가 카트와 남쪽 진열대(서) 사이 0.1765 m 통로를 지나야 함 | new | 운반 new | 5 |
| ⑤ (가) | `cartw_new` | 청소 혼자, 카트 (0.375, 0.4875) 서쪽 홀 가운데 줄 2 위(가장 가까운 고체까지 0.271 m) | new | 청소 new | 5 |
| ⑤ (나) | `cartn_new` | 청소 혼자, 카트 (0.86, 0.1375) 줄 12 위, 남쪽 진열대(서)와 0.1765 m 틈 | new | 청소 new | 5 |

- 청소 new: 관제 `clean_box_skip=true clean_box_nav=true clean_box_retry=true clean_box_stuck_max=3 clean_box_nav_quit=true`(12-09 고침 3과 같음), launch `cleaner_ahead_stop:=true cleaner_ahead_footprint:=true`, pode_fsm `fsm_set:="rotate_guard=true ahead_all_legs=true"`.
- 운반 new: pode_fsm `fsm_set:="rotate_guard=true ahead_stop=true ahead_footprint=true ahead_all_legs=true"`(모든 로봇). 운반 로봇은 지금 앞길 정지가 꺼져 있으므로, B를 쓰려면 앞길 정지와 몸 모양 검사를 함께 켠다. 관제 값은 바꾸지 않는다.
- pode_fsm 그 밖의 값(여유 0.005 m, 각 넓힘 0.15 rad, 옮기기 상한 0.20 m, 옮기기 횟수 3, 빼는 목록 `W O P-1 P-2 P-3`)은 기본값을 쓴다.
- 장면 좌표와 틈 계산은 `scripts/scenes.py` 주석에 있다. 실행은 `scripts/run_all.sh <커밋>`이 차례대로 `scripts/run_cell.sh`를 부른다.

## 4. 판정(판 하나)

`scripts/rs_judge.py`로 판정한다. 셈은 12-09 `ahead_judge.py`와 같다(F1 ~ F5 · L1 · L2 바탕).

| 항목 | 내용 | 12-09 대응 |
|---|---|---|
| V 유효 | 실시간 비 ≥ 0.9. 카트 장면은 카트 모델 자세 기록이 있고 0.01 m 안 | 같음 |
| R1 접촉 0(가장 중요) | 카트가 놓인 동안 판정 로봇 참 자세 발자국과 카트 사이 몸 틈 > 0, 모서리가 몸 안에 들지 않음 | F1 |
| R2 카트 앞 BLOCKED | 놓인 뒤 BLOCKED 진입 중 몸 틈 0 초과 0.25 m 이하가 하나라도 있음. `cartq` · `cartw` · `cartn` · `tfix`만 판정, `tnav`는 적기만 | F2 |
| R3 거짓 BLOCKED 0 | 카트에서 0.25 m 밖이고 다른 판정 로봇과 몸 틈 0.25 m 밖인 BLOCKED 진입 0 | L1 |
| R4 끝남 | 청소: 첫 `CLEAN_LAP_DONE`이 시뮬 900 s 안(남은 줄 끝까지). 운반(`tfix` · `tnav`): `ORDER_SHIPPED` 2건이 900 s 안. `tfix`는 카트가 급행 차선을 다 막아 관제가 길을 바꾸지 못하면 R4가 깨질 수 있다. 그래도 판정 항목으로 둔다(기준을 느슨하게 하지 않음) | F4 · L2 |
| R5 갇힘 0 | `CLEAN_STUCK` 0(청소), 판정 로봇 ERROR 진입 0 | F5 |

판 하나는 판정하는 항목이 모두 합격이면 합격이다. 깨진 항목이 하나라도 있으면 불합격이다(판정하지 못한 항목이 함께 있어도). 깨진 항목은 없고 자료가 모자라 판정하지 못한 항목이 있으면 "판정 못 함"이다(`rs_judge.py`와 같은 차례).

## 5. 칸 합격

- ①, ③, ④, ⑤ 각 칸: 유효 판이 3개 이상이고 모두 합격. 같은 항목이 두 판 깨져 일찍 멈춘 칸은 불합격이다. 유효 판이 3개 미만이면(일찍 멈춤이 아닌데) 그 칸은 "판정 못 함"이다.
- `lap_new`도 유효 판 3개 이상이 필요하다(아래 덮음 비교와 함께).
- ② `lap_new`: 유효 판 5개가 모두 합격(R3 · R4 · R5)이고, 참 덮음 평균이 `lap_off` 평균 − 0.005 이상이며 `lap_main` 평균 − 0.005 이상. 0.005는 12-09 G-LQ에 판 전에 넣은 허용 오차와 같다. 두 비교를 따로 적는다: `lap_off` 비교는 A · B만의 영향, `lap_main` 비교는 main 대비 회귀(고침 3 값의 영향 포함, 12-09 `lapq`는 이 비교에서 0.0055 모자랐다)다. `lap_off` · `lap_main`의 판은 R3 · R4 · R5를 판정해 적기만 한다.
- 덮음 평균은 칸의 유효 판 중 참 덮음이 있는 판으로 낸다. 비교하는 칸에 그런 판이 2개 미만이면 그 비교는 "판정 못 함"이고, `lap_new` 칸도 합격으로 치지 않는다.
- 칸 합격은 판정 도구가 내지 않는다. 결과 문서에서 `analysis_<칸>.jsonl`로 셈하고, 셈한 코드를 결과 폴더에 함께 넣는다.
- 12-09 F3("줄 6 · 7만 못 닦음")은 이번 칸 합격에 넣지 않는다. 계획이 정한 판정 목록(접촉 0, 상자 앞 BLOCKED, 남은 줄 끝까지, 갇힘 0, 거짓 BLOCKED 0, 덮음)에 없기 때문이다. 대신 못 닦은 줄 수와 이름을 결과에 적는다.

## 6. 멈춤 · 무효 규칙

- 무효 판(실시간 비 < 0.9)은 같은 이름으로 두 번까지 다시 돈다(`run_cell.sh`, 12-09와 같음). 카트 자세 기록이 없거나 어긋난 판은 12-09처럼 준비 실패로 보고 다시 돈다. 칸이 끝났을 때 그 칸의 무효 판이 세 개 이상이면 실시간 비가 계속 낮은 것으로 보고, 다음 칸으로 가지 않고 큐 전체를 멈추고 보고한다(`run_all.sh`의 `STOP_ALL`). 끝까지 돈 큐만 `QUEUE_DONE`(칸 끝 코드 목록)을 남긴다.
- `run_all.sh`는 `base` 빌드가 `eff4883f`인지 확인하고, 아니면 판을 돌지 않는다.
- `new` 칸에서 같은 항목이 두 판 깨지면 그 칸을 멈추고 다음 칸으로 간다(`rs_judge.py --early`, `STOP_<칸>` 표지).
- 무거운 작업 잠금(`~/ros2camp/.heavy_run.lock`) 안에서만 빌드 · 판을 돈다. Gazebo는 한 번에 하나다. ROS 도메인 74, `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, 판마다 고유 `GZ_PARTITION`.

## 7. 적기만 하는 것

- `ROTATE_GUARD` 줄 수(`kind=` 값별, 로봇별), 옮긴 거리 합(`d=`의 절댓값 합), `kind=no_spot` 수, `kind=no_costmap` · `kind=no_plan` 수.
- 넓힌 앞길 정지 `AHEAD_STOP leg=..` 줄 수(다리별).
- 청소 스위치 표지 수(관제 사건): `CLEAN_LINE_UNCLEANED` · `CLEAN_BOX_BACKUP`(clean_box_skip), `CLEAN_SENT line_nav`(clean_box_nav), `CLEAN_LINE_RETRY_LATER` · `CLEAN_LINE_RETRY`(clean_box_retry), `CLEAN_BOX_GIVE_UP`(clean_box_stuck_max), `CLEAN_NAV_QUIT`(clean_box_nav_quit). A · B를 켠 뒤에도 켜지는지를 12-09 `boxq` 기록(`results/2026-12-09/cleaner_simplify_gz/stage1c.md`)과 나란히 표로 남긴다. 스위치는 지우지 않는다.
- 최소 몸 틈, BLOCKED 진입 목록, 출고 수, 바퀴 시간, 참 덮음, 못 닦은 줄.
- Pi 4 계산량: 판에서는 재지 않는다. 회전 영역 질의 1회와 자리 찾기 1회의 PC 시간(단위 시험 `test_sweep.py`의 계산 비용 시험)을 적고, Pi 4 값은 추정으로 표시한다.

## 8. 결과물

- `results/2026-12-10/rotate_safe_gz/README.md` 맨 위에 아침에 볼 한 줄 요약(된 것, 남은 것), 칸별 판정 표, 스위치 표, 대표 궤적 그림(`boxq_2` · `boxq_5`와 나란히).
- 판 원자료는 WSL `~/gz_runs/rs1210/`에 두고, 판정 기록(`analysis_*.jsonl`, `judge_*.txt`)과 그림만 저장소에 넣는다.
