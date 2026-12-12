# cartq 옛 길 확인: 청소 로봇 길 유지 끔 3판 (사용자 12-12 20:10 지시, 잠금 4번)

이 파일의 1절은 판을 돌기 전에 커밋한다. 결과를 본 뒤 1절을 바꾸지 않는다. 결과는 2절 이후에 더한다.

## 1. 판 전 기준

### 1.1 무엇을 보나

- 12-12 낮 다시 보기(`feat/rotate-safe-2026-12-10` 6ea4bd329, `results/2026-12-12/cartq_view/README.md`)에서 바퀴 끝 7번 줄 재시도(Nav2 goal) 때 길 유지 노드(`pode_plan_keep`)가
  56초 전 같은 목표로 지켜 둔 옛 길을 돌려줬다. 청소 로봇은 그 길로 가다 동쪽 진열대 남서 모서리에 부딪혔고(다섯 판 모두), AMCL 방향이 39 ~ 78° 어긋나 세 판은 맴돌았다.
- 고침은 청소 로봇에만 길 유지를 끄는 것이다(시뮬 `gz.launch.py cleaner_plan_keep:=false`, 실물 `robots.sh`가 청소 로봇에 `PLAN_KEEP=0`). release-b에는 들어갔지만 이 장면에서 고쳐졌는지는 아직 보지 않았다.
- 이 판은 낮 다시 보기와 같은 빌드 · 같은 덮어쓰기에 그 커밋들만 얹어, 같은 장면을 3판 돈다.

### 1.2 판 트리와 빌드

- 브랜치 `exp/cartq-nokeep-1212` = 8ea8c7d27(낮 다시 보기 빌드 `~/gg_build/rs1210/new1211`과 같은 커밋) 위에 아래 다섯 커밋을 `git cherry-pick -x`로 얹었다. 그 밖의 차이는 없다.

  | 여기 커밋 | 원래 커밋(`fix/clean-tuck-clear-1212`) | 내용 | Gazebo 판에 쓰이나 |
  |---|---|---|---|
  | 57d14211b | 4af6ae9ad | 시뮬 `gz.launch.py` `cleaner_plan_keep` 인자, `stand_in_node.py` `plan_keep_skip`, 시험 | 예 |
  | a7a3705d0 | 456f65f52 | 실물 키트 `robots.sh`가 청소 로봇에 `PLAN_KEEP=0`, `conf.sh`, README, `test_robots.sh` | 아니오(실물 키트) |
  | b2644d07c | 79b1141d1 | 실물 `real_pode.launch.py`: 길 유지를 끄면 pode_fsm이 `plan`을 읽음 | 아니오(실물 launch) |
  | 55fb0fb41 | 4237d79c0 | 시뮬 `gz.launch.py`: `nav_bt_xml`과 `cleaner_plan_keep:=false`를 함께 주면 거절 | 예(이 판은 `nav_bt_xml`을 주지 않음) |
  | b18794957 | 959a88d48 | 실물 `real_pode.launch.py`: `plan_keep`을 선언하지 않은 launch도 pode_fsm을 띄움 | 아니오(실물 launch) |

  - 사용자 지시의 c155e4c3은 4af6ae9ad · 456f65f52를 합친 병합 커밋이라 두 커밋을 따로 얹었다. 959a88d48은 79b1141d1의 결함 고침이라 같이 얹었다.
  - 57d14211b는 `sim/fleet_gz_sim/test/test_launch_wiring.py` 한 파일에서 충돌했다. 8ea8c7d27의 앞길 정지 시험과 4af6ae9ad의 길 유지 시험이 같은 자리에 붙어서이고, 둘 다 살렸다(시험 파일만).
- 빌드: `~/gg_build/rs1210/cartq1212/src/install` = b18794957(`SHA` 파일). `build_ws.sh`와 같은 꼴(`git archive` + `colcon build --symlink-install`)이고, 다른 칸이 돌고 있어 `nice -n 15 --parallel-workers 2`로 했다. 22 packages, rc 0.
  이 빌드에서 `fleet_gz_sim` 시험 717 passed(충돌을 푼 시험 파일 포함).
- 이 README · 판정기 · 실행기는 판 트리 뒤에 커밋한다. 제품 코드는 b18794957과 같다.

### 1.3 판 조건

- 실행기 `scripts/run_cartq_nokeep.sh`. 낮 다시 보기 `view_cartq.sh`와 같은 환경 변수(`RS_PLACED=first_model`, `DOMAIN=74`, `FLEET_PARAM_OVERRIDES`, `PODE_FSM_OVERRIDES`,
  `GZ_LAUNCH_EXTRA`의 `cleaner_ahead_stop:=true cleaner_ahead_footprint:=true gui:=true rviz:=pode3`)에 **`cleaner_plan_keep:=false`만 더했다.** 판 도구는 이 트리의 `results/2026-12-10/rotate_safe_gz/scripts/run_cell.sh`이고, 8ea8c7d27과 같다.
- 판마다 `RUNS_DIR`을 따로 쓴다(`~/gz_runs/cqk1212_<1|2|3>/cartq_new_1`). 낮 다시 보기가 판 폴더만 바꿔 `run_cell.sh cartq new 1`을 되돌린 것과 같은 꼴이다.
- 장면: `cartq`(청소 로봇 pode3 혼자, 시나리오 `v7_cleaner_alone.yaml`, 카트 0.12 × 0.1 × 0.25 m를 첫 `CLEAN_LAP_START` 뒤 pode3가 0.35 m 떨어졌을 때 (1.413, 0.638)에 놓고 치우지 않음).
  판 끝은 pode3 `CLEAN_LAPS_END` 뒤 3 s 또는 시뮬 900 s다(`end_watch.py`). 주문은 없다.
- Gazebo 창 · rviz는 낮 다시 보기처럼 켠다(`gui:=true rviz:=pode3`).
- 칸 1(`~/ros2camp/.heavy_run.lock`)은 낮 다시 보기처럼 `run_cell.sh`가 판마다 쥐고 놓는다(`gzrun_lib.sh`는 빈 `HEAVY_LOCK`으로는 실제 판을 돌지 않는다).
  판 사이에 칸이 잠깐 비지만, 다음 차례인 창 3은 창 1 알림 뒤에만 잡기로 했다. 첫 판이 칸을 잡을 때와 셋째 판 뒤 놓을 때 창 2 · 3에 알린다.
- 판 도구의 무효 판 규칙은 그대로다(`rs_judge.py --check`: 실시간 비 < 0.9면 두 번까지 다시, 같은 까닭으로 두 번이면 그 칸 멈춤).
- 멈출 때는 부모 스크립트(`run_cartq_nokeep.sh`)부터 끝낸다. `run_cell.sh`는 끊긴 판을 다시 띄운다(낮 다시 보기 6절).

### 1.4 판정 기준 (3판 모두)

판정 도구 `scripts/cartq_judge.py`. 진열대 · 벽 기하는 창 2 `cleaner_judge.py`(6e19ba134 사본, 이 폴더 `scripts/`)의 `contact()`이고, 낮 다시 보기 `gap_real.py`가 쓴 것과 같다.

- **(1)** 청소 로봇의 "kept the route" 사건 0: 판 `launch.log`에서 `[pode3.plan_keep]` 줄 가운데 "kept the route"가 0줄.
- **(2)** 진열대 · 벽 최소 틈 > 0: `/pode3/sim/truth` 표본마다 몸 발자국(`fleet_core.coverage.FOOTPRINT`) 둘레와 시뮬 진열대(`site.sim_shelves`) · 바깥 벽 사이 최소 틈이 판 전체에서 0보다 크다.
  꼭짓점이 진열대 안이면 0이다. 동쪽 진열대(x 1.264 ~ 1.574, y 0.364 ~ 0.404, 남서 모서리가 낮에 부딪힌 자리)만 따로 잰 값도 적는다(그 진열대도 위 목록에 들어 있다).
  한계: 몸 둘레를 1 mm 간격 점으로 보므로, 점 사이로 진열대 변이 1 mm 미만 깊이로 스치는 경우는 놓칠 수 있다(창 2 release 판정과 같은 셈).
- **(3)** 같은 다리를 10번 넘게 다시 보내는 맴돎 0: pode3 `CLEAN_SENT` 설명의 첫 쉼표 앞(다리 이름, 예 `back_nav to clean_start`)마다 보낸 수 − 1이 10을 넘는 다리가 없다.
- **(4)** pode3 `CLEAN_LAPS_END`(설명이 "1 laps done"으로 시작)가 있다. cartq 장면은 주문이 없어 "주문이 다 끝나 판이 닫힌 경우"는 나오지 않는다. 판은 바퀴 끝 또는 시뮬 900 s에서만 끝난다.
- 판 하나가 넷을 모두 채우면 합격이다. 참 자세 표본이 10개 아래이거나 `fleet_record.jsonl` · `launch.log`가 없으면 그 판은 "판정 못 함"이다.

### 1.5 종합과 멈춤

- 3판 모두 합격이면 **합격**, 하나라도 불합격이면 **불합격**, 불합격이 없고 합격이 3판 아래면 **판정 못 함**이다(판정기 `--want 3`).
- 15:00 세 창 공통 규칙: 불합격이어도 기록하고 뒤 일(cleaner.md 한 줄, 창 2에 넘김)은 이어 한다. 같은 실패 두 번이면 멈춘다.
  그래서 불합격 판 둘이 (1) ~ (4) 가운데 같은 항목을 못 채우면 3번째 판은 돌지 않고 불합격으로 적는다(실행기가 판마다 판정해 멈춘다).
  판정 못 함인 판은 실패로 세지 않는다. 판정기가 0 · 3 · 4 말고 다른 끝 코드로 끝나면(도구 오류) 실행기는 멈춘다.
- 떨어지면 원인(옛 길이 아닌 다른 것인지)을 [확정] · [추측]으로 나눠 적는다.

### 1.6 기록만 하는 것

- AMCL(보고 자세 `/pode3/state`)과 참 자세의 방향 차 최대와 그 시각, 위치 차 최대. 시뮬 첫 10 s는 뺀다(첫 자세를 잡기 전이라 보고 자세가 맞지 않는다. 낮 `why_loop.py`와 같다).
- 7번 줄 Nav2 재시도(pode3 `CLEAN_LINE_RETRY` "line 7: tries again ... by a Nav2 goal to its start") 뒤, 끝점이 7번 줄 시작 (1.663, 0.537) 0.05 m 안인 첫 `/pode3/plan`의 시작점과 그 plan 시각 참 자세 사이 거리, plan 길이.
  재시도가 없으면 "재시도 없음"으로 적는다.
  - 길 유지를 끄면 `/plan`이 controller가 받는 길이다. 길 유지를 켠 낮 판에서는 `/plan`이 계획기의 새 길이고, controller가 실제로 받은 지킨 길(`/plan_kept`)은 bag에 없다. 그래서 낮 판의 이 값은 비교용이 아니다.
- `[pode3.plan_keep]` 로그 줄 수(길 유지를 끄면 0이어야 함), 가장 많이 보낸 다리와 그 수, 바깥 벽 · 동쪽 진열대 최소 틈과 그때 자세, `CLEAN_LAPS_END` 시각,
  마지막 참 자세와 P-1 (0.12, 0.10) 거리, 마지막 보고 상태, `CLEAN_STUCK` 수, `rs_judge.py`의 판 판정(판 도구가 늘 찍음).

### 1.7 판정기 확인 (판 전, 낮 판 다섯에)

`cartq_judge.py`를 낮 다시 보기 세 판과 3회차 원래 두 판(모두 길 유지 켬)에 돌렸다(`check_old_runs.jsonl` · `check_old_runs.md`, 빌드 cartq1212로 읽음). 다섯 판 모두 불합격이다.
숫자는 낮 README 2절 표와 같다(진열대 틈 −0.49 · −0.20 · −0.20 · −0.22 · −0.33 cm, `back_nav` 49 · 194 · 75번, AMCL 방향 62.0 · 39.4 · 58.1 · 77.5 · 71.5°, `CLEAN_LAPS_END` 144.2 · 149.0 s · 없음 셋).

| 판 | 판정 | (1) kept the route 줄 | (2) 진열대 / 동쪽 진열대 / 벽 최소 틈 m | (3) 가장 많이 보낸 다리 · 수 | (4) CLEAN_LAPS_END s | 기록: AMCL 방향 어긋남 최대 |
|---|---|---|---|---|---|---|
| 다시 보기 1 | 불합격 | 2 | −0.0049 / −0.0049 / 0.0240 | line_nav 7 to clean_start_7 · 2 | 144.2 | 62.0° |
| 다시 보기 2 | 불합격 | 3 | −0.0020 / −0.0020 / 0.0181 | line_nav 7 to clean_start_7 · 2 | 149.0 | 39.4° |
| 다시 보기 3 | 불합격 | 2 | −0.0020 / −0.0020 / 0.0240 | back_nav to clean_start · 49 | 없음 | 58.1° |
| 3회차 원래 1 | 불합격 | 3 | −0.0022 / −0.0022 / 0.0240 | back_nav to clean_start · 194 | 없음 | 77.5° |
| 3회차 원래 2 | 불합격 | 1 | −0.0033 / −0.0033 / 0.0240 | back_nav to clean_start · 75 | 없음 | 71.5° |

- "kept the route" 줄 수가 판마다 1 ~ 3인 것은 같은 재시도 안에서 1 Hz 다시 계획마다 같은 로그가 다시 찍혀서다(낮 README 3.1절의 "다섯 판 모두 같은 로그"는 내용이 같다는 뜻).
- 결과 표(2절)는 이 다섯 판과 이번 3판을 나란히 놓는다.
