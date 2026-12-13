# clean_avoid 돌아가기 길 검사 판 (사용자 2026-12-13 18:30 지시 B)

사용자 지시: 돌아가는 다리를 보내기 전에 청소 로봇의 planner(ComputePathToPose)로 그 자리까지 길을 받는다. 길 위 자세마다
몸 다각형 + 여유 3 cm가 금지 구역이나 치명 칸에 닿는지 본다. 닿지 않으면 그 길로 다리를 보내고(가능하면 그 길을 그대로
따라가게), 닿으면 지금처럼 건너뛴다. 스위치는 기본 꺼짐이고, 다른 다리 · 쥐기 규칙 · Nav2 충돌 검사는 그대로다. 합격하면(사용자
미리 승인) release에 넣고 켠다(합치기는 창 2). 불합격이면 A만 간다.

## 1. 판 전 기준 (창 1이 판 전에 정함, 12-13 20:22. 판 결과를 본 뒤 바꾸지 않는다)

### 1.1 코드와 빌드

- 기능 브랜치 `feat/clean-avoid-path-1213`: `feat/clean-avoid-only-1213`(clean_avoid만, release 91efe5603 위) 위에 길 검사를
  얹었다(70adcd562 기능(서브에이전트), 54abcf508 판 도구 들임, 90157678d Codex 고침). 스위치 `clean_avoid_path_check`(기본 끔), 여유 `clean_avoid_path_margin_m` 0.03,
  답 기다림 상한 `clean_avoid_path_timeout_s` 2.0, 액션 `/{robot}/compute_path_to_pose`. 끄면 동작 · 사건이 clean_avoid만인
  브랜치와 같다.
- 동작(켰을 때): `CLEAN_AVOID_STOP`으로 줄 goal을 거둔 뒤, 취소 정착(`arrival_settle_s` 1.0 s)이 지나면 곧은 띠 검사 대신
  청소 로봇 Nav2 planner에 복귀점까지 길을 묻는다(`CLEAN_AVOID_PLAN` 사건, 그동안 선 자리에 선다). 받은 길을 로봇(pode_fsm)이
  실제로 따라갈 꼴(모서리를 `turn_radius_m` 0.10으로 둥글게 깎은 길)로 바꾸고, 그 위 자세마다(1 cm 간격, 꺾임 · 처음 · 끝
  제자리 돌기는 5°마다) Nav2 local costmap 발자국(`coverage.FOOTPRINT`) + 0.03 m + 표본 사이 움직임 0.005 m가
  `keepout_rects(v7, 0.0)`이나 청소 로봇 global costmap 치명 칸에 닿는지 본다. 닿지 않으면 그 길을 FollowPath 다리로
  만들어 기존 보내기 검사(`_clean_admit`: 다른 로봇과의 충돌 · 지점 쥐기)를 거친 뒤 보낸다(`CLEAN_AVOID_AROUND ... along the
  planned path (N points)`). 그 기존 검사에서 거절돼도 길이 깨끗한 채로 건너뛰므로, 판 결과의 GAP 까닭을 길 검사 실패로 읽지
  않는다(GAP 문구에 거절 까닭이 그대로 붙는다). 길이 닿거나, planner가 실패하거나, 2 s 안에 답이 없거나, 답을
  1 s 넘게 쓰지 못했거나 물은 뒤 로봇이 2 cm · 5° 넘게 움직였으면 남은 줄을 건너뛰고 바퀴 끝에 다시 시도한다(A와 같은
  `CLEAN_AVOID_GAP` · `RETRY`). 묻는 동안에도 운반 로봇과의 만남 감시는 돈다.
- 시험: 길 검사 31, 청소 시험 묶음 751 · 경계 20, 헤드리스 5, adapters 통과. node 배선 시험은 옛 base 설치본 계약과 맞지 않아
  (`unknown contract key abort_trip`) 판 빌드 설치본으로 따로 돌린다(결과는 3절). Codex: 70adcd562 검토 [확정] 5건 → 90157678d로
  고침, 재검토 결과는 3절에 적는다.
- 판 빌드 · 바퀴 · AMCL: A3와 같은 방식이다. 판 빌드 브랜치 `exp/clean-avoid-path-runs-1213` = 기능 브랜치 + 창 3 실물 폭 바퀴 커밋 둘
  cherry-pick(release로 가지 않음), 고정 사본 `~/gg_build/rs1210/cp1213`. 바퀴는 `wheel_shape:=real`(창 3 B2 합격, A3와
  같음). 시뮬 AMCL은 실물 값(기본 real, 덮어쓰기 없음)이고 판마다 z_hit · z_rand를 견준다(A2 README 1.1과 같은 규칙).

### 1.2 설정

- 관제 파라미터 사본은 A3의 네 키(`clean_avoid: true`, `clean_edge_every: 1`, `clean_edge_corner_radius_m: 0.12`,
  `clean_max_laps: 1`)에 **`clean_avoid_path_check: true` 하나를 더한다**(`CA_PATH_CHECK=1`). `clean_avoid_detour_half_m`은
  설치본 기본(0)이다. 길 검사를 켜면 금지 구역 띠 검사는 하지 않고, 띠 안 지도 지점 쥐기만 그 반폭(0.185)을 쓴다.
- 묶음은 시작 전에 설치본 기본값(A2 README 1.2의 수치와 길 검사 키 넷: 끔, 0.03, 2.0, 액션 이름)과 (가)의 키가 없음을 확인한다.
- 그 밖의 관제 키 · launch 인자는 A3와 같다(release 설정, `dock_front: true`, `dock_exit_replan: false`, RPP,
  `cleaner_follow_wall:=false`, `cleaner_plan_keep:=false`, `wheel_shape:=real`).

#### 알려진 한계

- 가장자리 바퀴 동쪽 끝(edge 2 끝) 회전에서 몸 다각형이 동쪽 벽에 0 ~ 1.1 mm 겹치는 일(C2)이 이 판에도 날 수 있다. A3 s2 1이
  이것으로 항목 a를 못 지켰다(0.7 mm, 19:06). 길 검사와 관계없지만, 나면 이 판도 a를 못 지킨다.
- planner는 지금 비용 지도로 길을 짠다. 길 검사는 다리를 보내기 전에 한 번만 하고, 다리를 도는 동안 바뀐 비용 지도로 다시 보지
  않는다(그동안은 Nav2 충돌 검사와 기존 BLOCKED 흐름).

### 1.3 장면

A2 README 1.3과 같다(s1b 상자, s2 카트, s3 판자, H4 물체 없음).

### 1.4 청소 장면 항목 (판마다, `../clean_avoid/ca_judge.py --mode path`)

A2 README 1.4의 a · b · d_gaps_retried · e · f · g · i · h를 그대로 쓰고, **c를 판정 항목으로 되살린다**(사용자 B3 지시).

- c. 돌아가 같은 줄 잇기(S1 · S2): 판정 줄마다 그 줄의 `CLEAN_AVOID_STOP` 뒤(같은 시각 포함) 같은 줄의 `CLEAN_AVOID_AROUND`가
  있고, 그 뒤 같은 줄을 다시 보낸 `CLEAN_SENT line k ...`와 그 뒤 `CLEAN_LINE_DONE line k (...)`가 있으며, 다시 보낸 줄 다리
  동안 참 자세가 물체 너머(물체 먼 면 + 몸 뒤 길이)를 줄 위(옆 오차 안)에서 지난다. 12-13 c 정의 그대로다. 길 검사 판의
  AROUND 문구(`... along the planned path (N points), skips ...`)도 읽는다. s1b는 줄 1 · 2 · 3, s2는 줄 6을 본다. S3는 너머 빈자리가
  없어 c가 해당 없음이다.
- 기록만: `CLEAN_AVOID_PLAN` 수(`judge.json`의 `facts.counts`), 물음마다 같은 줄의 다음 AROUND · GAP까지 걸린 시간
  (`facts.plan_waits` = [물은 시각, 줄, 판단까지 s, 판단 사건]. 관제는 답을 받은 다음 걸음에 판단하므로 planner 답 시간의 위쪽
  값이다), 거절 까닭(금지 구역 · 치명 칸 · planner 실패 · 시간 상한 · 늦은 답 · 기존 보내기 검사, `facts.avoid_events`의 GAP 문구),
  돌아가는 다리마다 몸과 금지 구역 최소 틈, 나머지는 A2 README 1.4의 기록 항목. 판정기 `1bdc3f943`부터 뽑는다.

### 1.5 H4 항목

A2 README 1.5와 같다(`h4ca_judge.py`). H4에는 물체가 없어 길 검사가 쓰이지 않을 것으로 본다. 쓰였는지(`CLEAN_AVOID_PLAN` 수,
`judge.json`의 `avoid_counts`)는 기록한다.

### 1.6 판과 합격

- 판정 판 8판, 차례 s1b 1, s2 1, s1b 2, s2 2, s1b 3, s2 3, s3 1, H4 1(사용자 지시: s1b 3판, s2 3판, s3 1판, H4 1판). 판 폴더
  `~/gz_runs/cp1213/`, 묶음 기록 `~/gz_runs/cp1213_batch.log`, 실행 `bash run_skip_batch.sh cp1213 real path`.
- **8판이 모두 합격해야 B3 합격**이다. 그러면 B4(release에 넣고 켜기, 합치기는 창 2)로 간다. 불합격이면 A만 간다(사용자 지시).
- 불합격 · 멈춤 규칙은 A2 README 1.6과 같다(실패 종류별로 세어 같은 종류가 두 번째일 때만 멈춤, 설치본 확인 예외, 안전 실패는
  무효, 이미 판정된 판 폴더는 같은 바퀴 · 판정 모드 path · 길 검사 스위치 켜짐 · AMCL 일치일 때만 다시 씀).
- Gazebo 칸 1 순서: 창 3 Smac 2D 정식 판 뒤가 창 1 B3다.

### 1.7 느슨해진 기준 (지난 판과 견줘)

- A2 README 1.7의 d · H4 f 두 가지가 그대로 이어진다. c는 A2에서 기록만이었던 것을 다시 판정한다(조임).

## 2. 판 도구 (`../clean_avoid/`, `feat/clean-avoid-only-1213`에서 들임)

- `ca_judge.py --mode path`(묶음이 `CA_JUDGE_MODE=path`로 넘김): 1.4절. 건너뛰기 모드 항목에 c를 더한다.
- `ca_scenes.apply_env`: `CA_PATH_CHECK=1`이면 파라미터 사본에 `clean_avoid_path_check: true`를 더한다(0 · 빈 값은 넣지 않음,
  그 밖은 거절).
- `run_skip_batch.sh <빌드> real path`: path 모드는 스위치를 켜고, 판정 모드 path로 8판을 돌고, 시작 전 설치본 길 검사 기본값을
  확인하고, 판을 돈 뒤 그 판 파라미터 사본의 스위치를 YAML로 읽어 켜졌는지 본다(아니면 도구 실패 `tool:switch`).

## 3. 판정 판 결과

- 빌드(판 전, 23:07): `~/gg_build/rs1210/cp1213` = `exp/clean-avoid-path-runs-1213` 5bf79e632. 1.1에 적은 커밋 뒤에 Codex
  2회차 고침 4c84068ea(비키는 중에도 시간 상한을 셈, 묻기 마감을 먼저 봄. 3회차 검토 결함 없음)와 판정기 기록 1bdc3f943이
  들어 있다. 설치본 기본값: 길 검사 꺼짐, 여유 0.03, 상한 2.0 s, 액션 `/{robot}/compute_path_to_pose`, 시뮬 AMCL real, 표본
  여유 0.005 m. 이 설치본으로 fleet_manager node 배선 · adapters 시험 125개가 통과했다.
- 차례: 창 3 C(Smac 2D) 판 뒤에 A3 H4 재판과 이어서 돈다(`b2/cp_seq.sh`).

(판이 끝나면 적는다.)
