# 좁은 틈 costmap을 main으로 (2026-12-11, 집 PC 창 3)

기준은 [`criteria.md`](criteria.md)에 있다(판 전 커밋). 이 문서는 진행 상태와 결과를 적는다.

## 지금 상태

| 단계 | 상태 | 결과 |
|---|---|---|
| 설정 옮기기 | 끝(c66b51f09) | local 1.25 cm · 창 2 m, 전역 발자국 0.056, 실물 · 시뮬 기본 전역 지도 a1(1 cm) |
| 단위 · launch 시험 | 끝 | 통과(아래) |
| 헤드리스 | 끝(02:31) | 통과: 새 costmap 실패 다리 0/25 |
| 판 전 검토(Codex) | 끝(02:4x) | 지적 5건 확인 · 처리(`criteria.md` "판 전 검토") |
| Gazebo 회귀 | 끝(02:50 ~ 03:37) | 옆면 카트 · 청소 한 바퀴 · 운반 왕복(G4) 통과, **H4 불합격**(판 전에 더한 "pode_fsm 죽음 0" 항목, 셋째 판) |
| main 병합 | **하지 않음** | 사용자 지시("하나라도 나빠지면 병합하지 말고 멈추고 보고")대로 멈췄다. 정할 것은 아래 "사용자가 정할 것" |
| H4 다시 돌리기(12-11 19시 사용자 지시) | 끝(19:25 ~ 20:01) | 실행기만 고침 · 기준 그대로. 옛 main 확인 판 pode_fsm 죽음 0, 재시험 3판 **통과**, 진열대 최소 틈 2.15 ~ 2.63 cm. 아래 "12-11 19시 H4 다시 돌리기" |
| main 병합(19시 조건부 승인) | 끝 | 조건 둘(재시험 3판 통과 · 세 판 모두 진열대 최소 틈 ≥ 1.4 cm)을 채워 pode-drive main에 병합. 새벽 H4 불합격 판정과 그 기록은 고치지 않았다 |

## 단위 · launch 시험 (빌드 c66b51f09, WSL `~/gg_build/ngc1211/new`)

| 대상 | 결과 |
|---|---|
| `pode/pode_nav_config/test` | 193 passed |
| `tools/test/test_real_pode.py` | 198 passed, 2 failed → 아래 |
| `pc/fleet_core/test/test_tuck.py` | 37 passed |
| `sim/fleet_gz_sim/test` | 699 passed |
| `pode/pode_peer_obstacles/test` | 38 passed |

- `test_real_pode.py`의 두 실패(`test_deploy_copies_every_repo_dependency`, `test_deploy_rollback_marks_changed_files_newer`)는 빌드 폴더가 `git archive` 사본이라 `.git`이 없어 `git ls-files`가 128로 끝난 것이다. 같은 커밋을 git 클론(`~/gg_build/ngc1211/clone`, 5ff53e66e)에서 돌리면 `-k deploy` 8 passed다. 코드 결함이 아니다.

## 헤드리스 (NavFn, 정적 지도, 25 다리 × 20회)

도구는 `headless/`(`exp/smac2d-2026-12-10`의 계획기 판을 옮겨 갈래만 old · new로 바꿈). 원자료와 표는 `headless/runs/`.

| 갈래 | 실패 다리 | 길이 합 m | 끝 10 cm 뺀 장애물까지 최소 · 평균 m | 꺾임 수 합 | 꺾임 각 합 ° |
|---|---|---|---|---|---|
| 옛 costmap(2.5 cm, 0.06) | 0 / 25 | 13.446 | 0.120 · 0.178 | 48 | 2322 |
| 좁은 틈 costmap(1 cm, 0.056) | 0 / 25 | 13.369 | 0.130 · 0.186 | 32 | 1575 |

- 새 costmap 값은 `exp/smac2d-2026-12-10` (가)의 NavFn 값(13.369 m, 32, 1575°)과 같다. 그 브랜치가 같은 costmap(c9defb04)을 썼기 때문이다.

## Gazebo 회귀 (빌드 c66b51f09, 각 3판, 무거운 작업 잠금 1번)

- 판을 돌린 실행기는 bc15ba3aa의 `scripts/run_all.sh`다. 판정은 7b5c81cc9의 `scripts/regress.py` · `scripts/h4/h4_judge.py`로 큐가 끝난 뒤 다시 돌렸다(`gazebo/regress_final.txt`, 끝 코드 4). 실행기 고침(`fix/ngc-run-tools-2026-12-11`)은 큐가 끝난 뒤 이 브랜치에 합쳤다(9be0e74e7).
- 판별 요약은 `gazebo/summary.md`, 판정 원본은 `gazebo/<장면>/judge.jsonl`에 있다. 원자료는 WSL `~/gz_runs/ngc1211`에 있다.
- 실시간 비는 모든 판이 0.97 이상이다(무효 판 0, 다시 돈 판 0).

| 장면 | 판정 | 판별 값 | 상한 · 하한(`criteria.md` 2절) | 기존 값 |
|---|---|---|---|---|
| 옆면 카트(RPP + NavFn) | 통과 | 성공 3/3, 접촉 0, 구간 13.13 · 13.25 · 13.26 s(평균 13.21 s), 몸 최소 0.059 · 0.063 · 0.068 m | 구간 평균 ≤ 13.5 s | 12-10 lattice_gz4 2.5 cm 5판: 구간 12.9 s, 몸 최소 4.6 cm |
| 청소 한 바퀴(lap main) | 통과 | pass 3/3, 끝 131.6 · 131.6 · 130.5 s, 참 덮음 0.8927 · 0.8955 · 0.8983(평균 0.8955) | 끝 ≤ 138.7 s, 덮음 평균 ≥ 0.8910 | 12-10 lap_main 3판: 덮음 평균 0.8960 |
| 운반 왕복(G4) | 통과 | PASS 3/3, 출고 8/8, 224.4 · 226.6 · 223.4 s, 로봇 사이 최소 0.229 · 0.176 · 0.223 m, near 0 | 판마다 ≤ 235.8 s | 12-10 1판 222.2 s · 최소 0.207 m, 12-08 224.6 s |
| H4 장면 | **불합격** | 출고 8 · 8 · 8, STUCK 0, 판 전체 발자국 접촉 0(최소 0.095 · 0.093 · 0.071 m), 청소 O_IN 88.0 · 82.6 · 22.1 s(합 192.7 s), 벽 · 진열대 최소 0.024 · 0.023 · **0.0024** m, 만남 0/3판, IDLE 끝 3/3, **pode_fsm 죽음: 셋째 판 3건** | O_IN 판마다 ≤ 95.8 s, 합 ≤ 274.5 s, 틈 > 0, 죽음 0 | 12-02 켬 3판: O_IN 합 258.3 s, 벽 · 진열대 0.020 ~ 0.024 m, 만남 0/3 |

### 기존보다 줄어든 틈 (`criteria.md` 1절대로 적기만 한다)

- G4 로봇 사이 최소 틈: 0.207 m → 둘째 판 0.176 m(3.1 cm 줄었다).
- H4 진열대 최소 틈: 0.0189 ~ 0.024 m → 셋째 판 **0.0024 m**(pode3, 시뮬 232.6 s). 0보다 커서 기준은 지나지만 2.4 mm다. 첫째 · 둘째 판은 0.0266 · 0.0268 m다.
- 옆면 카트 몸 최소 틈은 4.6 cm → 5.9 ~ 6.8 cm로 오히려 늘었다.

### H4 불합격 원인

[확정] 셋째 판(3_on)에서 세 로봇의 pode_fsm이 모두 "process has died … exit code -2"로 기록됐다(`gazebo/h4/3_on/launch_end.txt`). 셋 다 판이 끝나는 순간이다. 원본 H4 실행기(`results/2026-12-02/cleaner_h4/gz/run_h4.sh:100-104`, 이 회귀의 `scripts/h4/run_h4.sh`도 같은 셈)는 출고 8건과 청소 한 바퀴가 끝나면 "stop: ships 8, laps 1"을 적고 launch의 프로세스 묶음 전체에 SIGINT를 보낸다. 3_on의 `run_meta.txt`에 그 줄이 있고, launch.log에서 "user interrupted with ctrl-c (SIGINT)"가 세 번 찍힌 뒤 pode_fsm 셋이 -2(SIGINT)로 끝났다.

[확정] 첫째 · 둘째 판은 실행기가 끊기 전에 launch가 스스로 끝났다("launch exit 1 after 329 s · 325 s", stop 줄 없음, `gazebo/h4/*/run_meta.txt`). 이때 pode_fsm 셋과 fleet_check는 "finished cleanly"다(`gazebo/h4/1_on/launch_end.txt` · `2_on/launch_end.txt`, launch.log 전체에서 뽑음). 셋째 판은 실행기 멈춤 조건이 먼저 찼다. 원본 12-02 판에서도 이 멈춤은 정상 경로다(`results/2026-12-02/cleaner_h4/gz/summary_h4.json`의 4_on 등, `remeasure/gz/run_meta_2_on.txt`).

[확정, 근거는 WSL 원자료에서 뽑아 옮김] 같은 모양(launch가 SIGINT로 끊긴 판에서 pode_fsm -2)은 이 costmap 이전 코드의 판에서도 나왔다: 12-07 `cleaner_yield_gz_s1/fleet8_baseline_1` · `loc_trust_gz/a1` · `b1`, 12-10 `rs1210/lap_off_1` · `rs1210b/cartw_new_2` 등. WSL `~/gz_runs` 아래 pode_fsm이 -2로 끝난 판 50개는 모두 launch.log에 "user interrupted"가 있다(`gazebo/old_runs_pode_fsm_exit2.txt`). 이번 큐의 청소 한 바퀴 lap_main_1(-2) · lap_main_2(-6)도 끊는 순간에 pode_fsm이 그렇게 끝났다(`gazebo/lap/pode_fsm_end.txt`). 청소 한 바퀴의 원래 기준에는 이 항목이 없다.

[확정] 3_on 원자료 폴더에는 `safety.json` · `summary.json` · `events.csv`가 없고, 1_on · 2_on에는 있다(`gazebo/h4/run_files.txt`). 3_on의 fleet_check는 -2로 끝났다(`gazebo/h4/3_on/launch_end.txt`). 그래서 G4 판정기의 near · min_gap이 비었다. near는 이 회귀에서 기록만 하므로 판정에는 영향이 없다. [추측] fleet_check가 SIGINT로 끊겨 끝날 때 쓰는 파일을 남기지 못한 것으로 보인다.

[추측] 이 죽음은 실행기가 판을 끊는 방식에서 생긴 것이고, costmap 설정(nav 매개변수 · 지도)과는 관계가 없다. pode_fsm 코드는 이번 변경에 없다. 다만 "pode_fsm 죽음 0"은 판 전에 커밋한 H4 항목이고(`criteria.md` 1절), 이 셈은 실행기가 끊은 죽음과 실제 죽음을 가리지 않는다. 그 항목을 판 전에 더할 때 이 경로를 보지 못한 것은 기준을 만든 쪽(창 3)의 실수다. 결과를 본 뒤 기준을 바꾸지 않으므로 판정은 불합격 그대로다.

### 사용자가 정할 것

1. 셋째 판의 pode_fsm 죽음을 실행기가 판을 끊을 때 생긴 것으로 보고 이 결과로 개인 레포(pode-drive) main 병합을 승인할지. 승인하면 이 브랜치를 pode-drive main에 넣고, 창 1 · 창 2의 Gazebo(잠금 2 ~ 8번)가 풀린다. 팀 레포의 `dev` → `main` 규칙(`docs/브랜치_운영_안내.md`)은 팀 저장소 규칙이라 여기에는 걸리지 않으며, 팀 레포에는 아무것도 올리지 않는다.
2. 아니면 H4 실행기가 판을 끝내는 방법을 바꾼 뒤(예: 묶음 전체가 아니라 launch 프로세스에만 SIGINT를 보내 launch가 자식을 차례로 끄게 함) H4 3판을 다시 돌릴지. 이것은 판 전 기준 · 도구를 바꾸는 일이라 사용자 승인이 필요하다.
3. H4 진열대 틈 2.4 mm(셋째 판)를 실물 시연 전에 따로 볼지. 기준(0 초과)은 지났다.

### 이 회귀에서 기준이 느슨해진 곳 (판 전에 정함)

- H4 로봇 사이 접촉: 처음 커밋(5ff53e66e)의 G4 near 0 대신 판 전체 발자국 접촉 0(`whole_run_touch`)으로 판정했다. near는 실제 접촉이 아니어서(두 중심이 0.16 m 안) 옛 코드 H4형 판에서도 1이 나왔기 때문이다(`criteria.md` "판 전 고침"). 원본 H4 기준에 견주면 판 전체 접촉은 더한 항목이다.

### 판 도중 고친 판정기

판정기를 판이 도는 동안 세 번 고쳤다(7b3aca2d2 · b878e7f55 · f0ef83c70, 모두 더 엄격해짐). 고칠 때까지 나온 결과는 옆면 카트 하나였고 그 판정은 고치기 전 · 뒤 모두 통과다(`criteria.md` "바꾼 기록").

### 실행기 고침에서 하지 않은 것

- `move_aside`의 "있는지 보고 옮기기" 경합: 결과 폴더는 무거운 작업 잠금 안에서 실행기 하나만 옮기므로 그대로 두었다.
- 실행기 단위의 끝 코드 시험: ROS · Gazebo가 있어야 해서 넣지 않았다(잠금 확인 `scripts/test_heavy_lock.sh`만 있다).
- 잠금 확인의 남은 경합: 공유 잠금 탐색과 물려받은 fd 확인 사이에 쥔 쪽이 놓으면, 바깥 flock 없이 돈 실행이 잠금을 새로 잡고 끝날 때까지 쥔다. 그때도 그 실행이 잠금을 쥐므로 Gazebo 두 개가 겹치지는 않는다.

## 12-11 19시 H4 다시 돌리기 (사용자 지시, 판 전 커밋 044f5cace)

새벽 판정(H4 불합격)은 그대로 두고, 사용자가 원인으로 본 실행기만 고쳐 H4를 다시 돌렸다. 판정 기준(`criteria.md` 1 · 2절)은 바꾸지 않았다. 판 전 기록은 `criteria.md` "12-11 19시: H4 다시 돌리기" 절이다.

### 실행기 고침 (판정 기준 그대로)

- 044f5cace: 판 끝 조건(출고 8건 + 첫 `CLEAN_LAP_DONE` 뒤 20 s)이 차도 scenario_monitor가 `summary.json`을 쓸 때까지 120 s 더 기다린다. 끊어야 할 때는 `ros2 launch` 프로세스에만 SIGINT를 보내고, 60 s 안에 안 끝날 때만 묶음 전체를 끈다. 원본의 `timeout 25m`은 자기 프로세스 묶음 전체에 신호를 보내므로 빼고, 같은 한도를 셸이 잰다. bag에 pode3 plan · costmap과 세 로봇 local costmap을 더했다.
- [확정] `summary.json` · `safety.json` · `events.csv`는 fleet_check가 아니라 scenario_monitor가 시나리오가 끝날 때 쓴다(`sim/fake_robots/fake_robots/scenario_monitor_node.py`, `outcome.py:18`). 새벽 3_on은 실행기 끝 조건이 시나리오 끝보다 먼저 와서 이 파일이 없었다.
- 판 전 Codex 검토 지적(468d3ea9e · 0b81cab90에 반영): G4 precheck가 토픽 목록 실패를 빈 도메인으로 보던 것, 진열대 틈 값이 없는 판을 1.4 cm 조건 충족으로 보던 문장(참 자세가 모자라지 않을 때만 충족으로 고침, 더 엄격), 실행기가 신호를 받아 끝날 때도 묶음 전체에 신호가 가던 경로. 판 끝 방식을 바꾼 영향(기록이 최대 120 s 길어짐: 접촉 · 틈 · `CLEAN_STUCK`은 더 엄격해지고 "모든 로봇 IDLE로 끝남"은 채우기 쉬워질 수 있음)은 `criteria.md`에 적었다.
- 재시험 3판은 0b81cab90의 실행기로 돌았다(19:35:02 시작, 커밋 19:34:38). 그 뒤의 precheck 다시 보기 고침(817711e9b ~ 57576cf6d)은 재시험이 끝난 뒤 쓰였다.

### 1단계: 실행기 확인 판 (옛 main 2c2475de6, 판정에 안 셈)

| 판 | 실시간 비 | pode_fsm 끝 | 결과 파일 넷 | 판정 항목 | 진열대 최소 틈 |
|---|---|---|---|---|---|
| `gazebo/h4_check` 1_on | 0.902 | 죽음 0, 정상 종료 3 | 모두 있음 | 모두 통과 | 1.98 cm (pode3 `clean_line` 제자리 회전, 남쪽 동쪽 진열대 남서 모서리) |

확인 항목(pode_fsm 죽음 0, 결과 파일 셋 있음)을 채워 2단계로 갔다.

### 2단계: 재시험 (좁은 틈 빌드 c66b51f09, 원자료 WSL `~/gz_runs/ngc1211_h4re`)

| 판 | 실시간 비 | 출고 | 만남 틈 | 판 전체 로봇 최소 틈 · 접촉 | 벽 · 진열대 틈(판정 값) | 진열대 최소 틈 | 청소 O_IN s | pode_fsm 끝 |
|---|---|---|---|---|---|---|---|---|
| 1_on | 0.928 | 8/8 | 13.3 cm | 7.7 cm · 0 | 2.40 cm | **2.63 cm** (pode2, 진열대 A 북쪽 면, O_X 주행) | 52.2 | 죽음 0 |
| 2_on | 0.915 | 8/8 | 22.4 cm | 5.5 cm · 0 | 2.09 cm | **2.37 cm** (pode1, 같은 면) | 86.7 | 죽음 0 |
| 3_on | 0.953 | 8/8 | 12.0 cm | 9.7 cm · 0 | 2.15 cm | **2.15 cm** (pode2, 같은 면) | 89.2 | 죽음 0 |

- H4 판정(`gazebo/h4_retest/judge.txt`): **통과**. 9개 항목 모두 참(만남 접촉 0, 만남 틈 > 0.034, 출고 8/8, `CLEAN_STUCK` 합 0, 청소 O_IN 합 228.1 ≤ 274.5, 벽 · 진열대 틈 > 0, 판 전체 접촉 0, 모든 로봇 IDLE, pode_fsm 죽음 0). 세 판 모두 참 자세 표본이 모자라지 않다(`truth_missing` 빈 목록).
- 옛 결과 비교(`regress.py --scene h4`, `gazebo/h4_retest/regress_h4.txt`): 통과. 청소 O_IN 최대 89.2 s ≤ 상한 95.76 s.
- 결과 파일 셋과 fleet_check.json이 세 판 모두 있다(`gazebo/h4_retest/run_meta_*.txt`).
- **무효 판 하나**: 셋째 판 1회차(19:49 ~ 19:54)는 실시간 비 0.85로 무효였고, 실행기가 같은 판을 다시 돌렸다(2회차 0.953). 이 시각에 창 2의 G4 Gazebo가 두 번째 칸에서 함께 돌았고 칸 밖 CPU 일(전체 pytest, ETA 분석)도 있었다(load 45 ~ 58). 무효 판에서는 lifecycle bond가 끊겨(`gazebo/h4_retest/invalid_1_lifecycle.txt`, map_server heartbeat 4 s) launch가 302 s에 스스로 끝났고 결과 파일 셋이 없다(`run_meta_3_on_invalid_1.txt`). 겹친 창 2 판도 0.857로 무효였다. 그래서 두 번째 Gazebo 칸은 19:58에 닫았다(아래).

### 병합 조건 (사용자 19시, 미리 승인)

| 조건 | 결과 |
|---|---|
| 재시험 3판 통과 | 채움(위 판정) |
| 세 판 모두 진열대 최소 틈 ≥ 1.4 cm | 채움(2.63 · 2.37 · 2.15 cm, `analyze_h4`와 같은 셈. `gazebo/h4_retest/shelf_gap_moment_table.md` 첫 표) |

두 조건을 채워 pode-drive main에 병합했다.

### 새벽 3_on 진열대 틈 2.4 mm (사용자 지시 분석, 판정에 안 씀)

도구: `scripts/h4/shelf_gap_moment.py`(07af3a70f, 검토 지적을 고친 4eea8839e, 시험 26개, 최소 틈은 원본 `analyze_gz.gaps()`와 같은 셈). 정리: `gazebo/h4/shelf_gap_moment.md`(새벽 판 · 확인 판 · 옛 costmap 판), `gazebo/h4_retest/shelf_gap_moment_table.md`(재시험 셋 · 확인 판 · 새벽 셋). 판 이름이 겹치면 상위 폴더 이름을 붙인다(`ngc1211_h4re/h4/1_on` 등).

| 질문 | 답 | 확정 · 추측 |
|---|---|---|
| 무엇을 하고 있었나 | 청소 FollowWall이나 청소 줄 모서리 회전이 아니라, 운반 로봇 pode1에게 비키는 `clean_tuck`(229.4 s MoveCmd #100, pode_fsm → Nav2 FollowPath, 232.7 s 성공). 그 순간 참 자세로 잰 움직임은 v 0 · w −0.77 rad/s 제자리 회전 | 확정(참 자세 기준). cmd_vel은 header가 없어 참 자세 메시지의 (벽시계, header) 짝으로 보간해 시각을 맞춘다(도구 고침 4eea8839e). bag에 /clock은 없다 |
| 왜 돌았나 | RPP가 목표 xy 허용치 5 cm 안에 든 뒤 끝 방향 π로 돌린 것으로 보인다 | 추측(goal checker 값을 보지 않음) |
| 어느 진열대 · 면 | 남쪽 서쪽 진열대의 남동 모서리 (1.014, 0.364). 서쪽을 보던 몸이 시계 방향으로 돌며 앞 오른쪽 모서리가 진열대 쪽으로 쓸렸다 | 확정 |
| 계획 선 · costmap | pode3 `/plan`은 bag에 없어 fleet_record의 MoveCmd 경로를 썼다. 그 선은 진열대에서 8.6 cm, 참 중심은 선에서 2.95 cm 진열대 쪽. pode3 costmap은 새벽 bag에 없어 보지 못했다(재시험부터 bag에 넣음) | 확정. 2 cm 아래 구간은 표본을 하나씩 따라가 2 cm 이상인 표본에서 끊도록 고친 뒤에도 231.52 ~ 242.96 s 그대로다(4eea8839e) |
| 옛 costmap 같은 자리 | 12-02 재측정 원자료는 학원 PC에 있어 대조하지 못했다. 대신 이 PC의 옛 costmap(local 2.5 cm) 청소 판 11개(설정이 회귀 H4와 같지 않음)를 봤다. 같은 모서리 · 같은 일(`clean_tuck`)은 다섯 판에서 나왔고 1.44 · 2.15 · 9.29 · 9.51 · 11.16 cm였다(`gazebo/h4/shelf_gap_moment_table.md` `clean_tuck` 행). 두 판은 `clean_yield` 중 같은 모서리에서 0.5 · 0.7 mm였고, 그 두 판의 진열대 전체 최소 틈은 같은 진열대 남쪽 · 동쪽 면에서 0(닿음)이었다(교차할 때 가장 가까운 점 고침 4eea8839e 뒤 값) | 확정(참고값) |
| 좁은 틈 costmap 탓인가 | 진열대 모서리 근처 청소 로봇 회전은 옛 costmap에서도 좁았다. 이 자료로는 2.4 mm를 costmap 탓으로만 볼 근거가 부족하다 | 추측 |
| 재시험에서 | 세 판 모두 그 모서리에서 `clean_tuck`이 일어나지 않았다(같은 모서리 `clean_yield` 최소 4.93 cm, 비키기는 남쪽 동쪽 진열대 남서 모서리에서 4.74 cm). 그래서 재시험은 2.4 mm가 나온 그 움직임을 다시 재지 못했다. 재시험 진열대 최소 틈은 세 판 모두 운반 로봇이 진열대 A 북쪽 면을 지날 때였다(2.15 ~ 2.63 cm). 같은 자리의 옛 main 확인 판 2.66 cm, 새벽 새 costmap 3_on 2.73 cm보다 0.3 ~ 5.8 mm 좁다. 옛 costmap 청소 판 11개의 같은 자리는 2.46 ~ 3.09 cm였다(`gazebo/h4/shelf_gap_moment.md`) | 확정. 그 순간 세 판 모두 local costmap(odom 틀, 1.25 cm)은 진열대 점 · 로봇 중심이 0, global costmap은 100 · 100이었다. 재시험 1_on에서는 로봇 0.34 m 안에 0보다 큰 local 칸이 없었다. 시뮬 기본 `scan_filter`(true, `sim/fleet_gz_sim/launch/gz.launch.py:73`)가 좁은 띠 안에서 벽 · 진열대에 붙은 라이다 점을 costmap에서 지우는 설계이고, 옛 main 확인 판도 local 0이었다. 그래서 진열대 A 옆에서 local이 0인 것은 좁은 틈 costmap 때문이 아닌 것으로 보인다(추측: 그 점이 거르개 띠 안이었는지는 칸마다 대조하지 않았다). 이것은 새벽 `clean_tuck` 회전의 원인과는 별개이고, 그 순간의 local costmap이 없어 그 회전의 원인은 여전히 정하지 못했다 |

### 두 번째 Gazebo 칸 시험 (사용자 19:2x "GPU 최대, 병렬")

- 19:17에 무거운 작업 칸을 둘로 나눴다(`~/ros2camp/.heavy_run.lock` · `.heavy_run.lock2`, 도우미 `~/ros2camp/heavy_slot.sh`). 두 Gazebo가 처음 겹친 판(창 2 G4 run1 · 창 3 H4 셋째 판 1회차)이 둘 다 실시간 비 기준에 못 미쳐(0.857 · 0.85) 미리 정한 규칙대로 19:58에 두 번째 칸을 Gazebo에 쓰지 않기로 했다. 이제 Gazebo는 한 번에 하나(칸 1)이고, 칸 2는 빌드 · 헤드리스 시험에 쓴다.
- [추측] 이 PC(16코어, WSL 15 GB)에서 H4급 Gazebo 둘은 칸 밖 CPU 일이 없어도 실시간 비 0.9를 함께 지키기 어렵다. 칸 밖 일이 섞인 판이라 Gazebo 둘만의 값은 재지 못했다.

### 남은 것

- 2.4 mm가 나온 `clean_tuck` 제자리 회전은 재시험에서 다시 나오지 않아 좁은 틈 costmap에서 되풀이되는지 모른다. 실물 시연 전에 그 자리(남쪽 서쪽 진열대 남동 모서리)의 비키기 회전을 따로 볼지는 사용자 결정이다.
- 진열대 틈 도구의 Codex 검토(07af3a70f, `~/codex-review.md` 12-11 19:38)에서 나온 설명 칸 결함 일곱 가지는 4eea8839e(analysis/h4-shelf-gap-fix-2026-12-11, 시험 26개 통과)에서 고치고 열여덟 판을 다시 돌려 표를 새로 썼다. 바뀐 결론: 새벽 1_on 순간의 구간이 "구간 2 → O"에서 "구간 1 → O_X"로(갱신은 구간 2만 더했고 구간 1은 109.6 s에 끝남), 옛 판 접촉 두 판의 같은 모서리 `clean_yield` 값이 0에서 0.5 · 0.7 mm로(0은 남쪽 · 동쪽 면 행으로). 새벽 3_on 2.4 mm 순간의 답은 바뀌지 않았다. 최소 틈 값과 병합 조건 판단도 바뀌지 않는다.
- 그 뒤 재검토 두 번의 지적(갱신 거절 · 새 goal 피드백 · 이전 goal 결과 순서, local costmap을 찾을 때 tf 시각의 참 자세, 0.2 s 경계)은 fbd6fd00d · b0fe253f0에서 고쳤다(시험 32개). 18판 기록에 거절과 그 두 순서가 모두 0번이고, 다시 돌린 6판의 값도 그대로였다. 도구에 남은 한계 둘. 하나: fleet_core는 지금 goal 결과에 실린 `last_done_seq`도 진행으로 치지만 도구는 치지 않는다(`shelf_gap_moment.py` 주석). 이런 결과가 판마다 19 ~ 21건 있어, goal 결과 뒤 다음 명령 전 순간의 "하던 일" 칸이 fleet_core와 다를 수 있다. 또 하나: 갱신 답 전에 온 이전 goal 결과의 `last_done_seq`를 이전 구간 범위로 검사하지 않는다(fleet_core는 범위를 벗어나면 진행을 버린다, 셋째 재검토 지적). 이 경로는 18판에서 0번 지났다. 고침 세 번을 채워 더 고치지 않았다.
