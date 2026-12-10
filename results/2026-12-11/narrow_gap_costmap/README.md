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
