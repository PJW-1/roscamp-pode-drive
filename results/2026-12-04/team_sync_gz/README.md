# 팀 저장소 동기화 PR #37: Gazebo 운반 2 + 청소 1 한 판과 병합 판단 (2026-12-04)

- 대상: 팀 저장소 `addinedu-roscamp-16th/roscamp-repo-2` PR #37 (`feat/sync-pode-drive-2026-12-04` → `dev`, 머리 `769a83c5`, 열림, 병합 안 함).
- 이 문서는 개인 저장소 기록용이다. 팀 저장소에는 PR 본문에만 같은 결과를 적었다.
- 문장 끝의 [확정]은 이 폴더의 파일이나 적은 명령에서 나온 것, [추측]은 확인하지 않은 것이다.

## 1. 판단 한 줄

**관제 · Pode · 가짜 장치 코드는 dev에 병합해도 된다. 단, `tools/real_pode/transport_cleaner/robots.sh`는 남은 결함(5절 3번)을 정하기 전까지 실물에서 한 사람이 한 터미널에서만 쓴다.** 기본 구성(청소 로봇 없음)은 헤드리스 12판의 사건 기록이 동기화 전 dev와 같고(3절), 청소 로봇을 켠 Gazebo 한 판도 접촉 0 · 교착 없음 · 출고 8/8이다(2절). 다만 그 판의 청소 성능(덮은 비율 0.898, 한 바퀴 362.4 s)은 12-03 기준선의 판별 기준에 못 미쳤으므로, 이 병합을 "청소 로봇을 켠 구성의 통과"로 읽지 않는다.

- 이 판단이 다루지 않는 것: `robots.sh`의 시작 · 정지 겹침 결함(시작과 정지가 수 밀리초 간격으로 겹치면 정지 뒤에 출발하는 시작이 생길 수 있음)은 해소되지 않았다. 이 스크립트는 실물 로봇 셋을 ssh로 띄우고 내리는 운영 도구이고, 관제 · Pode의 실행 코드에는 들어가지 않는다. [확정: PR의 `tools/real_pode/transport_cleaner/`, Codex 세 번째 검토]

- 이 판단은 판을 돌리기 전에 정한 기준이 아니라 결과를 보고 쓴 것이다. 사용자 지시는 "접촉, 교착, CLEAN_YIELD · CLEAN_HOME · CLEAN_STUCK 수, 주문 완료를 적고 한 줄로 판단"이었고, 통과 기준 수치는 없었다. [확정]
- 병합 자체는 사용자가 정한다.

## 2. Gazebo 운반 2 + 청소 1 한 판

### 2.1 조건

| 항목 | 값 |
|---|---|
| 코드 | 관제(`pc/fleet_core` · `pc/fleet_manager`) · Pode(`pode/*`) · 가짜 장치(`sim/fake_robots`) · `interfaces` · `bringup`은 팀 브랜치 `4b139357`. Gazebo 패키지 `sim/fleet_gz_sim`만 개인 저장소 `ae89155d` |
| PR 머리와의 차이 | `4b139357..769a83c5`는 `tools/real_pode/transport_cleaner`, `tools/real_pode/README.md`, `bringup/iponic_bringup/launch/pc.launch.py`(cleaners 인자)만 바꾼다. `gz.launch.py`는 `fleet_manager_node`를 직접 띄우고 `pc.launch.py`를 쓰지 않는다 |
| 실행 | `run_team_gz.sh`(이 폴더, `NEED=1 TRIES=2`). `gz.launch.py layout:=v7 scenario:=gz_v7 sim_dock_stub:=true cleaners:=pode3 gui:=false rviz:=none fleet_record:=true cleaner_follow_wall:=false` |
| 로봇 | 운반 pode1 · pode2, 청소 pode3(집 P-1), 주문 8건 |
| PC | 학원 PC, 도메인 66, `GZ_PARTITION=team_sync_1204_gz`, `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, `~/ros2camp/.heavy_run.lock` 사용 |
| 시각 | 2026-12-04 18:39:38 시작, 446 s 뒤 끝(`run_meta.txt`) |
| 판 수 | 1판. 버린 판 · 보충 판 없음(`runs.txt`). 실시간 비 0.922(버림 기준 0.9) |
| 판 끝 조건 | 출고 8건 + 첫 `CLEAN_LAP_DONE` 뒤 20 s(414 s에 도달) |

### 2.2 결과

숫자는 `analyze_base.py`(개인 저장소 `exp/gz-cleaner-baseline-2026-12-03`의 도구, 팀 `fleet_core`로 실행)가 낸 `table.md` · `summary.json`과 `fleet_check.json`에서 옮겼다.

| 항목 | 결과 | 근거 |
|---|---|---|
| 접촉 | 0. 엇갈린 표본 0, 최소 틈 로봇 0.0644 m(pode1-pode3, 112.39 s) · 벽 0.024 m · 진열대 0.0208 m | `summary.json` `touch_samples`, `gaps` [확정] |
| 교착 | 없음. 판 끝에 도달했고 `deadlock_runs`가 비었다 | `summary.json` `verdict` [확정] |
| 주문 완료 | 8/8 출고 | `summary.json` `ships` [확정] |
| CLEAN_YIELD | 14 | `summary.json` `clean_yield` [확정] |
| CLEAN_HOME | 2 (199.9 s pode1, 271.1 s pode2에 "no place out of its way") | `summary.json` `clean_home` [확정] |
| CLEAN_STUCK | 1 (204.9 s, 집으로 5 s 못 감) | `summary.json` `clean_stuck` [확정] |
| 청소 한 바퀴 | 362.4 s, 줄 14/14, 덮은 비율 0.898 | `summary.json` [확정] |
| 운반 로봇 막힘 시작 | 0 | `summary.json` `transport_block_onsets` [확정] |
| 관제가 받은 `move_plan` | 36 | `summary.json` `move_plans` [확정] |
| 구역 밖 · 구역 없음 표본 | 0 · 0 (31890 표본) | `fleet_check.json` [확정] |

- 기준선 도구의 판별 기준(`BARS`: 판마다 덮은 비율 0.90 이상, 한 바퀴 335 s 이하)으로는 이 판이 두 항목에 못 미친다(`cov_low_runs` · `lap_long_runs`에 `run_1`). [확정]
- 12-03 기준선 6판(개인 main `340222c7`. 원자료는 이 폴더에 없고 `git show origin/exp/gz-cleaner-baseline-2026-12-03:results/2026-12-03/gz_cleaner_baseline/table.md`로 읽는다)에서는 한 판(run_5: HOME 2 · STUCK 1, 379.6 s, 0.911)이 같은 모양이었고 나머지 다섯 판은 HOME 0 · STUCK 0, 259.0 ~ 307.8 s였다. [확정] 한 판만 돌렸으므로 팀 브랜치가 기준선보다 나쁜지는 이 판으로 가릴 수 없다. [추측]
- 관제 경고 사건은 4건이다: `CLEAN_HOME` 2, `CLEAN_STUCK` 1, `ROBOT_IDLE` 1(302.12 s pode1 "TO_PARK at O: no goal and nothing to wait for"). [확정] `ROBOT_IDLE`이 기준선에도 있었는지는 보지 않았다.
- 띠 길이 재생(`band_lengths.py`)은 "재생 다름"으로 나와 길이를 내지 못했다(`summary.json` `bands.same_as_recorded: false`, `extra_lines: -456`). [확정] 원인은 보지 않았다.

### 2.3 기준선과 다른 조건

아래 근거 파일은 이 폴더에 없다. 팀 저장소 `feat/sync-pode-drive-2026-12-04`(`769a83c5`)와 개인 저장소 `ae89155d`에서 읽었다.

- 팀 `pode/pode_avoidance/params/avoidance.yaml`에는 `lane:` 관측원 묶음이 없다(`grep -n lane`이 아무것도 내지 않는다). 개인 `ae89155d`의 같은 파일에는 86행에 `lane:`(토픽 `<robot_namespace>/peer_lane`)이 있다. [확정] 개인 저장소는 `5191b286` 이전 커밋 `9cb0826e`에서 이것을 더했고, PR #31과 이번 동기화는 `pode_avoidance`를 옮기지 않았다. [확정]
- `pode/pode_nav_config/launch/pode_nav_params.py` 72 ~ 74행은 yaml에 `lane`이 있을 때만 global costmap의 peer 층에 넣는다(`lane = layer.pop(PEER_LANE, None)`, `if lane is not None and name == LANE_COSTMAP`). [확정] 그래서 이 판에서는 Gazebo가 내는 선 청소 로봇 앞 띠(`gz.launch.py`의 `peer_lane_m`, cleaners가 있으면 0.30)가 운반 로봇의 global costmap에 들어가지 않았다고 본다. [추측: 코드로 읽은 것이고, 판의 costmap을 직접 보지는 않았다] 이것이 HOME · STUCK에 영향을 줬는지는 가리지 않았다. [추측]
- 실물 실행 묶음은 이 띠를 켜지 않는다고 본다: `pode_peer_obstacles/node.py` 51 ~ 52행의 기본값이 `lane_robots ""` · `lane_m 0.0`이고 63행이 둘 다 있을 때만 띠를 내며, 팀 `tools/real_pode/real_pode.launch.py` · `make_params.py` · `start.sh`에는 `lane`이 나오지 않는다. [확정: 그 파일들의 grep] 실물 로봇에서 실제 파라미터 값을 읽어 보지는 않았다. [추측]

## 3. PR의 다른 확인(12-04 15시, 요약)

| 항목 | 결과 |
|---|---|
| `colcon build`(팀 작업 공간) | 19개 패키지 성공 |
| `fleet_core` | 1979 통과, 7 xfail |
| `fleet_manager` | 329 통과 |
| `pode_fsm` | 일반 608 통과 · 6 skip, ROS 시험 79 통과 · 6 skip |
| `fake_robots` | 881 통과 · 3 skip, 1 실패(`test_an_arm_error_shows_only_after_the_result_went_out`, dev `59e063b2`에서도 같은 자리에서 실패) |
| 헤드리스 회귀(청소 로봇 없음, pode1 · pode2, v7 · d2 seed 1 ~ 6) | 12판 모두 사건 기록과 끝 자리가 dev와 같음(`headless_dev_vs_sync.json`, 도구 `headless_cmp_run.py`) |
| 실물 스크립트 시험(`transport_cleaner/test_robots.sh`, 가짜 ssh) | 29개 항목 통과 |

## 4. 자리 비움 중 정한 것

1. Gazebo 판은 팀 코드 그대로(`lane` 없음) 돌렸다. 이유: 병합 전 확인의 대상이 PR 그대로의 코드이고, `lane`을 PR에 넣으려면 팀 저장소 push가 필요한데 오늘 밤에는 하지 않기로 돼 있다.
2. 판 수는 지시대로 한 판만 돌렸다. 기준선과 견주려고 판을 더 돌리지 않았다. 이유: 지시가 "한 판"이고, 결과를 본 뒤 판 수를 늘리면 기준을 바꾸는 것이 된다.
3. PR #37 본문에 이 결과를 적었다(본문 수정이고 push가 아니다). 이유: 사용자의 낮 지시가 "PR과 보고에 적는다"였다.
4. 통합 시험이 끝났는지는 PC 프로세스(관제 `fleet_manager_node` 없음)와 다른 세션이 전한 사용자 말로 확인했다. 로봇에는 접속하지 않았다.

## 5. 사용자가 정할 것

1. PR #37을 dev에 병합할지.
2. 청소 로봇을 켠 구성을 기준선과 견줄지(같은 조건으로 6판), 그 전에 팀 `avoidance.yaml`에 `lane` 관측원을 넣을지.
3. `tools/real_pode/transport_cleaner/robots.sh`에 남은 결함 두 건(시작과 정지가 수 밀리초 간격으로 겹칠 때 정지 뒤에 출발하는 시작이 생길 수 있음. Codex 세 번째 검토): 정지 표시를 시작이 지우지 않게 바꾸는 후속 PR, 안내의 주의만으로 두기, 스크립트 빼기 가운데 하나.
4. `order_answers.on_move_plan`이 모르는 주문 · 지난 주문의 경로로 현재 경로를 덮어쓰는 결함(개인 `ae89155d`에도 있음)을 개인 저장소에서 먼저 고칠지.

## 6. 기록 위치

- 이 폴더: `table.md`, `summary.json`, `fleet_check.json`, `run_meta.txt`, `runs.txt`, `fleet_record_run_1.jsonl.gz`, `run_team_gz.sh`, `headless_cmp_run.py`, `headless_dev_vs_sync.json`.
- PC(커밋하지 않음): `~/gz_runs/team_sync_1204_gz/run_1/`(bag 107 MB, `launch.log`), Gazebo 작업 공간 `~/ros2camp/wt/team-sync-1204-gz`, 팀 작업 폴더 `~/ros2camp/wt/team-sync-1204`, 2차 판용 로컬 병합 `~/ros2camp/wt/it-1204-sync`(브랜치 `test/it-1204-sync`, push 안 함).
- 판 뒤 PC 상태(18:48): `.heavy_run.lock` 없음, `gz sim` 프로세스 없음. 디스커버리 서버와 로봇은 건드리지 않았다.
