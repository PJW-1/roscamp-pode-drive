# 12-11 FollowWall 가장자리 벽-벽 모서리 원호(칸 N2) 결과 폴더

- 계획과 판 전 기준: `docs/follow_wall_gap4_plan_2026-12-10.md` 8절(8.4 판 전 기준, 5절과 같고 낮춘 것 없음).
- 도구: `results/2026-12-10/fw_gap4/scripts/`의 `--corner`(사슬 `chain_gap4.sh --corner`, 헤드리스 `headless_gap4.sh --corner`, 판 `run_gap4.sh --corner`, 셈 · 판정 `analyze_gap4.py --corner`), 기준 파일 `criteria_gap4_corner.json`. 돌리는 법은 `results/2026-12-10/fw_gap4/README.md`의 "집 PC에서 이어 돌리는 법"에 적었다.
- 12-10 판(칸 O · N) 폴더와 겹치지 않게 이 폴더와 판 폴더 `~/gz_runs/fw_gap4_corner_1211*`를 쓴다.
- main에 병합하지 않고 배포하지 않는다.
- **지금 상태(12-11 03:41): Gazebo 판(O 5판 · N2 5판, 잠금 순서 7번)은 돌지 않았다.** 집 PC Gazebo 잠금 순서(사용자 12-11)는 "좁은 틈 costmap이 main에 들어가기 전에는 Gazebo 판을 시작하지 않는다"이다. 창 3의 좁은 틈 costmap 회귀(잠금 1번)가 12-11 03:37에 H4 셋째 판의 판 전 항목 "pode_fsm 죽음 0"으로 불합격 처리되어(실행기가 판을 끝낼 때 보낸 SIGINT로 끝 코드 −2가 남은 것으로 보이나 판 전 기준대로 불합격) main에 병합되지 않았다. 그래서 이 판은 사용자 결정 전까지 돌지 않는다. 판 전 준비(코드 · 단위 시험 · 헤드리스 · Codex 검토와 고침 `130741f5a`)는 끝났다.
  돌리는 법(집 PC): 이 worktree에서 사슬을 부르면 배포 도구 시험 둘(3절)이 WSL git 때문에 실패해 단위 시험에서 멈춘다. `git clone --shared /mnt/c/Users/pjw/ros2camp/pode-drive/.git <WSL 폴더> -b exp/fw-gap4-2026-12-10`으로 받은 WSL 클론에서 `bash results/2026-12-10/fw_gap4/scripts/chain_gap4.sh --corner`를 돌리고(빌드 폴더 `W`는 사슬이 자기 작업 트리를 넘긴다), 결과를 이 worktree로 옮겨 커밋한다.

## 1. 만든 것 (계획서 8.5의 1 · 2)

- 관제 설정 `clean_edge_corner_radius_m`(`fleet_params.yaml`, 기본 0). 0이면 지금 경로 그대로이고, 0이 아니면 0.10 ~ 0.15만 받는다. 키 없는 옛 파일은 0으로 읽는다 [확정, 시험 `test_params_validate.py`].
- 계획기: 가장자리 다리에서 두 바깥 벽의 가장자리 선이 만나는 안쪽 모서리 점만 그 반지름의 원호 점(`ARC_STEP_M` 0.01 m 간격)으로 바꾼다(`coverage.wall_corner_arcs`). 양옆 선분이 허락하는 만큼만 쓴다. 진열대 모서리, 재연결 점, 줄 다리, 이동 경로는 그대로다 [확정, 시험 `test_coverage_edge.py`, `test_zone_clean_edge.py`].
- v7 목표 4 cm에서 바뀌는 곳은 2번 다리의 (1.884, 0.096) 한 곳이다. 반지름 0.12 m 원호 점 20개(중심 (1.764, 0.216))가 들어가고, 0 · 1 · 3번 다리와 줄 · 이동 경로는 바뀌지 않는다 [확정].

## 2. 헤드리스 (12-11 집 PC, 빌드 9d4f7c74, 도메인 38)

결과 폴더 `~/gz_runs/fw_gap4_corner_1211_headless_9d4f7c74c`(WSL, git에 없음). 판정은 `headless_check.py`, 합격 조건은 계획서 5.1과 8.4 [확정]:

| 설정 | 판 시간 | `CLEAN_EDGE_DONE` | 보낸 가장자리 다리 | `CLEAN_LAPS_END` | 바깥 벽에 가장 가까운 경로 점(몸 중심) | 모서리 점 | 원호 점 | 판정 |
|---|---|---|---|---|---|---|---|---|
| N2(틈 0.04, 모서리 0.12) | 125 s | `lap 1: 4/4 edge legs, skipped []` | 0 ~ 3 넷 | 있음 | 0.0960 m(기준 0.096 ± 0.001) | (1.884, 0.096) 없음 | 20 | 합격 |
| O(틈 0.03, 모서리 0) | 126 s | `lap 1: 4/4 edge legs, skipped []` | 0 ~ 3 넷 | 있음 | 0.0860 m(기준 0.086 ± 0.001) | (1.894, 0.086) 있음 | 0 | 합격 |

- 두 판 모두 합격했으므로 Gazebo 판(계획서 8.4, O 5판 · N2 5판)으로 갈 수 있다. Gazebo 판은 아직 돌리지 않았다(메인 세션이 잠금 순서에 맞춰 돌린다).

## 3. 단위 시험 (12-11 집 PC, 빌드 9d4f7c74, 도메인 38)

사슬과 같은 세 묶음. 결과 폴더 `~/gz_runs/fw_gap4_corner_1211_unit_9d4f7c74c`.

| 묶음 | 결과 |
|---|---|
| 관제(`pc/fleet_core/test`) | 2295 passed, 5 xfailed |
| 시뮬 · nav 설정 · 도구(`test_lidar_near`, `test_launch_wiring`, `test_nav_config`, `test_nav2_launch`, `tools/test/test_real_pode.py`) | 561 passed, 2 failed |
| 판 도구(`test_analyze_gap4`, `test_watch_run`, `test_run_lib`, `test_build_gap4`, `test_breakdown_2b`, `test_env_gap4`) | 102 passed |

- 실패 둘(`test_deploy_copies_every_repo_dependency`, `test_deploy_rollback_marks_changed_files_newer`)은 집 PC 환경 탓이다 [확정]: 시험과 `tools/real_pode/deploy.sh`가 `git -C <작업 트리> ls-files`를 부르는데, 윈도에서 만든 작업 트리는 WSL git이 못 읽어 끝 코드 128로 끝난다. 이 브랜치의 바꿈과는 관계없다. 윈도 Python으로 돌리면 앞 시험은 경로 구분자(`\` · `/`)만 달라 실패하고(목록 내용은 같다), 뒤 시험은 건너뛴다.
- 그래서 집 PC에서 `chain_gap4.sh --corner`를 그대로 부르면 단위 시험 단계에서 멈춘다 [확정]. 판 도구에는 고친 git 읽기(`rgit`)를 `tools/real_pode`에는 넣지 않았다(로봇 배포 도구라 이 일 밖). 사슬을 돌리기 전에 메인 세션이나 사용자가 정한다: 배포 도구에도 같은 고침을 넣을지, 이 PC에서 작업 트리를 WSL git으로 만들지, 이 두 시험을 집 PC에서 빼고 돌릴지.
