# 좁은 틈 costmap을 main으로 (2026-12-11, 집 PC 창 3)

기준은 [`criteria.md`](criteria.md)에 있다(판 전 커밋). 이 문서는 진행 상태와 결과를 적는다.

## 지금 상태

| 단계 | 상태 | 결과 |
|---|---|---|
| 설정 옮기기 | 끝(c66b51f09) | local 1.25 cm · 창 2 m, 전역 발자국 0.056, 실물 · 시뮬 기본 전역 지도 a1(1 cm) |
| 단위 · launch 시험 | 끝 | 통과(아래) |
| 헤드리스 | 끝(02:31) | 통과: 새 costmap 실패 다리 0/25 |
| 판 전 검토(Codex) | 끝(02:4x) | 지적 5건 확인 · 처리(`criteria.md` "판 전 검토") |
| Gazebo 회귀 | 기다림(도구 옮기는 중) | - |
| main 병합 | 회귀 결과에 따라 | - |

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

## Gazebo 회귀

(판을 돌린 뒤 적는다)
