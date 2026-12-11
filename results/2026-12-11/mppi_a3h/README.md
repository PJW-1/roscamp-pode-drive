# MPPI A3h: 장애물 옆 감속 줄이기 (2026-12-11, 판 전 준비)

- 기준(판 전 고정): `docs/mppi_a3h_criteria_2026-12-11.md`. 판(Gazebo)은 돌리지 않았다. 도는 조건 · 명령은 기준 5절.
- 12-11 04시 상태: 좁은 틈 costmap 설정 커밋 c66b51f09를 cherry-pick했다(1e758c3bc, 충돌 없음). 빌드 WSL `~/gg_build/a3h`, `run_a3h.sh check` 통과(설정 확인과 사슬 dry 출력). 단위 시험 1150 passed, 2 failed(`test_real_pode.py`의 배포 시험 둘: WSL에서 worktree `.git`이 Windows 경로라 `git ls-files`가 실패. 코드 결함 아님). 판은 집 PC 잠금 순서 5번이었으나, 좁은 틈 costmap이 main에 들어가지 않아(`feat/narrow-gap-costmap-2026-12-11` README, H4 불합격) 사용자 규칙대로 돌리지 않았다.
- 후보: A3h1 = A3g + CostCritic 무게 0.5, A3h2 = A3g + local 팽창 반지름 0.0875 · 기울기 100.0(몸 경계 3 cm 안만 비쌈, 12-11 19시 사용자 지시로 15.0에서 다시 설계, 19:4x 반지름을 외접 반지름 위로 고침, 식 · 표 · 출처는 기준 3절). 덮어쓰기 `sim/fleet_gz_sim/nav_overrides/mppi_a3h.yaml` · `mppi_a3h2.yaml`.
- 실물 원인 확인(bag 없이): `real_1210_speed/`(goal 앞 0.3 m를 뺀 표 `speed_end_skip_0.3.md`). 요약은 기준 2절.

| 파일 | 하는 일 |
|---|---|
| `plan_a3h.txt` | 칸 여덟 개(장면마다 A3h · A3h2) |
| `scenes/` | V4s 사본(카트가 costmap에 보인 뒤 goal, 돌아가기 RPP)과 옆면 카트 장면 |
| `scripts/run_a3h.sh` | 집 PC WSL 빌드 · 확인 · 사슬 · 판정 |
| `scripts/check_setup.py` | 판 전 설정 확인(좁은 틈 costmap · 1 cm 지도 · 덮어쓰기 합친 값) |
| `scripts/a3h_judge.py` | 판정(시연 기준 다섯 + 안전 + 바꿀 이유), 사슬 멈춤 판단(`--gate`) |
| `scripts/clearance_speed.py` | 실물 움직임 CSV의 거리 구간별 속도 |
| `scripts/gap_cost_table.py` | A3h2 기울기 계산표 |
| `scripts/costcritic_along.py` | 간 길의 CostCritic 근사 비용 기록(준비만, bag에 아직 안 돌림) |
| `scripts/test_a3h_tools.py` | 위 도구 시험(`python3 -m pytest -q results/2026-12-11/mppi_a3h/scripts`) |

## 판 결과 (12-11 집 PC, 잠금 순서 5번, 판정은 기준 4절 그대로)

- 판 대상: `exp/mppi-a3h-2026-12-11` **1f906fccf**(작업 트리 깨끗함을 Windows git으로 확인). 사슬 기록(`chain.log`)의 커밋 칸 "-dirty"는 WSL git이 Windows worktree를 읽지 못해 생긴 표시다. 좁은 틈 costmap은 병합이 아니라 설정 커밋 c66b51f09의 cherry-pick **1e758c3bc**로 들어 있다(costmap 설정만 들였다. 이 브랜치는 MPPI 실험 브랜치 계보라 제품 코드가 개인 main과 많이 다르며, 이 판 결과를 main 코드의 결과로 읽으면 안 된다). 설치 WSL `~/gg_build/a3h/install`, 덮어쓰기는 이 트리의 `sim/fleet_gz_sim/nav_overrides/mppi_a3h.yaml` · `mppi_a3h2.yaml`, 도메인 84, 원자료 `~/gz_runs/mppi_a3h_2026-12-11`.
- 시각: 21:13:21 ~ 22:14:00, 칸 1(`~/ros2camp/.heavy_run.lock`)을 사슬 끝까지 쥠. 칸마다 gate(기준 4.5절)는 모두 "계속".
- 유효 판: 80구간 모두 실시간 비 ≥ 0.994(판정 도구와 같은 셈 (t_end − t_start) / wall_s). 보충 칸 없음.
- 판정 표 원본: [`judge/summary.md`](judge/summary.md) · `judge/summary.json`, 칸별 · 넘겨받기 기록 `judge/<칸>/`.

**결론: 월요일 후보는 A3g 그대로**(A3h1 · A3h2 모두 "미달", 기준 4.4절 "통과 후보가 없으면 A3g").

- **판 전제 하나를 기준 문장대로 채우지 않았다.** 기준 4.1절과 5절은 "좁은 틈 costmap이 들어간 개인 main을 이 브랜치에 합친 뒤" 돌리라고 적었지만, 실제로는 main을 합치지 않고 main의 costmap 커밋 c66b51f09만 cherry-pick(1e758c3bc)해 돌렸다.
  - 두 커밋의 변경은 줄 위치만 다르고 내용이 같다(14개 파일, `results/` · `docs/` 밖 diff를 맞대어 확인).
  - 설치본에서 좁은 틈 값(local 칸 · 발자국 · 1 cm 지도 · 덮어쓰기 합친 값)은 `check_setup.py`가 판 전에 확인했다("check_setup: OK").
  - 그러나 main의 다른 변경(12-10 팀 dev 동기화 등)은 이 판 트리에 없다. 그러니 이 결과는 "MPPI 실험 브랜치 + 좁은 틈 costmap"에서 잰 것이다. "main을 합친 트리"에서 잰 결과로 읽지 않는다.
  - 판정 수치에 4.3 · 4.4절을 적용한 결론은 위와 같다.

| 후보 | 시연 기준 1 ~ 5 | 6 안전(몸 최소 거리 ≥ A3g − 0.005 m) | 7 바꿀 이유(10 ~ 15 cm 평균 명령 속도 > A3g × 1.10) | 등급 |
|---|---|---|---|---|
| A3h1(controller만) | 다섯 모두 채움 | **못 채움**: v4s_wide 0.031 < 0.033 (A3g 0.038). 나머지 장면은 채움(two 0.029 · hall 0.038 · side 0.032) | 못 채움: 0.112 / 0.108 = 1.04배 | 미달 |
| A3h2(3 cm 팽창) | **4번 못 채움**(회전 시간 ≤ 같은 장면 RPP + 1.0 s): v4s_two 3.910 > 3.891, v4s_hall 4.210 > 3.868, v4s_side 4.132 > 4.114 | 채움 | 못 채움: 0.115 / 0.108 = 1.06배 | 미달 |

- 장면 · controller마다 성공 5/5, 접촉 0, 10 s 멈춤 0이다(네 장면 × 네 controller 모두). 못 채운 것은 회전 시간 · 안전 거리 · 속도 비율이다.
- 읽을 때 볼 것(판정에 안 씀):
  - A3h2의 회전 시간 초과는 v4s_two · v4s_side에서 0.02 s로 아슬아슬하고, v4s_hall은 0.34 s로 뚜렷하다. A3h2는 장면마다 회전 평균이 A3g보다 0.08 ~ 1.04 s 길다.
  - 바꿀 이유(속도)는 두 후보 모두 A3g보다 4 ~ 6 % 빨랐지만 문턱 10 %에 못 미쳤다. A3h 설계 목표(장애물 옆 감속 줄이기)를 이번 장면에서는 보이지 못했다.
  - A3h1은 v4s_two · v4s_hall에서 A3g보다 장애물에서 멀리 지났지만(0.029 · 0.038 대 0.022), v4s_wide에서 0.7 cm 가까웠다.
- 사용자 12-11 21:50 결정(A3h2 값 받아들임)은 판 전에 커밋된 값에 대한 것이고, 이 판정은 그 값으로 돈 결과다.
