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
