# 회전 안전 3회차 (2026-12-11, 집 PC)

- 판 전 기준: `criteria_round3.md`(판 전 커밋). 판 스크립트: `run_round3.sh <빌드 커밋>`(WSL 안에서, 판 폴더 `~/gz_runs/rs1211`, 기록 `run_all.log`). 판 도구는 `../../2026-12-10/rotate_safe_gz/scripts/`.
- 이번 고침(사용자 결정 12-11): 옮기는 GO 길을 꺾는 점마다 끊어 제자리 돌기 → 곧은 조각으로 보냄, 옮기기 경로를 `/<로봇>/rotate_guard/path`로 bag에 기록, global · local costmap도 bag에 기록, 다리마다 옮기기 3번(`rotate_guard_max_fixes`), 넘으면 BLOCKED(`why=max_fixes`), 판정 도구 카트 놓인 시각 `first_model`. 운반 칸(tfix · tnav)은 이 큐에 없다. 자세한 것은 `criteria_round3.md` 2절과 `docs/rotate_safe_design_2026-12-10.md` 18절.
- 느슨해진 것(결정 3을 읽은 방식): 옮기기를 시작할 때 접은 복구의 시도 횟수를 돌려준다. 한 다리의 복구 시도가 예전보다 많을 수 있으나 옮기기 3번이 상한이다(Codex 앞선 지적 P1도 이것으로 풂). 엄해진 것: `rotate_guard_aim_rad` 0.20 → 0.12, `aim_unsettled` · `max_fixes` 멈춤.
- 확인(12-11, 브랜치 끝 `1c04cbd1d`): pode_fsm 836 passed · 6 skipped, 판 도구 153 passed(WSL). Codex 검토 한 번과 고친 뒤 재검토 두 번, 마지막 고침(AIM 수를 조각마다 다시 셈, 한 줄)은 직접 확인.
- 판 전에 더한 것(사용자 결정 12-11 19시, 출처: 팀원 회피 코드 `sensor_fusion_space_avoid` v5.6.3의 아이디어 `path_metrics` · `rotation_clear` · `checked_candidate` · `failed_turns` · `failed_paths` · `[LOOP DETECTED]`, 코드 복사 없음). 둘 다 기본 끔이고 `run_round3.sh`의 `CLEAN_FSM`에서만 켠다. 자세한 것은 `criteria_round3.md` 2.1절과 설계 19절.
  - 직사각형 몸 쓸기 검사(`rotate_guard_swept`): 모든 제자리 회전에서 기존 검사에 더해, 도는 방향 기준 −2° ~ 목표 +2°를 2° 이하 간격으로 0.12 × 0.112 m 직사각형(가운데 x −0.018, 회전 중심 `base_footprint`)과 LETHAL 칸 사이 부호 있는 거리 ≥ 0.03 m를 요구한다. 새 검사 때문에 서면 `why=swept`.
  - 실패한 옮기기 기억(`rotate_guard_fix_memory`): 실패한 옮겨 갈 자세(±0.025 m, ±10°)는 다시 고르지 않고, 같은 자리에서 이미 두 번 옮겼는데 또 옮기려 하면 `why=loop`로 BLOCKED(그 다리는 더 옮기지 않음). 다리마다 비움. 옮기기 3번 상한은 그대로.
  - 기록만(판정에 넣지 않음): `kind=fix_n`(다리별 옮기기 수) · `kind=memory_skip` · `kind=swept` 줄, `rs_judge.py`의 `rotate_guard.fix_n_by_leg` · `fix_n_max` · `memory_skip` · `swept` · `why`.
  - 느슨해진 것 없음. 꺼져 있으면 명령 · 로그가 전과 같다(시험으로 확인).
  - 확인(12-11 밤, WSL, 도메인 37): 새 시험은 고치기 전 코드에서 실패(pode_fsm은 import 오류, 판 도구 2개는 KeyError). 고친 뒤 pode_fsm 851 passed · 6 skipped, 판 도구 155 passed.
  - Codex 검토(665af22bb..8d441f96d) 확정 지적 셋 고침(엄해지는 쪽만): (1) 표본 사이 오차 상한 2·r·sin(Δ/4)(약 1.7 mm)을 문턱에 더해 회전 전체에서 3 cm. (2) `why=loop`로 선 다리는 끝날 때까지 더 옮기지 않음(`max_fixes`와 같은 취급). (3) 맴돎 기록은 실제로 옮기기를 시작할 때만(옮기지 않고 풀린 막힘은 세지 않음). 재검토(8d441f96d..f32e52ed9) 지적 하나 고침: 방문 기록과 맴돎 판정을 옮기기의 첫 경로(AIM · GO · TURN)를 실제로 보내는 자리로 옮김(AIM 앞에서 막혀 보내지 못한 옮기기는 방문이 아님).

## 지금 상태(12-11 03:41)

**Gazebo 판(cartq · cartw · cartn 각 5판, 잠금 순서 6번)은 돌지 않았다.** 집 PC Gazebo 잠금 순서(사용자 12-11)는 "좁은 틈 costmap이 main에 들어가기 전에는 Gazebo 판을 시작하지 않는다"이다. 창 3의 좁은 틈 costmap 회귀(잠금 1번)가 12-11 03:37에 H4 셋째 판의 판 전 항목 "pode_fsm 죽음 0"으로 불합격 처리되어(실행기가 판을 끝낼 때 보낸 SIGINT로 끝 코드 −2가 남은 것으로 보이나 판 전 기준대로 불합격) main에 병합되지 않았다. 그래서 이 판은 사용자 결정 전까지 돌지 않는다.

돌릴 때: costmap이 main에 들어가면 그 main을 이 브랜치에 merge하고 push한 뒤, WSL에서 이 작업 트리 루트로 가서(`cd /mnt/c/Users/pjw/ros2camp/wt/rotsafe-1210`) `bash results/2026-12-11/rotate_safe_gz/run_round3.sh <merge 뒤 커밋>`. 스크립트 자체는 이 작업 트리에 있고, 빌드할 커밋은 `/mnt/c/Users/pjw/ros2camp/pode-drive`(WSL git이 읽을 수 있는 본 저장소)에서 찾으므로 Windows worktree 문제는 없다.
