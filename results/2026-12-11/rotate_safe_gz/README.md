# 회전 안전 3회차 (2026-12-11, 집 PC)

- 판 전 기준: `criteria_round3.md`(판 전 커밋). 판 스크립트: `run_round3.sh <빌드 커밋>`(WSL 안에서, 판 폴더 `~/gz_runs/rs1211`, 기록 `run_all.log`). 판 도구는 `../../2026-12-10/rotate_safe_gz/scripts/`.
- 이번 고침(사용자 결정 12-11): 옮기는 GO 길을 꺾는 점마다 끊어 제자리 돌기 → 곧은 조각으로 보냄, 옮기기 경로를 `/<로봇>/rotate_guard/path`로 bag에 기록, global · local costmap도 bag에 기록, 다리마다 옮기기 3번(`rotate_guard_max_fixes`), 넘으면 BLOCKED(`why=max_fixes`), 판정 도구 카트 놓인 시각 `first_model`. 운반 칸(tfix · tnav)은 이 큐에 없다. 자세한 것은 `criteria_round3.md` 2절과 `docs/rotate_safe_design_2026-12-10.md` 18절.
- 느슨해진 것(결정 3을 읽은 방식): 옮기기를 시작할 때 접은 복구의 시도 횟수를 돌려준다. 한 다리의 복구 시도가 예전보다 많을 수 있으나 옮기기 3번이 상한이다(Codex 앞선 지적 P1도 이것으로 풂). 엄해진 것: `rotate_guard_aim_rad` 0.20 → 0.12, `aim_unsettled` · `max_fixes` 멈춤.
- 확인(12-11, 브랜치 끝 `1c04cbd1d`): pode_fsm 836 passed · 6 skipped, 판 도구 153 passed(WSL). Codex 검토 한 번과 고친 뒤 재검토 두 번, 마지막 고침(AIM 수를 조각마다 다시 셈, 한 줄)은 직접 확인.

## 지금 상태(12-11 03:41)

**Gazebo 판(cartq · cartw · cartn 각 5판, 잠금 순서 6번)은 돌지 않았다.** 집 PC Gazebo 잠금 순서(사용자 12-11)는 "좁은 틈 costmap이 main에 들어가기 전에는 Gazebo 판을 시작하지 않는다"이다. 창 3의 좁은 틈 costmap 회귀(잠금 1번)가 12-11 03:37에 H4 셋째 판의 판 전 항목 "pode_fsm 죽음 0"으로 불합격 처리되어(실행기가 판을 끝낼 때 보낸 SIGINT로 끝 코드 −2가 남은 것으로 보이나 판 전 기준대로 불합격) main에 병합되지 않았다. 그래서 이 판은 사용자 결정 전까지 돌지 않는다.

돌릴 때: costmap이 main에 들어가면 그 main을 이 브랜치에 merge하고 push한 뒤, WSL에서 이 작업 트리 루트로 가서(`cd /mnt/c/Users/pjw/ros2camp/wt/rotsafe-1210`) `bash results/2026-12-11/rotate_safe_gz/run_round3.sh <merge 뒤 커밋>`. 스크립트 자체는 이 작업 트리에 있고, 빌드할 커밋은 `/mnt/c/Users/pjw/ros2camp/pode-drive`(WSL git이 읽을 수 있는 본 저장소)에서 찾으므로 Windows worktree 문제는 없다.
