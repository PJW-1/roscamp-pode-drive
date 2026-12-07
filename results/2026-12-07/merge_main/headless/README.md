# 12-07 main 병합 1단계: 새 기본값 헤드리스 80판 결과

**판정: 합격.** 기준은 판 전에 커밋한 `CRITERIA.md`(커밋 `34768f37`)이고, 결과를 본 뒤 바꾸지 않았다.

- 판 코드: `e335f470`(따로 된 작업 폴더 `git worktree add --detach`), 학원 PC, `nice -n 19 --jobs 2`, 13:22:34 ~ 13:23:44.
- 원자료: `runs_new_default.json`(이 폴더). 표: `tables_raw.md`(eta-plan-wait의 `analyze.py`를 고치지 않고 돌린 출력. 그 도구가 갈래 이름 `eta`만 읽으므로 이 판을 `eta` 자리에 넣었다).

| 기준 | 결과 | 판정 |
|---|---|---|
| 주문 끝 | 80/80, 900 s 넘김 0 | 지킴 |
| 멈춤(90 s 사건 없음) | 0판 | 지킴 |
| 실패 사건 합 | 0 | 지킴 |
| 불변식 위반 | 1건, `d2_default` seed 4 하나뿐 | 지킴 |

- [확정] 80판 모두 관제 사건 SHA-1이 12-05 eta-plan-wait의 `eta` 갈래(`results/2026-12-05/eta_plan_wait/runs/runs_eta.json`, 같은 플래그 `eta_from_plan: true`)와 같다. 그러니 robots.sh · on-move-plan-stale · clean-wait(끔) 병합과 충돌 손질은 헤드리스 동작을 바꾸지 않았다. 남은 위반 한 건도 사건이 같으므로 12-05에 확인한 `I5_STANDING pode1 93.4 s`(main에도 있음)와 같은 것이다.
- 적기만 하는 것: ETA MAE nav_goal 전체 3.072 s(표본 26181), 경로가 0.1 m 넘게 긴 표본 4.695 s(표본 1277). eta-plan-wait README의 eta 갈래 값(3.072 s, 4.695 s)과 같다. 주문 완료 평균 221.8 s(default 203.7, no_cleaner 194.5, d2_default 242.2, d2_no_cleaner 246.7). `SILENT_STALL` · `ROBOT_IDLE` 0.
