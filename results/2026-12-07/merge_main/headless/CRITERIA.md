# 12-07 main 병합 1단계: 새 기본값 헤드리스 판정 기준 (판 전)

작업 브랜치 `merge/main-2026-12-07`, 판 코드 커밋 `e335f470`(robots.sh · on-move-plan-stale · clean-wait · eta-plan-wait 병합과 `eta_from_plan` 기본 켬). 이 문서는 판을 돌리기 전에 커밋한다. 결과를 본 뒤 고치지 않는다(사용자 지시 12-07 13:03, 2절 (8)).

## 1. 판 조건

- 판 도구: `results/2026-12-05/eta_plan_wait/run_compare.py`(eta-plan-wait 브랜치에서 들어온 그대로, 고치지 않음).
- 조건 4개(`default`, `no_cleaner`, `d2_default`, `d2_no_cleaner`) × seed 1~20 = 80판. 판 끝은 그 도구 그대로(운반 주문이 모두 끝남, 90 s 동안 관제 사건 없음, 900 s 가운데 먼저).
- 설정은 새 기본값 그대로다. `--set`을 주지 않는다(`eta_from_plan` 켬, `queue_spot_wait` 끔, `clean_wait_first_order` 끔).
- 학원 PC(Linux), 판 코드를 고정한 따로 된 작업 폴더(`git worktree add --detach … e335f470`), `nice -n 19`, `--jobs 2`. ROS를 쓰지 않는다.
- 명령: `nice -n 19 python3 run_compare.py --root <그 작업 폴더> --arm new_default -c default no_cleaner d2_default d2_no_cleaner --seeds 1-20 --jobs 2 --out runs/runs_new_default.json`.

## 2. 판정 (모두 지켜야 합격)

1. 주문 끝 80/80(모든 판에서 운반 주문이 모두 끝남, 900 s 넘김 0).
2. 멈춤(90 s 사건 없음) 0판.
3. 실패 사건 0: `ROBOT_ISOLATED`, `GOAL_FAILED`, `DOCK_FAILED`, `RETREAT_FAILED`, `ROBOT_TIMEOUT`, `DEADLOCK_SEEN`의 합.
4. 불변식 위반(`ZoneWorld.violations`)은 main에도 있는 `d2_default` seed 4 한 건(`I5_STANDING pode1`)만. 다른 판에 하나라도 있거나 그 판에 다른 위반이 더 있으면 불합격.

## 3. 적기만 하는 것

- ETA MAE(그 도구의 정의, nav_goal 전체 · 경로가 곧은 선보다 0.1 m 넘게 긴 표본)를 eta-plan-wait README의 eta 갈래 값(nav_goal 3.072 s, 긴 경로 4.695 s)과 나란히 적는다. 판정에 쓰지 않는다.
- `SILENT_STALL` · `ROBOT_IDLE` 경고 수, 주문 완료 시간 평균.
