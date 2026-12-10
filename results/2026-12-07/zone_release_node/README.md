# 구역 놓기 node 갈래 고침: 결과 (2026-12-07)

브랜치 `fix/zone-release-node-2026-12-07`(바탕 main `97d5d189`, push 안 함). 기준은 판 전에 커밋한 `CRITERIA.md`(`adca9ba8`)이고, 결과를 본 뒤 바꾸지 않았다.
표시: [확정] = 명령 출력이나 파일로 직접 확인, [추측] = 확인하지 않은 설명.

## 1. 고친 것

| 커밋 | 내용 |
|---|---|
| `99231cec` | 실패 시험: d2 N_W → X_W(WORK_DOCK), N_E → X_E(OUT_DOCK) 옆을 지나는 중 갈림목 5 cm 안 보고 셋 → 도크를 놓으면 안 됨(order 끔 · 켬) |
| `838e123d` | O_OUT 시험을 "떠나는 중"(다음 edge 허락받음 → 보고 위치)과 "서 있음"(허락 기다림 → 노드 좌표)으로 나눔. 늦은 보고 xfail(strict) 2개를 실패 시험으로 바꿈 |
| `2d0b2f3c` | `pc/fleet_core/fleet_core/traffic/zone/progress.py:121` node 갈래에 `not self._leaving(m)`을 더함. `_leaving`(같은 파일 139 ~ 143행)은 `route.done < route.granted`(허락받은 다음 edge가 남음)이면 참. 이미 있는 상태 값만 쓴다. 허락이 남았지만 아직 서 있는 애매한 경우는 보고 위치로 잰다(늦게 놓음) |
| `b52983ac` | 지도 검사 경고 `zone_side_warnings`(`fleet_map/checks.py`), `FleetMap.side_warnings`로 따로 두고 로그에 찍음. 동작 변경 없음 |

- [확정] 고침 전 새 시험 출력(`raw/prefix_fail.txt`): `4 failed` — `assert [(8.4, 0.059)...] == []`(8.4 s에 도크에서 0.059 m인데 놓음).
- [확정] 고침 뒤 `test_zone_release.py` 28 통과. node 갈래를 아예 끄면 "서 있음" 시험 2개가 실패해, 서 있는 로봇의 노드 좌표 규칙도 시험이 지킨다.

## 2. 지도 경고 목록 (몸 반경 0.085 m, 시험으로 고정)

[확정] 기준 숫자(d2 8, v7 2)와 같았다.

| 지도 | 길(path: from → to) | 구역 | 길 가운데 선과의 거리 |
|---|---|---|---|
| d2 | work_in: N_W → X_W | WORK_DOCK | 0.050 m |
| d2 | out_in: N_E → X_E | OUT_DOCK | 0.050 m |
| d2 | express: X_W → X_E | WORK_DOCK | 0.050 m |
| d2 | express: X_W → X_E | OUT_DOCK | 0.050 m |
| d2 | express: X_E → X_W | WORK_DOCK | 0.050 m |
| d2 | express: X_E → X_W | OUT_DOCK | 0.050 m |
| d2 | j_w_down: X_W → N_W | WORK_DOCK | 0.050 m |
| d2 | j_e_down: X_E → N_E | OUT_DOCK | 0.050 m |
| v7 | out_in: O_IN → O | EXPRESS | 0.065 m |
| v7 | express: W_X → O_X | HALL | 0.075 m |

## 3. 판 결과

### (a) 전체 시험 — 다시 돌려 통과(첫 판에 실패 1)

빌드 `ws_zone1`(20 패키지 rc 0), 도메인 73, precheck rc 0. 원자료 `raw/full_tests_summary.txt`.

| 묶음 | 결과 | merge 보고 3절 |
|---|---|---|
| `pc/fleet_core` | 2095 passed, 5 xfailed | 2085 · 7 xfailed (새 시험 10, xfail 2개를 시험으로 바꿈) |
| `pc/fleet_manager` | 첫 판 **1 failed** · 360 passed, 다시 361 passed | 361 |
| `pode/pode_fsm` | 746 passed · 6 skipped, `test_ros_*` 14파일 따로 모두 통과(89 passed · 6 skipped) | 같음 |
| `pode/pode_nav_config` | 188 passed | 같음 |
| `sim/fleet_gz_sim` | 698 passed | 같음 |
| `sim/fake_robots` | 1254 passed · 1 skipped · 30 xfailed, ROS 11파일 210 passed | 같음 |
| `tools/test` · `tools/fpcr_bench` | 545 passed · 1 skipped, 21 passed | 같음 |
| `test_robots.sh` | 67항목 통과, 실패 0 | 같음 |

- 첫 판 실패: `test_scenario_finishes_and_matches_the_contract[operator_recovery]`, `ORDER_REQUEUED` 1(기대 2), 그 밖의 검사 · 안전 위반 0, 시나리오 330 s(평소 72 s). `raw/fm_first_failure.txt`.
- [확정] 같은 묶음을 다시 돌림: 361 passed(`raw/fm_rerun.txt`). `operator_recovery`만 따로: 고침 3/3, main(`97d5d189`을 따로 빌드) 3/3 통과(`raw/oprec_*.txt`). 같은 실패가 두 번 나오지는 않았다.
- [추측] 첫 판은 같은 PC의 Gazebo 판들과 겹쳐 부하가 컸고(부하 평균 9 안팎) 시나리오가 4.5배 느렸다. 68 s의 pode1 들어내기 때 pode1이 주문을 쥐지 않아 다시 넣기가 한 번 적었던 것으로 본다. 고침과의 관계는 확인하지 않았다.
- [확정] 주 세션 추가 확인(19:20 ~ 19:34, Gazebo G9 판과 겹친 부하): 고침 빌드(`ws_zone1`, 머리 `585836c0`)로 `operator_recovery` 10판 10/10 통과, 모두 72 ~ 73 s(`raw/oprec_fix10.txt`). 고침 쪽 합계 13/13, main 3/3. 첫 판 실패의 원인은 밝히지 못했다. `ORDER_REQUEUED`는 로봇을 치우거나 격리할 때 그 로봇에 주문이 묶여 있으면 나는 사건이라(`pc/fleet_core/fleet_core/orders/faults.py:45`, `:89`) 구역 놓기 코드와 직접 이어지지는 않고 조작 시점에 민감하다. 판 전 기준 2절("원인을 적고, 같은 실패가 두 번이면 멈춘다")대로 같은 실패가 다시 나오지 않아 (a)를 통과로 본다.

### (b) shared_lane_failure 20판 — 합격

| 갈래 | 판 코드 | 통과 | 위반(early · near) |
|---|---|---|---|
| main+고침 | `adca9ba8`(빌드 `ws_zone1`) | 10/10 | 0 · 0 |
| 2단계+고침 | `tmp/s2-plus-zone-fix-1207` `da89eb4d`(= `92741db4` + 고침 3커밋 cherry-pick, 로컬만) | 10/10 | 0 · 0 |

[확정] 20판 모두 rc 0, `safety.json` early 0 · near 0, `released from` 줄 0. 2단계 고침 전 4/10 실패(merge 보고 8.6)와 견줌. 원자료 `raw/slf_fix.txt`, `raw/slf_s2.txt`.

### (c) 헤드리스 80판 — 합격

판 도구 `results/2026-12-05/eta_plan_wait/run_compare.py`(두 사본이 같음을 `cmp`로 확인), `--jobs 2`, 도메인 72, precheck rc 0. 판정 `raw/judge_headless.py`, 출력 `raw/judge.txt`, 원자료 `raw/runs_main.json` · `raw/runs_fix.json`.

| 기준 | main `97d5d189` | 고침 `b52983ac` | 판정 |
|---|---|---|---|
| 주문 끝 | 80/80 | 80/80 | 지킴 |
| 멈춤 · 900 s 넘김 | 0 · 0 | 0 · 0 | 지킴 |
| 실패 사건 | 0 | 0 | 지킴 |
| 불변식 위반 | `d2_default` seed 4 한 건 | 같음 | 지킴 |
| 주문 완료 평균 default | 203.7 s | 202.7 s (−0.47 %) | 한계 +3 % 지킴 |
| no_cleaner | 194.5 s | 194.6 s (+0.02 %) | 지킴 |
| d2_default | 242.2 s | 242.4 s (+0.08 %) | 지킴 |
| d2_no_cleaner | 246.7 s | 246.7 s (−0.00 %) | 지킴 |
| 80판 전체 | 221.8 s | 221.6 s (−0.08 %) | 한계 +2 % 지킴 |
| 대기 자리 기다림 합 | 0 | 0 | 같음 |

- [확정] main 값은 merge 보고 4절(221.8 s, 조건별 같은 값)과 같다. 관제 사건 SHA-1이 main과 같은 판 51/80(적기만).
- [확정] ETA MAE(판 전 기준에서 "적기만"): 판 도구 `run_compare.py`가 남기는 판 기록(`raw/runs_*.json`)에 ETA 값이 없어 이 판으로는 낼 수 없다. 판 도구는 기준대로 고치지 않았다.

## 4. 옮긴 차이

- 헤드리스는 작업 폴더(`git worktree add`) 대신 `git archive`로 푼 사본을 `--root`로 줬다(파일은 같은 커밋).
- `operator_recovery` 비교용 main 빌드 `ws_zone1_main`(풀어 둔 main 사본으로 빌드)을 더 만들었다.

## 5. 남은 지적

1. [확정] 고침은 "갈림목 근처 잡음 보고" 길만 막는다. 하네스(잡음 없음)에서 pode1은 N_W에 서서 돌 때 실제 위치(WORK_DOCK에서 0.149 m ≥ 0.135 m)로 WORK_DOCK을 정당하게 놓고, 그 뒤 N_W → X_W를 따라 도크 옆 0.05 m를 쥐지 않은 채 지난다. 길의 구역 목록에 도크가 없기 때문이다(2절 경고 그대로). 지도 고침(그 길 구역 목록에 도크를 넣음)은 이번 범위 밖이고 사용자가 정한다.
2. 동작 변화: 노드 5 cm 안이라도 다음 edge를 허락받은 로봇(제자리에서 돌며 떠나려는 로봇 포함)은 이제 보고 위치로 재어 뒤 구역을 늦게 놓는다. 그래서 `test_a_robot_standing_within_the_margin_of_its_node_is_measured_from_the_node`의 기대(다음 goal을 받은 로봇이 O_OUT 0.04 m 앞에서 OUT_DOCK을 놓음)를 "떠나는 중 → 쥠"으로 바꾸고, 서 있는 경우는 `held_standing`(시험 안에서 `route.granted = route.done`으로 허락 기다림을 흉내)으로 본다. 기대를 바꾼 시험이므로 검토 때 볼 것.
3. 2단계+고침 브랜치 `tmp/s2-plus-zone-fix-1207`은 로컬 시험용이다. 2단계 전체 시험은 이 갈래에서 돌리지 않았다.
4. 실물 v7에서는 경고 2곳(O_IN → O · EXPRESS 0.065 m, W_X → O_X · HALL 0.075 m)이 같은 모양의 틈일 수 있다. 실물 판으로는 보지 않았다.
5. Codex 검토는 이 갈래에서 돌리지 않았다(주 세션이 한다).
