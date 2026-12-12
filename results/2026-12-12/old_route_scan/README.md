# 옛 길 위험 찾기: 운반 로봇도 오래전에 지켜 둔 길을 돌려받는가(12-12 창 3, 기록만)

## 0. 맨 위 요약

- 질문(사용자 12-12 15:00 지시 A): 창 1이 청소 로봇 cartq 맴돎에서 찾은 원인, 곧 "길 유지 노드 `pode_plan_keep`이 오래전 같은 목표로 지켜 둔 옛 길을 돌려준다"(`6ea4bd329:results/2026-12-12/cartq_view/README.md`)가 운반 로봇에도 날 수 있는지를, 이미 있는 Gazebo 판 기록만으로 찾았다. 코드 · 기준 · 판은 바꾸지 않았고 Gazebo도 돌리지 않았다.
- **요청한 묶음(G4 · H4 · release 회귀 · clean_tuck, 31판)**: "kept the route" 사건은 clean_tuck 2건뿐이다. 둘 다 운반 로봇 pode2이고, bag으로 잰 나이는 1.3 s, 첫 점까지 거리는 0.005 m · 0.006 m, 그 뒤 진열대 최소 틈은 0.098 m · 0.076 m이며, 막힘 · 접촉은 없었다 [확인]. G4 · H4 · release 회귀 22판은 길 유지 노드가 켜져 있었고 changed 줄(17 · 43 · 8줄)이 찍혔는데도 kept 줄은 0줄이다. 따라서 이 판들에서 지켜 둔 길을 돌려준 일 자체가 없었다 [확인]. 네 계열 비교 5판은 길 유지 노드의 로그가 남지 않아 **판단하지 못했다**(3.2절).
- **그 밖의 옛 판(11-30 ~ 12-11)**: kept 152건(운반 133 · 청소 19)이 있다.
  - 청소 로봇 pode3의 cartq 사건 15건은 bag으로 잰 나이가 53.7 ~ 65.6 s, 첫 점까지 거리가 0.202 ~ 0.286 m이고, 15건 모두 그 뒤 진열대에 닿았다(−0.002 ~ −0.005 m). 창 1이 본 값(56 s, 0.261 m)을 다른 방법으로 다시 얻었다 [확인].
  - 운반 로봇은 bag으로 잰 3건(clean_tuck 2건 포함)이 모두 나이 1.3 s 이하, 첫 점 0.035 m 이하다 [확인]. 로그만 남은 132건은 나이를 로그와 코드로 묶었다: 9건은 2.2 s 이하 [확인: 코드, 가정: changed 줄을 남긴 요청이 바로 뒤 취소되지 않았다(2.3절)], 104건은 사슬 길이 + 1.6 s 이하(최대 11.1 s) [추측: BT가 1 Hz로 계속 다시 계획했다는 가정], 19건은 로그로 다리 첫 요청인지 가를 수 없어 나이를 좁히지 못했다(4.3절, 위 한계 9.8 ~ 64.6 s).
- **따로 적을 것(운반 로봇, 나이 10 s 넘음, 첫 점 0.2 m 넘음)**: bag으로 잰 운반 로봇 사건 가운데에는 **없다** [확인]. 이 판정은 직접 잰 첫 점 거리(0.035 m 이하)만으로도 정해지며, 기원 고르기에 기대는 나이 값에는 기대지 않는다(2.2절). 로그만 남은 운반 로봇 사건은 첫 점을 잴 수 없으므로, 나이를 좁히지 못한 19건을 4.3절에 따로 적었다. 이 가운데 smoke 판 pode2 5건은 창 1이 본 구조와 가장 비슷하다. 같은 목표 Q2로 주문을 다시 보낸 지 0.2 s 만에 kept가 나왔고, 그 사이 다른 목표로 계획을 요청한 기록이 없다(4.4절).
- **코드로 본 가능성 [추측: 코드 읽기]**: 운반 로봇도 같은 목표로 goal을 다시 보내고 그 사이 다른 목표로 계획을 요청하지 않으면 옛 길을 돌려받을 수 있다. 양보 · 후진 뒤 같은 목표 다시 보냄(`yield_nav._nav_follow_again`), 도착 판정 실패 뒤 다시 보냄(`nav_moves`의 `far_successes`), 관제가 같은 목표로 주문을 다시 보냄이 그런 경우다. 첫 점까지 거리는 코드상 0.30 m(+ 꼭짓점 간격 절반)까지 나올 수 있다(2.1절).
- **사용자가 정할 것**: 창 1의 고침(청소 로봇만 길 유지 끔)을 운반 로봇까지 넓힐지(6절).

## 1. 무엇을 보았나

- 자료: 집 PC WSL `~/gz_runs` 아래 launch 로그 393개(`launch.log` · `launch_*.out`, 12-12 19:45 창 2의 H4 3판 `s1212h4b`까지). 판마다 있으면 `bag/`, `events.csv`, `robots.csv`, `fleet_record.jsonl`도 읽었다. 모두 읽기만 했고, bag 읽기는 다른 창의 Gazebo 실시간 비를 지키려고 `nice -n 19 ionice -c3`으로 돌렸다.
- 기준 코드: `origin/main` a3b81e005의 `pode/pode_plan_keep`(`node.py`, `route.py`)와 `pode/pode_fsm`.
- 요청한 묶음과 폴더:

| 묶음 | 폴더(`~/gz_runs/`) |
|---|---|
| G4 | `s1211g4`, `s1211g4b`, `s1211g4c`, `s1211g4d`(2판), `s1211g4f`(2판) |
| H4 | `s1212h4`(3판), `s1212h4b`(3판, 12-12 19:45 끝), `ngc1211_h4check`(1판), `ngc1211_h4re`(4판, 무효 표시 1판 포함) |
| release 회귀 | `r1214/a1`(cleaner 2판, g4 1판, h4 1판) |
| 네 계열 비교 | `nav_families_2026-12-11`(5판) |
| clean_tuck | `tuck1212`(5판), `ngc1211_tuck`(4판) |

## 2. 방법

### 2.1 길 유지 노드가 하는 일(코드로 확인)

- BT(`navigate_to_pose_w_replanning_and_recovery_goal_keep.xml`)는 1 Hz로 `compute_path_keep`에 길을 요청하고, 길 유지 노드는 planner의 새 길과 지켜 둔 길을 비교한다(`node._choose`, `route.first_look` · `second_look`).
- 지켜 둔 목표와 새 목표가 0.05 m 이상 떨어지면 FRESH, 새 길의 첫 점(로봇 자리)에서 지켜 둔 길의 남은 부분까지가 0.30 m보다 멀면 OFF, 새 길이 지켜 둔 길에서 0.20 m 안이면 SAME이다. 그 밖이면 막힘 · 길이를 보고 KEEP(지켜 둔 길을 돌려줌)이나 다른 결정(changed)을 낸다.
- KEEP만 "kept the route: new plan X m by another way, kept Y m"를 남긴다. OFF · BLOCKED · SHORTER 등은 "changed the route"를 남기고, FRESH · SAME은 아무것도 남기지 않는다.
- KEEP이 아닌 결정은 모두 새 길을 지켜 둘 길로 넣는다(`_remember`). KEEP은 지켜 둔 길의 남은 부분(가장 가까운 꼭짓점부터)을 시각만 바꿔 다시 넣는다. planner가 실패하면 지켜 둔 길을 지운다. goal 취소는 지켜 둔 길을 지우지 않는다.
- 그러므로 KEEP으로 돌려준 길의 **나이**는 "마지막으로 KEEP이 아닌 결정을 낸 요청부터 지금까지"이다. **첫 점**은 지켜 둔 길에서 로봇에 가장 가까운 꼭짓점이며, OFF 규칙 때문에 그 거리는 0.30 m에 꼭짓점 간격 절반을 더한 값을 넘지 못한다.
- 옛 길이 돌아오려면 같은 목표로 다시 요청하기 전까지 다른 목표의 요청이 없어야 한다. 다른 목표로 한 번이라도 요청하면 FRESH가 그 목표의 길로 바꿔 넣는다.

### 2.2 사건 찾기와 bag으로 잰 나이 · 첫 점

- 사건: 로그의 `[podeN.plan_keep]: kept the route` 줄(시각은 벽시계 epoch). 역할(운반 · 청소)은 `fleet_record.jsonl` 첫 줄의 `cleaners`로 정했다.
- **exact**(bag에 `/podeN/plan`과 `/podeN/plan_kept`가 모두 있음): 사건 시각 앞뒤에서 로그의 새 길 · 지킨 길 길이와 맞는(±0.015 m) 메시지를 고르고, 지킨 길이 끝부분으로 들어 있는 가장 늦은 앞 `/plan`을 기원으로 삼아 나이를 쟀다.
- **rebuild**(bag에 `/podeN/plan`만 있음): 사건 앞에서 kept 줄이 0.5 s 안에 뒤따르지 않은 가장 늦은 `/plan`을 기원으로 삼고, 그 길에서 새 길 첫 점에 가장 가까운 꼭짓점부터 남은 부분을 다시 만들었다. 남은 부분의 길이가 로그의 kept 길이와 0.02 m 안에서 맞는지(`len_ok`) 적었고, 20건 모두 맞았다.
- 기원 고르기의 한계: `/plan`에는 KEEP으로 버려진 새 길도 찍힌다. 버려진 길이 지켜 둔 길과 끝부분이 똑같으면 exact가 그 길을 기원으로 골라 나이를 작게 잴 수 있다. exact 2건(clean_tuck)은 사건 앞 1.6 s 안에 kept 줄이 없었으므로(`chain_s` 0) 1.3 s 앞의 기원 `/plan`은 KEEP으로 답한 길이 아니다. rebuild는 kept 줄이 따르지 않은 `/plan`을 기원으로 보는데, 그 요청이 답하기 직전에 취소됐다면 저장되지 않았으므로 참 나이는 잰 값보다 길다. 이 경우 다시 만든 길이 로그의 kept 길이와 맞기 어려운데(`len_ok`), 22건 모두 맞았다.
- 첫 점까지 거리는 새 길 첫 점(planner가 본 로봇 자리)에서 쟀다(`first_m`). 참 자세 bag이 있으면 참 자세에서도 쟀다(`first_truth_m`).

### 2.3 로그만 남은 사건의 나이(갈래 A · B · C)

bag에 `/plan`이 없는 판은 나이를 직접 잴 수 없다. 이어진 kept 줄(간격 1.6 s 이하)을 사슬로 묶고, 사슬 첫 줄 앞을 보고 세 갈래로 나눴다.

- **A 바로 앞 changed**: 사슬 첫 줄 앞 1.6 s 안에 changed 줄이 있다. changed는 새 길을 지켜 둘 길로 넣으므로, 나이 ≤ 그 changed 줄부터 사건까지다 [확인: 코드, 가정 하나]. 가정: changed 줄을 남긴 요청이 그 직후(`_choose`와 취소 확인 사이) 취소되지 않았고, 같은 로봇의 요청 둘이 겹쳐 앞 요청이 늦게 옛 길을 다시 넣지 않았다. 그렇게 취소되면 `_remember`를 건너뛴다(`node.py`의 `execute`). 로그로는 이 둘을 가를 수 없다.
- **B 다리 중간**: A가 아니고, 사슬 첫 줄 앞 2 s 안에 다리 경계가 없다. 다리 경계는 그 로봇의 관제 사건(`events.csv`), 로봇 이름이 든 관제 로그 줄(운반 로봇은 청소 로봇이 한 일을 적는 `CLEAN_*` 줄을 뺐다), `pode_fsm`의 `goal ended` 줄과 RECOVERING 드나듦 줄이다. 다리 중간이면 1 s 전에도 요청이 있었고 그 요청은 KEEP이 아니었으므로(사슬의 첫 KEEP이니까), 나이 ≤ 사슬 길이 + 1.6 s다 [추측: BT가 다리 내내 1 Hz로 다시 계획했다는 가정].
- **C 다리 첫 요청일 수 있음**: 나머지. goal을 새로 보낸 첫 요청이라면 지켜 둔 길이 언제 만들어졌는지 로그만으로는 모른다. 그래서 두 위 한계를 함께 적었다.
  - 다른 목표 위 한계: 같은 목표의 앞 Nav2 다리 이후 다른 목표의 Nav2 다리(관제 로그 `SEGMENT_DONE ... (nav_goal)`)가 끝났으면, 지켜 둔 길은 그 뒤에 생겼다. 그 다리는 길을 받아 끝까지 갔고, 길 유지 노드는 길을 넣은(`_remember`) 뒤에야 답하므로(`handle.succeed`), 그 다리에서 쓴 길은 취소와 상관없이 그 목표의 길로 저장됐다. 이름이 다른 목표는 지도에서 서로 0.14 m 넘게 떨어져 있어(0.05 m 규칙의 FRESH) 같은 목표로 보지 않는다. 위 한계 = 사건 − 그 다리 끝 + 1 s [추측: 다리 끝 1 s 안에 마지막 요청이 있었다는 가정].
  - 마지막 changed 위 한계: 사슬 앞 마지막 changed 줄부터 사건까지 [확인: 코드, 가정은 A와 같음].
- 검증: bag으로 잰 22건에 같은 갈래를 매겨 보았다. A · B로 매긴 사건 가운데 잰 나이가 로그 위 한계를 넘은 것은 0건이고, 10 s 넘는 15건은 모두 C였다(4.1절). 다만 bag으로 잰 B는 5건뿐이어서 B의 가정을 크게 뒷받침하지는 못한다.

### 2.4 사건 뒤 접촉 · 막힘

- 창(window): 사건부터 그 로봇의 다음 `goal ended`까지, 상한 30 s.
- 진열대 · 벽 접촉: 참 자세 bag(`/podeN/sim/truth`)이 있으면 창 2의 `cleaner_judge.contact()`(v7 `sim_shelves` 사각형 + 몸 발자국 둘레, `fleet_core.coverage.FOOTPRINT`)로 최소 틈을 쟀다(`shelf_min_m`, `wall_min_m`). 틈 ≤ 0이면 닿음이다.
- 참 자세가 없고 `robots.csv`(0.5 s 표본, 방향 없음)가 있으면 몸에 외접하는 원(반지름 0.0845 m)으로 쟀다(`shelf_circle_min_m`). `robots.csv`의 `time_s`는 시뮬레이션 시각이라(fw_c2c4 판은 벽시계 1 s에 약 0.41 s), `events.csv`와 관제 로그 줄을 맞춘 짝 사이를 구간별 직선으로 이어 벽시계로 바꿨다. 이 방법으로 다섯 판의 pode3 위치를 참 자세와 비교하면 차이가 중앙값 1.0 ~ 1.5 cm, 최대 8.0 cm였다. 그래서 외접원 틈이 0.08 m보다 클 때만 "안 닿음"으로 읽는다. 0.08 m는 다섯 판에서 본 경험값이고 오차의 상한이 아니다(표본 사이 굽은 움직임 · 창 양 끝 · 시각 맞춤 오차가 더 있을 수 있다). 0.08 m 이하는 닿았다는 뜻이 아니라 판단하지 못했다는 뜻이다. 이번 표에서 외접원으로 "안 닿음"이 된 사건은 없다(외접원으로 본 86건 모두 판단 못 함, 4.2절).
- 다른 로봇과의 틈: 두 로봇 모두 참 자세가 있고 중심이 0.25 m 안일 때 몸 둘레 사이 최소 거리를 쟀다(`robot_min_m`).
- 막힘: 창 안의 관제 사건 `BLOCKED_WAIT` · `BLOCKED` · `ZONE_MARKED_BLOCKED` 등, `BLOCKED`로 끝난 `LOCAL_YIELD`, 그리고 `HEARTBEAT_LOST` · `TIMEOUT` 같은 나쁜 끝(`blocked` 열).

### 2.5 창 1 발견을 다시 얻었는가

창 1은 `rs1211_view` 판에서 "56초 전에 지켜 둔 옛 길, 시작점이 로봇에서 26 cm"라고 적었다. 이 표의 rebuild는 같은 판에서 나이 56.3 s · 57.3 s, 참 자세에서 첫 점까지 0.262 m · 0.261 m를 얻었다. 같은 장면의 다른 판 6개도 53.7 ~ 65.6 s, 0.184 ~ 0.271 m(참 자세)로 같은 모양이다.

## 3. 요청한 묶음 결과

### 3.1 판 수와 사건 수

| 묶음 | launch 로그 | 길 유지 켬 줄 있음 | kept | changed |
|---|---|---|---|---|
| G4 | 7 | 7 | 0 | 17 |
| H4 | 11 | 11 | 0 | 43 |
| release 회귀 | 4 | 4 | 0 | 8 |
| clean_tuck | 9 | 9 | 2 | 35 |
| 네 계열 비교 | 5 | 0 | 판단 못 함 | 판단 못 함 |
| (그 밖) | 357 | 225 | 152 | 404 |

- "길 유지 켬 줄"은 노드가 뜰 때 남기는 `compute_path_keep -> compute_path_to_pose, keep the route: True` 줄이다. 판마다 로봇 수(3대, release cleaner 2판은 1대)만큼 있었다.
- 판별 수는 `run_counts.csv`에 있다.

### 3.2 네 계열 비교를 판단하지 못한 근거

- 길 유지 노드는 켜져 있었다: `one_pode.launch.py`의 `plan_keep` 기본값이 `true`이고, 판 출력에 `[plan_keep-18]: process started with pid [...]`와 `/pode1/compute_path_keep is up after 3.3 s, starting /pode1/lifecycle_manager_navigation`이 있다.
- 그런데 이 노드의 줄이 판 출력(`launch_1.out`)에 하나도 없고, 노드의 ROS 로그 파일 5개(`~/.ros/log/python3_<pid>_*.log`, pid 363604 · 723391 · 373733 · 365540 · 1411485)는 모두 0바이트다. bag도 없다. 그래서 kept 사건을 셀 수 없다.

### 3.3 clean_tuck의 kept 2건

| 판 | 로봇 | 시각 s | 새 길 m | 지킨 길 m | 나이 s | 첫 점 m | 참 자세-첫 점 m | 다음 다리 | 끝 | 창 s | 진열대 틈 m | 벽 틈 m | 막힘 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| `ngc1211_tuck/tuck/2_tuck` | pode2(운반) | 183.6 | 1.62 | 1.39 | 1.3 | 0.006 | 0.022 | `pode2-70 seq 2 (nav_goal) to Q2` | SUPERSEDED | 11.0 | 0.0759 | 0.2204 | 없음 |
| `tuck1212/tuck/3_tuck` | pode2(운반) | 230.7 | 1.80 | 1.26 | 1.3 | 0.005 | 0.038 | `pode2-90 seq 2 (nav_goal) to Q2` | SUPERSEDED | 7.4 | 0.0975 | 0.1187 | 없음 |

두 건 모두 다리 중간에 1.3 s 전 길을 지킨 보통의 KEEP이다. 옛 길이 아니다 [확인: exact, bag의 `/plan` · `/plan_kept`].

## 4. 그 밖의 묶음 결과

### 4.1 bag으로 잰 22건

| 판 | 로봇 | 역할 | 방법 | 나이 s | 첫 점 m | 참 자세-첫 점 m | 로그 갈래 | 진열대 | 끝 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| cleaner_v2_gz_rerun/v3_1 | pode3 | cleaner | rebuild | 1.1 | 0.0 | 0.02 | C | 안 닿음(참 자세 +0.047) | open |
| cleaner_v2_gz_rerun/v3_1 | pode3 | cleaner | rebuild | 2.1 | 0.0 | 0.021 | C | 안 닿음(참 자세 +0.047) | open |
| cleaner_v2_gz_rerun/v3_1 | pode3 | cleaner | rebuild | 1.1 | 0.006 | 0.011 | B(≤1.6) | 안 닿음(참 자세 +0.047) | open |
| cleaner_v2_gz_rerun/v3_2 | pode3 | cleaner | rebuild | 1.1 | 0.0 | 0.036 | B(≤1.6) | 안 닿음(참 자세 +0.179) | CANCELED |
| ngc1211_tuck/tuck/2_tuck | pode2 | carrier | exact | 1.3 | 0.006 | 0.022 | B(≤1.6) | 안 닿음(참 자세 +0.076) | SUPERSEDED |
| rs1210/tnav_new_1 | pode1 | carrier | rebuild | 1.0 | 0.035 | 0.011 | B(≤1.6) | 안 닿음(참 자세 +0.069) | CANCELED |
| rs1210b/cartq_new_5 | pode3 | cleaner | rebuild | 64.5 | 0.285 | 0.269 | C | 닿음(참 자세 -0.005) | CANCELED |
| rs1210b/cartq_new_5 | pode3 | cleaner | rebuild | 65.6 | 0.285 | 0.269 | C | 닿음(참 자세 -0.005) | CANCELED |
| rs1211/cartq_new_1 | pode3 | cleaner | rebuild | 54.2 | 0.286 | 0.271 | C | 닿음(참 자세 -0.002) | CANCELED |
| rs1211/cartq_new_1 | pode3 | cleaner | rebuild | 55.2 | 0.283 | 0.271 | C | 닿음(참 자세 -0.002) | CANCELED |
| rs1211/cartq_new_1 | pode3 | cleaner | rebuild | 56.3 | 0.208 | 0.19 | C | 닿음(참 자세 -0.002) | CANCELED |
| rs1211/cartq_new_2 | pode3 | cleaner | rebuild | 57.1 | 0.279 | 0.264 | C | 닿음(참 자세 -0.003) | CANCELED |
| rs1211_view/cartq_new_1 | pode3 | cleaner | rebuild | 56.3 | 0.281 | 0.262 | C | 닿음(참 자세 -0.005) | CANCELED |
| rs1211_view/cartq_new_1 | pode3 | cleaner | rebuild | 57.3 | 0.278 | 0.261 | C | 닿음(참 자세 -0.005) | CANCELED |
| rs1211_view2/cartq_new_1 | pode3 | cleaner | rebuild | 60.9 | 0.274 | 0.265 | C | 닿음(참 자세 -0.002) | CANCELED |
| rs1211_view2/cartq_new_1 | pode3 | cleaner | rebuild | 62.0 | 0.274 | 0.265 | C | 닿음(참 자세 -0.002) | CANCELED |
| rs1211_view2/cartq_new_1 | pode3 | cleaner | rebuild | 63.0 | 0.202 | 0.184 | C | 닿음(참 자세 -0.002) | CANCELED |
| rs1211_view3/cartq_new_1.fail_1 | pode3 | cleaner | rebuild | 54.3 | 0.273 | 0.268 | C | 닿음(참 자세 -0.002) | CANCELED |
| rs1211_view3/cartq_new_1.fail_1 | pode3 | cleaner | rebuild | 55.4 | 0.283 | 0.268 | C | 닿음(참 자세 -0.002) | CANCELED |
| rs1211_view3/cartq_new_1 | pode3 | cleaner | rebuild | 53.7 | 0.282 | 0.267 | C | 닿음(참 자세 -0.004) | CANCELED |
| rs1211_view3/cartq_new_1 | pode3 | cleaner | rebuild | 54.8 | 0.27 | 0.267 | C | 닿음(참 자세 -0.004) | CANCELED |
| tuck1212/tuck/3_tuck | pode2 | carrier | exact | 1.3 | 0.005 | 0.038 | B(≤1.6) | 안 닿음(참 자세 +0.098) | SUPERSEDED |

- 청소 로봇 cartq 15건은 모두 갈래 C이고, 모두 진열대에 닿았다. `cleaner_v2_gz_rerun` 4건(청소 로봇)은 나이 2.1 s 이하로 짧았다.
- 운반 로봇 3건은 모두 갈래 B이고, 나이 1.3 s 이하 · 첫 점 0.035 m 이하 · 진열대 틈 0.069 m 이상이다.

### 4.2 로그만 남은 운반 로봇 132건

| 갈래 | 건수 | 나이 위 한계 |
|---|---|---|
| A 바로 앞 changed | 9 | 최대 2.2 s [확인] |
| B 다리 중간 | 104 | 사슬 + 1.6 s, 최대 11.1 s [추측] |
| C 다리 첫 요청일 수 있음 | 19 | 9.8 ~ 64.6 s(4.3절) |

- B에서 10 s를 넘은 2건은 `fw_c2c4/8_on` pode1의 긴 사슬(485.7 ~ 495.2 s, 사슬 8.5 · 9.5 s)이다. 로봇이 지킨 길을 따라가며 KEEP을 이어 낸 경우이고, 그 사이 `BLOCKED_WAIT`가 있었다. 다리 첫 요청에서 옛 길을 받은 것과는 다른 모양이다. 첫 점 거리는 잴 수 없다.
- 운반 로봇 135건 전체의 사건 뒤:
  - 진열대: 참 자세로 잰 27건은 모두 안 닿음(최소 틈 0.0598 m). 외접원으로 본 86건은 모두 0.08 m 이하라 판단하지 못했다(외접원 최소 −0.0225 m). 22건은 위치 기록이 없다.
  - 다른 로봇: 중심이 0.25 m 안에 든 8건의 몸 틈 최소는 0.0583 m다.
  - 막힘: 57건의 창 안에 막힘 사건이 있었다(`BLOCKED_WAIT` 50, `LOCAL_YIELD`가 BLOCKED로 끝남 32, `HEARTBEAT_LOST` 끝 7, 한 사건에 여럿 가능).
  - 끝: SUPERSEDED 98, 창 상한 30 s 안에 끝나지 않음 29, HEARTBEAT_LOST 7, CANCELED 1.
- 막힘이 있었다는 것이 KEEP 때문이라는 뜻은 아니다. 대부분은 청소 로봇이 Q2 앞을 막고 있던 장면(`cleaner_fix_*`, `fw_c2c4*`)이다 [추측: 판 장면에서].

### 4.3 갈래 C 19건(로그로 나이를 좁히지 못함)

| 판 | 로봇 | 시각 s | 새 길 m | 지킨 길 m | 사슬 s | 경계-사슬 s | 같은 목표 앞 다리 s | 사이 다른 다리 | 다른 목표 위 한계 s | 마지막 changed 위 한계 s | 진열대 | 막힘 | 끝 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| cleaner_fix_1201/2_off | pode1 | 212.0 | 1.92 | 1.09 | 0.0 | 0.5 | 71.2 | yes | 19.1 | 85.2 | 판단 못 함(외접원 -0.004) | LOCAL_YIELD:ends BLOCKED after 2 s; BLOCKED_WAIT:stands before something on the way to Q2 | SUPERSEDED |
| cleaner_fix_1201b/4_on | pode1 | 212.0 | 1.94 | 1.11 | 0.0 | 0.1 | 69.8 | yes | 17.2 | 83.9 | 판단 못 함(외접원 +0.020) | - | SUPERSEDED |
| cleaner_fix_1201b/5_on | pode1 | 215.6 | 1.97 | 1.05 | 0.0 | -0.0 | 70.3 | yes | 18.0 | 84.0 | 판단 못 함(외접원 -0.005) | LOCAL_YIELD:ends BLOCKED after 2 s; BLOCKED_WAIT:stands before something on the way to Q2 | SUPERSEDED |
| cleaner_fix_1201c/4_on | pode1 | 215.4 | 2.06 | 1.05 | 0.0 | 1.3 | 72.5 | yes | 20.0 | 86.5 | 판단 못 함(외접원 +0.023) | - | SUPERSEDED |
| cleaner_fix_1201c/5_on | pode1 | 208.1 | 1.99 | 1.42 | 0.0 | 1.0 | 62.5 | yes | 10.0 | 76.4 | 판단 못 함(외접원 +0.044) | - | SUPERSEDED |
| cleaner_fix_1201c/6_off | pode1 | 218.9 | 1.98 | 1.08 | 0.0 | 0.8 | 76.1 | yes | 20.9 | 10.8 | 판단 못 함(외접원 +0.015) | - | SUPERSEDED |
| cleaner_yield_gz/fleet8_stage0_3 | pode2 | 192.3 | 1.88 | 1.31 | 0.0 | 1.9 | 62.1 | yes | 10.9 | - | 안 닿음(참 자세 +0.061) | END:HEARTBEAT_LOST | HEARTBEAT_LOST |
| cleaner_yield_gz_s1/fleet8_baseline_1 | pode2 | 227.4 | 1.94 | 1.38 | 0.0 | 1.0 | 63.8 | yes | 10.3 | 78.7 | 안 닿음(참 자세 +0.084) | - | SUPERSEDED |
| cleaner_yield_gz_s1/fleet8_baseline_3 | pode2 | 227.1 | 1.95 | 1.38 | 0.0 | 1.0 | 64.2 | yes | 9.8 | 79.3 | 안 닿음(참 자세 +0.084) | - | SUPERSEDED |
| cleaner_yield_gz_s1/fleet8_baseline_5 | pode2 | 225.2 | 1.95 | 1.38 | 0.0 | 0.9 | 60.9 | yes | 9.9 | 76.2 | 안 닿음(참 자세 +0.092) | - | SUPERSEDED |
| cleaner_yield_gz_s1/fleet8_stage1_4 | pode2 | 228.4 | 1.93 | 1.38 | 0.0 | 0.9 | 63.2 | yes | 10.3 | 78.7 | 안 닿음(참 자세 +0.078) | - | SUPERSEDED |
| cleaner_yield_gz_smoke/fleet8_stage0_1 | pode2 | 330.4 | 1.66 | 1.65 | 0.0 | 0.2 | 135.9 | yes | 59.6 | - | 안 닿음(참 자세 +0.076) | - | SUPERSEDED |
| cleaner_yield_gz_smoke/fleet8_stage0_1 | pode2 | 331.7 | 1.61 | 1.6 | 1.3 | 0.2 | 137.2 | yes | 60.9 | - | 안 닿음(참 자세 +0.076) | - | SUPERSEDED |
| cleaner_yield_gz_smoke/fleet8_stage0_1 | pode2 | 332.9 | 1.57 | 1.57 | 2.5 | 0.2 | 138.5 | yes | 62.1 | - | 안 닿음(참 자세 +0.076) | - | SUPERSEDED |
| cleaner_yield_gz_smoke/fleet8_stage0_1 | pode2 | 334.2 | 1.48 | 1.48 | 3.8 | 0.2 | 139.7 | yes | 63.4 | - | 안 닿음(참 자세 +0.076) | - | SUPERSEDED |
| cleaner_yield_gz_smoke/fleet8_stage0_1 | pode2 | 335.4 | 1.4 | 1.39 | 5.0 | 0.2 | 141.0 | yes | 64.6 | - | 안 닿음(참 자세 +0.076) | - | SUPERSEDED |
| fw_c2c4/7_off | pode1 | 345.1 | 1.94 | 1.34 | 0.0 | 0.1 | 151.8 | yes | 23.4 | 190.4 | 판단 못 함(외접원 +0.050) | - | SUPERSEDED |
| fw_c2c4_d3d/10_off | pode1 | 210.6 | 1.95 | 1.07 | 0.0 | 0.1 | 70.6 | yes | 18.4 | 84.4 | 판단 못 함(외접원 -0.010) | LOCAL_YIELD:ends BLOCKED after 2 s; BLOCKED_WAIT:stands before something on the way to Q2 | SUPERSEDED |
| fw_c2c4_d3d/1_on | pode1 | 214.9 | 2.0 | 1.06 | 0.0 | 1.4 | 71.6 | yes | 19.4 | 85.6 | 판단 못 함(외접원 +0.020) | - | SUPERSEDED |

- 19건 모두 같은 목표의 앞 Nav2 다리와 이번 사건 사이에 다른 목표의 Nav2 다리가 끝났다(`사이 다른 다리` = yes). 2.1절에 따라 다른 목표의 요청이 지켜 둔 길을 바꿔 넣으므로, 창 1이 본 "앞 방문 때 지켜 둔 길"이 그대로 돌아온 경우는 아니다 [확인: 코드 + 로그]. 다른 목표 다리가 끝까지 갔다면 그 다리가 쓴 길은 저장된 뒤에 답한 것이어서, 취소로 저장이 빠졌을 수는 없다(2.3절).
- 남은 가능성은 이번 방문 안에서(또는 같은 목표로 되풀이한 주문 사이에서) 멈췄다가 같은 목표로 다시 보낸 경우다. 이때 나이는 표의 두 위 한계 중 작은 값(9.8 ~ 64.6 s)까지 될 수 있다. "마지막 changed 위 한계"가 `-`인 판은 그 로봇의 changed 줄이 사건 앞에 하나도 없었다는 뜻이다.
- 진열대: 참 자세가 있는 7건(pode2)은 모두 안 닿음(0.061 ~ 0.092 m)이다. 나머지 12건(pode1)은 외접원으로 판단하지 못했다.

### 4.4 smoke 판 pode2: 창 1 구조와 가장 비슷한 운반 로봇 후보

`cleaner_yield_gz_smoke/fleet8_stage0_1`(11-25, 청소 로봇 양보 시험의 연기 판)에서 pode2는 294.9 s부터 같은 목표 Q2로 주문을 다섯 번 받았고(`pode2-69` · `71` · `72` · `74` · `76`), 매번 `goal ended: HEARTBEAT_LOST`로 끝났다. 여섯 번째 주문 `pode2-78`(330.2 s) 뒤 0.2 s 만인 330.4 s에 "kept the route: new plan 1.66 m by another way, kept 1.65 m"가 나왔고, 335.4 s까지 KEEP이 이어졌다. 294.9 s 이후 이 로봇의 changed 줄은 없고, 다른 목표의 Nav2 다리도 없다.

- 그러므로 330.4 s에 돌려준 길은 앞 주문 때 만든 Q2 길일 수 있다. 앞 goal이 새 주문 직전까지 다시 계획하고 있었다면 나이는 1 s 남짓이고, 그렇지 않았다면 다른 목표 위 한계인 약 60 s까지 될 수 있다. 로그로는 둘을 가를 수 없다 [추측: 로그 순서. `/plan`이 bag에 없어 잴 수 없음].
- 첫 점 거리는 잴 수 없다. 참 자세로 본 창 안의 진열대 틈은 0.076 m로 닿지 않았다 [확인].
- 이 판은 heartbeat가 되풀이해 끊긴 고장 판이다. 정상 판에서 같은 일이 나는지는 이 자료로 말할 수 없다.

## 5. 따로 적을 것: 운반 로봇, 나이 > 10 s, 첫 점 > 0.2 m

- bag으로 나이와 첫 점을 모두 잰 운반 로봇 사건(3건): **해당 없음** [확인].
- 로그만 남은 운반 로봇 사건(132건): 첫 점을 잴 수 없다. 나이가 10 s를 넘을 수 있는 사건은 갈래 C 19건(4.3절)과 B의 긴 사슬 2건(4.2절)이다. 이 21건은 "해당하지 않는다"고 말할 수 없다. 나머지 B 102건은 BT가 1 Hz로 쉬지 않고 다시 계획했다는 가정 아래에서만 10 s 아래이고, A 9건은 2.3절의 취소 가정 아래에서 2.2 s 아래다. 가정이 틀린 사건이 있다면 그 사건도 배제하지 못한다.
- 첫 점 0.2 m 넘음은 코드상 운반 로봇에도 가능하다(2.1절, OFF 규칙의 0.30 m 안). 창 1의 cartq에서 첫 점은 0.20 ~ 0.29 m였다.

## 6. 사용자가 정할 것

창 1의 고침은 "청소 로봇만 길 유지 끔"이다(`fix/cleaner-plan-keep-off-1212`: `gz.launch.py`의 `cleaner_plan_keep:=false`, 키트 `robots.sh`가 청소 로봇을 길 유지 끈 채 띄움. 12-12 19:39 로컬 `release/demo-1214b`에 합쳐짐). 운반 로봇까지 넓힐지는 사용자가 정한다. 이 기록에서 고를 때 참고할 사실은 아래와 같다.

- 넓히지 않는다: 요청한 묶음에서 운반 로봇이 옛 길을 받은 사건은 없었고, G4 · H4 · release 회귀에서는 KEEP 자체가 없었다. 옛 판에서도 bag으로 확인된 옛 길은 청소 로봇에서만 나왔다. 다만 로그만 남은 21건은 배제하지 못했다.
- 운반 로봇도 끈다: 2.1절 구조상 같은 목표로 다시 보내는 경로(양보 · 후진 뒤, 도착 판정 실패 뒤, 주문 되풀이)에서 옛 길이 돌아올 수 있다. 대신 길 유지 노드가 막던 "도리도리"(새 길이 두 갈래 사이를 오가는 것)가 운반 로봇에서 다시 나올 수 있다.
- 다른 길(이번에 만들지 않음, 결정 거리로만 적음): 길 유지 노드가 새 goal의 첫 요청에서, 또는 지켜 둔 길이 몇 초보다 오래되면 그 길을 버리게 고치는 방법. 이 방법은 새 동작이므로 기본 끔으로 넣고 판으로 비교해야 한다.

## 7. 확인 / 추측

- [확인] G4 · H4 · release 회귀 22판에서 kept 0줄, clean_tuck 9판에서 kept 2건이고, 2건 모두 나이 1.3 s · 첫 점 ≤ 0.006 m · 닿음 없음 · 막힘 없음이다.
- [확인] cartq 청소 로봇 15건: 나이 53.7 ~ 65.6 s, 첫 점 0.202 ~ 0.286 m, 모두 진열대 닿음.
- [확인] bag으로 잰 운반 로봇 3건: 나이 ≤ 1.3 s, 첫 점 ≤ 0.035 m.
- [확인, 가정 하나] 로그 갈래 A 9건의 나이 ≤ 2.2 s(코드: changed가 새 길을 넣음. 가정: 그 요청이 바로 뒤 취소되지 않았다).
- [확인] 갈래 C 19건은 모두 앞 같은 목표 방문 뒤 다른 목표 다리가 있었다(로그) → 앞 방문 때 지켜 둔 길은 아니다(코드).
- [추측] 갈래 B 104건의 나이 ≤ 사슬 + 1.6 s(BT 1 Hz 가정, bag 5건으로만 맞춰 봄).
- [추측] smoke 판 pode2 5건은 앞 주문 때 만든 길을 돌려받았을 수 있다.
- [추측] 운반 로봇도 같은 목표를 다시 보내는 경로에서 옛 길을 받을 수 있다(코드 읽기, 판으로 재현하지 않음).
- [판단 못 함] 네 계열 비교 5판(로그 없음), 로그만 남은 운반 로봇 사건의 첫 점 거리, pode1 판들의 진열대 접촉(참 자세 없음).

## 8. 한계

- 옛 판(11-30 ~ 12-03)은 그때의 코드 · 지도 · 장면으로 돌았다. 접촉 판정은 오늘 `fleet_core` v7 `sim_shelves` 기하로 했으므로, 그 뒤 진열대 값이 바뀌었다면 틈 값이 조금 다를 수 있다.
- 나이는 마지막 KEEP 아닌 요청부터 쟀다. 그 사이 로봇이 멈춰 있었는지(복구 · 후진) 따로 나누지 않았다.
- 움직이는 사람 · 상자 모형(ref_box, ref_person, cart_mover)과의 틈은 보지 않았다.
- `robots.csv` 위치는 다섯 판에서 참 자세와 최대 8 cm 달랐다. 다른 판에서는 더 클 수도 있다.
- 네 계열 비교 5판은 kept 사건을 셀 수 없었다.
- 오늘 밤 진행 중인 창 1의 clean_tuck 판(`tuck1212d` 등)은 넣지 않았다. 이 판들은 청소 로봇의 길 유지를 끄고 돈다.

## 9. 파일과 다시 돌리는 법

| 파일 | 내용 |
|---|---|
| `scan_kept.py` | 사건 표 만들기(읽기만). 함수마다 무엇을 하는지 주석에 있다 |
| `test_scan_kept.py` | 단위 시험 16개(`python3 test_scan_kept.py` → `16 passed`) |
| `test_run_scan.sh` | `run_scan.sh`가 실패(세는 파일 없음 · 고를 로그 없음 · `scan_kept.py` 실패)를 exit 0으로 숨기지 않는지, `run_counts.csv` 머리줄도 읽는지(WSL에서 `bash test_run_scan.sh`) |
| `count_logs.sh` | `~/gz_runs`의 모든 launch 로그에서 길 유지 줄 세기 |
| `run_scan.sh` | kept가 있는 로그만 골라 `scan_kept.py` 돌리기(nice 19 · ionice idle). 한 판이라도 읽다 깨지면 표는 끝까지 쓰고 exit 1로 끝난다 |
| `summarize.py` | `events.csv` · `run_counts.csv`를 이 README의 표로 묶기 |
| `events.csv` | kept 사건 154건, 열은 `scan_kept.py`의 `COLUMNS`(경로는 `~/gz_runs` 기준) |
| `run_counts.csv` | launch 로그 393개의 묶음 · 길 유지 켬 줄 · kept · changed 수 |

```bash
# WSL, 저장소 루트에서
cd results/2026-12-12/old_route_scan
bash count_logs.sh /tmp/oldroute_counts.csv
bash run_scan.sh /tmp/oldroute_counts.csv /tmp/oldroute_events.csv   # 약 5분
python3 summarize.py events.csv run_counts.csv
```

- `run_scan.sh`는 접촉 판정에 창 2의 `cleaner_judge.py`를 쓴다(`JUDGE_DIR`, 기본은 집 PC의 `wt/relkit-1214/results/2026-12-12/release_demo_1214/scripts`).
- `run_counts.csv`의 `set` 열은 1절 폴더 표로 손으로 매겼다.
