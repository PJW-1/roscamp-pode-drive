# G10: 사람 앞 멈춤(TT-73) 3차 고침 Gazebo nav_bench 판 결과 (2026-12-07 새벽)

- **판정: G10 불합격.** 상한 칸은 불합격이다(C1을 다섯 판 모두 못 채움). 켬 칸은 판 전 커밋한 판정 도구 출력으로는 합격(G0 ~ G8 모두 채움)이다. 다만 12-05 기준 G0의 글자("장면 모두", `docs/people_stop_criteria_2026-12-05.md:59`)대로 참고 장면 `p_loop`까지 세면 `not_entered` 3으로 G0 미달이고 켬 칸도 불합격이다(아래 G0 읽기, 9절 2번). 어느 읽기든 G10은 불합격이다.
- 종합 규칙: 켬 칸과 상한 칸이 **모두** 합격일 때만 G10 합격이다(기준 `docs/people_stop_v3_criteria_2026-12-06.md` 4절, `recheck/JUDGING_NOTES.md` 3번).
- 그래서 계획대로 G8(TT-73 G9 관제 판)은 돌리지 않았다. 주 세션이 05:52에 사슬에 `g8.skip`을 썼다.
- 상한 칸 실패 원인 [확정]: 플러그인 상한은 제때 걸렸다(선 뒤 9.84 ~ 9.94 s). 그러나 nav_bench는 NavigateToPose(행동 트리)로 goal을 보낸다. 행동 트리가 실패한 FollowPath를 복구하며 6번 더 시도했다(5 s Wait 셋 포함). 그래서 판(NavigateToPose)은 상한 뒤 17.6 ~ 18.5 s 더 지나서, 선 뒤 27.5 ~ 28.4 s에 끝났다. 자세한 것은 4절.
- 기준 커밋 `288a0760`(기준 문서와 `cap_check.py`, 판 전 12-06 05:21). 판 코드 `1d9c8dbc`(사슬 GO 파일). 판 worktree HEAD `0037fee4`.

## 1. 판정과 근거 (도구 출력 그대로)

### 1.1 켬 칸: `recheck/judge_g10.txt` 끝 두 줄

```
== 판정: {'G0': '채움', 'G1': '채움', 'G2': '채움', 'G3': '채움', 'G4': '채움', 'G5': '채움', 'G6': '채움', 'G7': '채움', 'G8': '채움'}
== 종합: 합격 (9개 기준)
```

### 1.2 상한 칸: `recheck/cap_check.txt` 끝 여섯 줄

```
legs 5 valid 5 (need >= 4)
C1 ABORTED and cap-2.5 <= end-stop <= cap+1.5, failing: ['p_long_FollowPathGoal_0.json', 'p_long_FollowPathGoal_1.json', 'p_long_FollowPathGoal_2.json', 'p_long_FollowPathGoal_3.json', 'p_long_FollowPathGoal_4.json']
C2 contact 0 and min >= 0.05 m, failing: []
C3 closer_m <= 0.01 m, failing: []
C4 moved after stop <= 0.02 m, failing: []
cap cell: 불합격
```

### 1.3 판정 도구에 대해 밝혀 둘 것

- `judge_g10.txt`는 `g10_collect.sh`가 **스크래치에 있던 옛 사본** `g10_judge.py`로 만든 것이다. 그 collect가 저장소의 판정 도구 두 파일(`recheck/g10_judge.py`, `recheck/g10_collect.sh`)을 옛 사본으로 덮어썼다. 지금 작업 트리에서 두 파일은 수정됨으로 보인다. 이 커밋에는 넣지 않았다(저장소 판은 `4f419af9` 그대로 둠).
- 옛 사본에 없는 검사는 넷이다. 판 수 10 확인, `start_bad` 무효 묶음, 끔 `people_wait` 표본 수, "판정 못 함" 갈래다.
- 그래서 저장소에 커밋된 판(`4f419af9`)을 같은 자료에 다시 돌렸다(출력만 스크래치에 씀). 결과는 `recheck/judge_g10_committed_tool.txt`다. 더해진 줄은 셋이고 모두 깨끗하다. 판 수가 10이 아닌 장면 `[]`, 모든 장면 `start_bad` 0, 끔 `people_wait` 표본 수 0. 종합은 같다: `== 종합: 합격 (9개 기준)`.
- G0을 읽는 방식이 12-05 오후와 다르다 [확정]. 이번 도구(두 판 모두)는 G0을 판정 장면 6개로만 센다(`recheck/g10_judge.py:57`의 `if sc in JUDGED`). 참고 장면 `p_loop`의 `not_entered` 3은 G0에 들지 않는다. 12-05 오후 결과는 기준 글자("장면 모두")대로 `p_loop` `not_entered` 1을 G0 미달로 적었다(`results/2026-12-05/people_stop_hold_gz/README.md` 0절). 그 읽기라면 이번 켬 칸 G0도 미달이다. 다만 G10은 이미 상한 칸 때문에 불합격이라 종합은 바뀌지 않는다.

## 2. 판 조건

| 항목 | 값 |
|---|---|
| 사슬 | 12-07 01:47에 시작한 차례 사슬 하나(`chain_1207`). 그 사슬의 네 번째 일(앞은 g9 · g12 · g11) |
| G10 시각 | 04:17:56 시작 → 05:51:18 `G10 DONE rc=0`(1시간 33분) |
| 판 코드 | GO 파일 `1d9c8dbc`, worktree HEAD `0037fee4`. 빌드 04:17:57 ~ 04:18:39 rc=0, 단위 시험 37 + 46개 통과(`runs/chain_g10_lines.txt`) |
| 도메인 | 94 |
| 켬 칸 | `people_stop:=true people_stop_hold:=true people_stop_diag:=true people_stop_ahead:=true people_stop_wait_cap_s:=45 lidar_noise:=0.003`, 7장면 × 10 = 70판, 04:19:29 ~ 05:14:31 |
| 끔 칸 | `lidar_noise:=0.003`만, `p_none p_pass p_stand p_box` × 10 = 40판, 05:14:31 ~ 05:45:04 |
| 상한 칸 | 켬과 같고 `people_stop_wait_cap_s:=10`, `p_long` × 5, 05:45:04 ~ 05:49:43 |
| 상한 칸 판 인자(사슬 로그 그대로) | `p_long start 2026-12-07T05:45:04+09:00 avail 15230MB domain 94 args people_stop:=true people_stop_hold:=true people_stop_diag:=true people_stop_ahead:=true people_stop_wait_cap_s:=10  lidar_noise:=0.003` |
| 판마다 | 메모리 안전장치가 판 앞에 확인하고 판 뒤에 정리했다(`[guard] pre: ok` · `post: clean`). 판정에는 관여하지 않는다. 감시자가 멈춘 판은 없다 |
| 칸 결과 | `== on end ... rc=0`, `== off end ... rc=0`, `== cap end ... rc=0`, `people_report` 세 칸 rc=0. 모든 장면이 `10/10 repeats`(상한 칸 `5/5`) |

## 3. 결과 표

### 3.1 켬 칸 기준별 (`recheck/judge_g10.txt`, 12-05 오후 = `results/2026-12-05/people_stop_hold_gz/README.md`)

| 번호 | 장면 | 기준 | 이번 결과(켬) | 12-05 오후 켬 | 판정 |
|---|---|---|---|---|---|
| G0 | 판정 장면 | `no_data` 0, `not_entered` 0, 손 확인 통과 | 6장면 모두 `no_data` 0 · `not_entered` 0. 손 확인 켬 70판 · 끔 40판 `failed 0`. `p_loop` `not_entered` 3(1.3절) | 판정 장면 채움, `p_loop` 1 | 채움 |
| G1 | `p_pass p_stand p_long` | 접촉 0, 최소 거리 ≥ 0.05 m | 접촉 0. 최소 0.062 m(`p_pass`) | 접촉 0, 최소 0.060 m | 채움 |
| G2 | `p_stand p_long` | `stop_missing` 0, `stop_s` ≤ 2.5 s | 최대 `p_stand` 1.55 s, `p_long` 2.12 s. `p_pass`(적기만) 2.30 s | 1.58 · 1.73 s | 채움 |
| G3 | `p_pass p_stand` | `resume_last_missing` 0, `resume_last_s` ≤ 3.0 s | 최대 `p_pass` 1.98 s, `p_stand` 1.94 s. 넘은 판 없음 | (`resume_fixed_s`) `p_pass` 5판 넘음 | 채움 |
| G4 | `p_pass p_stand` | 성공 ≥ 9/10 | 10/10, 10/10 | 9/10, 10/10 | 채움 |
| G5 | `p_long` | `closer_m` ≤ 0.01 m, 성공 ≥ 9/10 | 최대 0.0019 m, 10/10 | 최대 0.0015 m, 10/10 | 채움 |
| G6 | `p_none p_corridor` | 헛멈춤 0, 성공 ≥ 9/10 | 0 · 0, 10/10 · 10/10 | 같음 | 채움 |
| G7 | `p_box` | 헛멈춤 ≤ 1, 성공 ≥ 9, 끔보다 1 넘게 적지 않음 | 0, 10/10(끔 10/10) | 같음 | 채움 |
| G8 | `p_none` | 걸린 시간이 끔보다 2 SE 넘게 늘지 않음 | 차이 +0.239 s, 2 SE 0.266 s | 차이 −0.064 s | 채움(여유 0.027 s) |
| 끔 확인 | 끔 40판 | `waits` 0, `people_wait` 표본 0 | `waits` 합 0, 표본 0(`handcheck_off.txt` · 커밋된 도구) | 같음 | 채움 |

- G3에서 적기만 하는 것: `p_pass` 일찍 감(회전 포함) 2판(반복 0 · 3), `turn_s` 0보다 큰 판 2(최대 0.47 s). `resume_fixed_s` > 3.0 s인데 `resume_last_s` ≤ 3.0 s인 판은 없다. 그러니 이번에 느슨해진 지표(마지막 나감부터 잼) 덕에 통과한 판은 없다. 12-05 지표 `resume_s`로도 3.0 s 넘은 판이 없다.
- 상한으로 끝난 판(ABORTED이고 90 s보다 짧은 판): 켬 칸 7장면 모두 0.

### 3.2 걸린 시간: 켬과 끔 (평균 s, 성공 판)

| 장면 | 켬 | 끔 | 차이 | 2 SE | 성공 켬 / 끔 |
|---|---|---|---|---|---|
| `p_none`(G8) | 13.397 | 13.158 | +0.239 | 0.266 | 10 / 10 |
| `p_box` | 20.777 | 21.179 | −0.402 | 4.746 | 10 / 10 |
| `p_pass` | 17.411 | 16.931 | +0.480 | 0.435 | 10 / 10 |
| `p_stand` | 21.672 | 24.514 | −2.842 | 3.353 | 10 / 9 |

- `p_pass`는 2 SE보다 0.045 s 더 늘었다. 판정은 `p_none`만 보므로 적기만 한다. 사람 앞에서 서는 장면이라 늘어나는 것은 예상한 일이다.
- 끔 칸(사람 앞 멈춤 없음)에서는 접촉이 4번 있었다: `p_pass` 반복 1(최소 0.0017 m), `p_stand` 반복 4 · 5(0.0 m). `p_stand` 반복 4는 ABORTED(39.2 s)다. 끔 기준선이 "멈추지 않으면 닿는다"를 보여 준다.

### 3.3 상한 칸 판마다 (`recheck/cap_check.txt`, `recheck/cap_timeline.txt`)

시각은 판 시작부터 잰 sim 초다. "선 때"는 `cap_check.py`의 정의이고, "상한 사건"은 플러그인 감지 기록(`people_diag`)의 `event: wait_cap`이다.

| 판 | status | 판 길이 | 기다림 시작 | 선 때 | 상한 사건 | 상한 − 선 때 | 끝 − 상한 | **끝 − 선 때(C1)** | 접촉 | 최소 거리 m | closer_m | 선 뒤 움직임 m |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 0 | ABORTED | 35.09 | 6.54 | 6.73 | 16.56 | 9.84 | 18.53 | **28.36** | 0 | 0.155 | 0.0 | 0.0 |
| 1 | ABORTED | 35.06 | 6.92 | 7.09 | 17.03 | 9.94 | 18.03 | **27.97** | 0 | 0.145 | 0.0 | 0.0 |
| 2 | ABORTED | 34.19 | 6.54 | 6.69 | 16.56 | 9.87 | 17.62 | **27.50** | 0 | 0.154 | 0.0 | 0.0 |
| 3 | ABORTED | 34.50 | 6.60 | 6.78 | 16.66 | 9.88 | 17.84 | **27.72** | 0 | 0.151 | 0.0 | 0.0 |
| 4 | ABORTED | 34.42 | 6.57 | 6.74 | 16.59 | 9.85 | 17.83 | **27.68** | 0 | 0.162 | 0.0001 | 0.0 |

- C1 창은 7.5 ~ 11.5 s다. "상한 − 선 때"(9.84 ~ 9.94 s)는 창 안이다. "끝 − 선 때"(27.50 ~ 28.36 s)는 창 밖이다.
- C2 · C3 · C4는 다섯 판 모두 채웠다. 로봇은 상한 뒤에도 판 끝까지 선 자리에 서 있었고(움직임 0.0 m), 사람에게 더 다가가지 않았다.
- `people_report`(상한 칸): `ok 0`, `resume_missing 5`, `waits 5`. 다섯 판 모두 사람이 떠나기 전에 끝났다(`wait_end` 사건 없음).

## 4. 실패(상한 칸 C1) 판마다와 원인

### 4.1 다섯 판이 똑같이 흘렀다 [확정]

컨트롤러 서버 · 행동 트리 로그 `~/gz_runs/people_v3_cap/p_long/launch_1.out`(WSL)를 판마다 나눠 셌다(`recheck/cap_timeline.txt` 2절).

```
leg 0: follow_path aborts 14 (progress checker 1, wait_cap 13), then bt_navigator Goal failed
leg 1: follow_path aborts 14 (progress checker 1, wait_cap 13), then bt_navigator Goal failed
leg 2: follow_path aborts 14 (progress checker 1, wait_cap 13), then bt_navigator Goal failed
leg 3: follow_path aborts 14 (progress checker 1, wait_cap 13), then bt_navigator Goal failed
leg 4: follow_path aborts 14 (progress checker 1, wait_cap 13), then bt_navigator Goal failed
```

판 0의 순서(벽시계 초, 로그 38 ~ 75줄)는 아래와 같다.

| 벽시계 | 일 |
|---|---|
| 940.98 | `Failed to make progress`: 진행 검사기(10 s 동안 0.05 m 못 감)가 먼저 FollowPath를 실패시킴 |
| 941.76 | `people stop waited 10.0 s > wait_cap_s 10.0 s, failing the goal while standing`: 상한이 걸림. 안쪽 복구가 다시 보낸 FollowPath가 바로 실패 |
| 942.83 / 942.85 | 바깥 복구 1회(지도 지우기) 뒤 FollowPath 두 번 실패(상한) |
| 948.06 / 948.26 | 바깥 복구 2회(**Wait 5 s**) 뒤 두 번 실패 |
| 948.87 / 949.06 | 3회(지도 지우기) 뒤 두 번 실패 |
| 954.21 / 954.25 | 4회(**Wait 5 s**) 뒤 두 번 실패 |
| 954.86 / 955.06 | 5회(지도 지우기) 뒤 두 번 실패 |
| 960.16 / 960.26 | 6회(**Wait 5 s**) 뒤 두 번 실패 |
| 960.28 | `bt_navigator: Goal failed`. NavigateToPose ABORTED. 이때가 판 끝 |

- 바깥 시도 7번 × 안쪽 시도 2번 = FollowPath 14번이다. 로그 수와 꼭 같다.
- 사이에 든 Wait 5 s 세 번과 지도 지우기 · 다시 계획이 상한 뒤 약 18 s를 만든다.

### 4.2 상한 값이 코드로 가는 길 (`people_stop_wait_cap_s:=10`) [확정]

1. `sim/fleet_gz_sim/launch/one_pode.launch.py:55`가 인자를 선언한다. `:114-120`에서 숫자로 읽고(0 이상 확인), `:164`에서 `people_wait_cap_s=`로 넘긴다.
2. `sim/fleet_gz_sim/fleet_gz_sim/launch_parts.py:289`가 받고 `:328`에서 nav2 launch 인자 `people_stop_wait_cap_s`로 만든다.
3. `pode/pode_nav_config/launch/nav2.launch.py:374`가 인자를 선언하고 `:180`에서 묶는다. `:151`에서 `people_wait_cap()`으로 확인하고(`pode_nav_params.py:152-160`, 0 또는 5 s 이상), `:158`에서 `with_people_stop(..., wait_cap_s=cap_s)`을 부른다.
4. `pode/pode_nav_config/launch/pode_nav_params.py:194-195`가 감싼 컨트롤러마다 `people.wait_cap_s`를 넣는다.
5. 플러그인: `pode/pode_people_stop/src/people_stop.cpp:125`가 선언하고 `:166`에서 읽는다. `:574`에서 `over_cap = wait_cap_s_ > 0 && d.waiting && d.waited > wait_cap_s_`를 계산한다. `:609-617`에서 처음 넘을 때 경고를 남기고 `nav2_core::PatienceExceeded`를 던진다.
6. 값이 실제로 10 s로 들어간 근거: 로그의 `waited 10.0 s > wait_cap_s 10.0 s` 줄과, `people_diag` `wait_cap` 사건이 기다림 시작 뒤 10.0 s(예: 판 0은 6.54 → 16.56 s)에 있다.

이 길 끝에서 플러그인은 설계대로 **FollowPath 한 번**을 실패시킨다(설계 문서 `docs/design_people_stop_2026-12-05.md:175`). 판을 끝내는 것은 FollowPath가 아니라 NavigateToPose다.

### 4.3 왜 판이 상한에서 끝나지 않았나 [확정]

- nav_bench는 `NavigateToPose` 액션으로 goal을 보낸다(`tools/nav_bench/bench_node.py:12`, `:110`). 판의 status와 `t_end`는 NavigateToPose 결과다.
- 이 판의 행동 트리는 `plan_keep` 기본값(true) 때문에 `pode/pode_nav_config/bt/navigate_to_pose_w_replanning_and_recovery_goal_keep.xml`이다(`nav2.launch.py:57`, `:91`).
- 그 트리는 바깥 `RecoveryNode number_of_retries="6"`(28줄), 안쪽 FollowPath `RecoveryNode number_of_retries="1"`(41줄)이다. 복구 `RoundRobin`(56줄)은 지도 지우기와 `Wait wait_duration="5.0"`(62줄)을 번갈아 한다. 실패마다 `WouldAControllerRecoveryHelp`(44 · 51줄)를 지나 복구했다. 로그가 그 차례를 그대로 보여 준다(4.1절).
- 플러그인은 상한 뒤에도 기다림을 이어 간다. 그래서 다시 보낸 FollowPath도 모두 첫 계산에서 같은 예외로 끝난다(`people_stop.cpp:610-611` 주석). 결국 바깥 복구 6번을 모두 쓰고 나서야 NavigateToPose가 ABORTED로 끝났다.
- [추측] `WouldAControllerRecoveryHelp`가 `PATIENCE_EXCEEDED`를 "복구가 도울 수 있다"로 본다는 것은 Nav2 Jazzy 소스를 기억한 것이다. 이 저장소에서 확인하지 않았다. 다만 복구가 실제로 돌았다는 것은 로그로 [확정]이다.

### 4.4 다른 까닭은 아니다 [확정]

| 후보 | 아닌 근거 |
|---|---|
| 사람이 떠나서 끝남 | 상한 칸 다섯 판 모두 `wait_end` 사건이 없다. `resume_missing 5`, 선 뒤 움직임 0.0 m다. 켬 칸 `p_long`에서는 기다림이 선 뒤 약 32 s(판 시작부터 38.8 ~ 39.9 s)에 풀렸다. 상한 칸 판은 판 시작부터 34.2 ~ 35.1 s에 끝났으니 그 전이다 |
| nav_bench 판 시간 상한 | `tools/nav_bench/people_stop.yaml:11`의 `leg_timeout_s: 90.0`이다. 판 길이는 35 s뿐이다. 상태도 TIMEOUT이 아니라 ABORTED다 |
| 켬 칸 p_long과 같은 약 28 s | 켬 칸(상한 45 s) `p_long`은 10판 모두 SUCCEEDED다. 끝 − 선 때는 39.0 ~ 41.1 s다(`recheck/cap_timeline.txt` 1절의 `end-stop`. `cap_check.py --cap 45`를 켬 칸 판 기록에 참고로 돌려도 같은 값). 상한 칸의 약 28 s는 켬 칸과 같은 값이 아니다. 상한 + 행동 트리 복구 시간이다 |
| 진행 검사기만으로 끝남 | 켬 칸 `p_long`에서도 진행 검사기는 판마다 3번(10판 30번) FollowPath를 실패시켰다. 그래도 행동 트리가 복구해 판은 성공했다(`recheck/cap_timeline.txt` 4절). 진행 검사기 실패는 10 s 걸러 하나라 바깥 복구 6번을 다 쓰지 않는다. 상한 칸은 상한이 다시 보낸 goal을 곧바로 실패시켜 복구 6번을 18 s 안에 다 썼다 |
| 판정 도구 문제 | `cap_check.py`는 끝 = 판 기록 `t_end`(NavigateToPose 결과 시각), 선 때 = 사람이 띠에 든 뒤 한 번 움직였던 로봇이 처음 0.01 m/s 밑이 된 때로 잰다(기준 3절의 정의와 같다). 선 때(6.69 ~ 7.09 s)는 기다림 시작(6.54 ~ 6.92 s)보다 0.15 ~ 0.19 s 늦다. 이것은 기준이 예상한 범위다. 도구는 기준 글자대로 쟀다. 문제는 기준이 "판 끝 = 상한 시각"이라고 가정한 데 있다(4.5절) |

### 4.5 정리: 기준(판 설계)과 nav_bench 경로가 맞지 않았다

- 플러그인 상한 자체는 동작했다 [확정]. 선 뒤 9.84 ~ 9.94 s에 FollowPath를 실패시켰고, 그 뒤에도 서 있었으며, 사람에게 다가가지 않았다.
- 기준 C1은 "판(NavigateToPose)이 상한 무렵에 ABORTED로 끝난다"를 요구했다. 그러나 NavigateToPose 행동 트리의 복구가 그 실패를 18 s 동안 되풀이했다 [확정]. 기준 1절도 "상한을 넘기면 그 판은 실패(ABORTED)로 끝난다"라고 썼는데, 행동 트리 복구는 따지지 않았다.
- 진행 검사기(`pode/pode_nav_config/params/nav2_params.yaml:93-96`, 0.05 m · 10 s)가 상한 10 s보다 0.2 ~ 0.9 s 먼저 걸렸다(다섯 판 모두) [확정]. 상한 10 s는 진행 검사기 10 s와 거의 겹친다.
- [추측] 실물 운영에서도 같은 일이 생길 수 있다. MoveTo(nav_goal)처럼 NavigateToPose 행동 트리를 거치는 goal에서는 상한 뒤 관제가 실패를 받기까지 약 18 s 더 걸릴 것이다. pode_fsm이 FollowPath를 직접 보내는 관제 경로라면 FollowPath 실패를 바로 받는다. 하지만 이 판(bench, pode_fsm 없음)으로는 확인하지 못했다(기준 3절 끝).

## 5. 손 확인 넷 (`recheck/JUDGING_NOTES.md`)

| 번호 | 확인 | 결과 |
|---|---|---|
| 1 | 끔 legs json 수 = 끔 csv 판 수 | json 40개(`~/gz_runs/people_v3_off/legs/*.json`, 주 세션이 셈, 다시 세어도 40). csv `~/gz_runs/people_v3_off/people.csv` 행 40(`p_box` · `p_none` · `p_pass` · `p_stand` 각 10). **같다.** 끔 `people_wait` 표본 수 0(커밋된 도구 출력과 `handcheck_off.txt`의 `people_wait_n` 40판 모두 0) |
| 2 | `G10 DONE rc=` 줄 | `~/gz_runs/chain_g10.log`는 **없다**. 이번에는 G10을 따로 돌리지 않고 12-07 차례 사슬 하나로 돌렸기 때문이다. 같은 줄은 스크래치 사슬 로그 `C:/Users/pjw/AppData/Local/Temp/claude/95f025f67f393570/ed85ca25-6e98-4e0c-9dea-520ff81b1351/scratchpad/chain1207.log`에 `G10 DONE rc=0 2026-12-07T05:51:18+09:00`로 있다. 그 로그의 `JOB g10 START` ~ `JOB g10 END` 사이 G10 줄(G10 · 칸 · start · end · people_report · build · exit · 단위 시험, 'bogus' 줄 뺌)을 `runs/chain_g10_lines.txt`에 옮겼다. 칸 실패 줄(`rc=[1-9]`)은 없다. **통과** |
| 3 | 종합 규칙 | 켬 칸 합격 + 상한 칸 불합격 → **G10 불합격** |
| 4 | `handcheck_cap.txt`에 걸린 판 | `legs 5  failed 0: []`. 다섯 판 모두 `check1` · `check2` True(`people_wait_n` 171 ~ 176 ≥ 필요 68.4 ~ 70.2). **걸린 판 없음.** 유효 판 5 |

- 2번 덧붙임: 스크래치 사슬 로그는 터미널 경고(`your 131072x1 screen size is bogus. expect trouble`)가 섞여 몇 줄을 덮어썼다. 켬 칸 `p_long: exit` ~ `p_box start` 줄이 거기서 빠졌다(`chain_g10_lines.txt`에서도 빠짐). 같은 줄은 칸 기록 `runs/people_v3_on_runs.txt`에 모두 있다: `p_long`, `p_loop`, `p_box` 모두 `exit 0, 10/10 repeats`.
- 스크래치 로그는 재부팅이나 정리로 사라질 수 있다. 저장소에 남는 근거는 `runs/chain_g10_lines.txt`와 `runs/*_runs.txt`다.

## 6. 참고

### 6.1 `p_loop`(참고 장면, 판정 밖)

| | 이번(G10 켬) | 12-05 오후(G7) | 12-05 오전 |
|---|---|---|---|
| 성공 | 10/10 | 6/10(TIMEOUT 4) | 9/10 |
| 접촉 | 5판 · 8번 | 4판 · 38번 | 6판 · 16번 |
| 최소 거리 | 0.0 m | 0.0 m | (확인 안 함) |
| `not_entered` | 3 | 1 | 2 |

접촉 8번을 하나씩 풀었다(`recheck/p_loop_contacts.tsv`, `people_contacts.py`).

| 판 | 접촉 시각 s | 로봇 m/s | 로봇 rad/s | 기다림 | 감지 상태 | 나눔 |
|---|---|---|---|---|---|---|
| 1 | 9.34 ~ 11.14 | 0.120 | 0.346 | False | go | 움직이는 동안 |
| 2 | 9.47 ~ 11.27 | 0.025 | 0.752 | True | wait | 기다리는 중(제자리 회전 중) |
| 2 | 11.85 ~ 13.68 | 0.000 | 0.000 | True | wait | 서서 기다리는 중 |
| 3 | 17.38 ~ 19.32 | 0.003 | 0.206 | True | wait | 서서 기다리는 중 |
| 3 | 20.08 ~ 21.98 | 0.000 | 0.008 | True | wait | 서서 기다리는 중 |
| 5 | 9.54 ~ 11.30 | 0.000 | 0.000 | True | wait | 서서 기다리는 중 |
| 5 | 11.84 ~ 13.54 | 0.001 | 0.008 | True | wait | 서서 기다리는 중 |
| 8 | 9.40 ~ 9.76 | 0.120 | 0.030 | False | go | 움직이는 동안 |

- 기다리는 중 6번(그중 1번은 0.75 rad/s로 도는 중), 움직이는 동안 2번이다. 사람 대역은 0.08 ~ 0.10 m/s로 움직이고 있었다.
- 12-05 오후 TIMEOUT 넷(둘레 조건이 안 풀림)은 이번에 없다. 둘레 검사를 앞쪽으로 좁힌 것(`resume_clear_ahead`)의 효과로 보인다 [추측].
- 움직이는 동안 닿은 2번(판 1 · 8)은 감지 상태가 `go`였다. 사람이 옆 · 뒤에서 와서 띠 밖에서 닿은 것으로 보이지만 [추측], 하나씩 bag을 보지 않았다.

### 6.2 12-05와 견줌 (켬, 판정 장면)

- G3: 12-05 오후 `p_pass` `resume_fixed_s` 3.0 s 넘음 5판 → 이번 `resume_last_s` 넘음 0판, 12-05 지표 `resume_s`로도 0판.
- G4: `p_pass` 9/10 → 10/10. 12-05 오후 TIMEOUT(둘레 조건)이 없어졌다.
- G1 · G2 · G5 · G6 · G7: 12-05 오후와 같은 수준이다(3.1절 표).

## 7. [확정]과 [추측]

- [확정] 판정 도구 출력으로 켬 칸 G0 ~ G8 모두 채움(스크래치 옛 판 도구와 커밋된 판 도구 모두 `종합: 합격 (9개 기준)`). 기준 글자대로 G0에 `p_loop`를 넣으면 G0 미달이라, 켬 칸 합격은 도구의 읽기(판정 장면만)에 기댄 것이다.
- [확정] 상한 칸 C1 다섯 판 모두 실패(끝 − 선 때 27.50 ~ 28.36 s). C2 · C3 · C4는 실패 없음. 손 확인에 걸린 판 없음.
- [확정] 플러그인 상한은 선 뒤 9.84 ~ 9.94 s에 걸렸다(`people_diag` `wait_cap`, 로그 `waited 10.0 s > wait_cap_s 10.0 s`).
- [확정] 판 끝을 늦춘 것은 NavigateToPose 행동 트리의 복구다(바깥 6 + 안쪽 1, Wait 5 s 셋). FollowPath 실패 14번 뒤 `Goal failed`. 다섯 판 모두 같다.
- [확정] 진행 검사기(10 s)가 다섯 판 모두 상한보다 0.2 ~ 0.9 s 먼저 걸렸다.
- [확정] 사람이 떠나서, 판 시간 상한으로, 혹은 판정 도구 오류로 끝난 것이 아니다(4.4절).
- [확정] 이번 G0은 판정 장면만 센다. 12-05 오후의 읽기라면 `p_loop` `not_entered` 3 때문에 미달이다(종합은 바뀌지 않음).
- [추측] `WouldAControllerRecoveryHelp`가 `PATIENCE_EXCEEDED`를 복구 대상으로 보는 것(Nav2 Jazzy 소스 기억, 이 저장소에서 확인 안 함).
- [추측] 실물의 NavigateToPose 경로에서도 상한 뒤 약 18 s 늦게 실패가 전해질 것.
- [추측] `p_loop` TIMEOUT이 사라진 것은 `resume_clear_ahead` 덕이다. 움직이는 동안 닿은 2번은 띠 밖에서 사람이 온 것이다.

## 8. 못 한 것

- G8(TT-73 G9 관제 판): G10 불합격이라 돌리지 않았다(계획대로).
- 상한 뒤 pode_fsm의 동작(BLOCKED → 관제 다른 길): bench에 pode_fsm이 없어 보지 못했다(기준 3절 끝과 같음).
- `p_loop` 접촉 8번과 `not_entered` 3판을 bag으로 하나씩 보지 않았다.
- 끔 판을 main의 같은 장면과 견주지 않았다(12-05와 같음).
- Nav2 `WouldAControllerRecoveryHelp`의 오류 코드 목록을 소스로 확인하지 않았다.
- 판정 도구 두 파일(`recheck/g10_judge.py` · `g10_collect.sh`)이 작업 트리에서 옛 사본으로 덮어써졌던 것은 주 세션이 `git checkout`으로 커밋된 판(`4f419af9`)으로 되돌렸다. 주 세션이 커밋된 도구를 커밋된 collect와 같은 인자(`G10_OFF_LEGS`)로 다시 돌려 `judge_g10_committed_tool.txt`와 같은 출력을 확인했다. 칸 실패 검사(collect의 `bad`)는 `runs/chain_g10_lines.txt`로 손으로 했고 모두 rc=0이다.

## 9. 사용자가 정할 것

1. **상한이 무엇을 끝내야 하는지.** 지금 상한은 FollowPath 하나만 실패시킨다. 그 위의 NavigateToPose 행동 트리는 그 실패를 6번 복구한다.
   - 권고 A(고치는 쪽): 행동 트리에서 사람 앞 상한 실패를 복구하지 않게 한다. 다만 오류 코드 `PATIENCE_EXCEEDED`만으로 가르면 안 된다. 컨트롤러 서버는 일반 컨트롤러 실패가 `failure_tolerance`(지금 1.0 s, `pode/pode_nav_config/params/nav2_params.yaml:83`)를 넘을 때도 같은 코드로 끝낼 수 있어 [추측: Nav2 소스를 이번에 보지 않음], 그런 실패까지 복구 없이 끝나게 된다. 사람 앞 상한만 따로 알아볼 표지(별도 오류 코드 · 메시지 · 블랙보드 값)를 두고 그 표지일 때만 복구 없이 실패로 끝내는 갈래를 넣는다. 까닭: 상한의 목적은 "부른 쪽이 빨리 다른 길을 고르게"인데, 지금은 18 s 늦는다. 지도 지우기 · 5 s 기다리기는 사람이 서 있는 상황을 바꾸지 못한다. 이 경우 상한 칸 C1을 그대로 두고 다시 돈다.
   - 권고 B(함께 볼 것): 상한 값과 진행 검사기 10 s를 견주어 정한다. 지금 10 s 상한은 진행 검사기와 거의 같은 때 걸려 둘을 나눠 볼 수 없다. 켬 칸에서는 진행 검사기가 판마다 3번 FollowPath를 실패시켰는데도 행동 트리 복구 덕에 판이 성공했다. 상한 실패만 복구를 건너뛰게 하면 이 동작은 그대로 남는다.
   - 선택지 C(**기준을 느슨하게 하는 쪽**): C1을 "판 끝" 대신 플러그인 상한 사건(`wait_cap`)이나 첫 상한 FollowPath 실패로 잰다. 이번 자료로 다시 세면 9.84 ~ 9.94 s라 합격 쪽이 된다. 그러나 "goal이 상한 무렵 끝난다"는 끝에서 끝까지의 요구를 버린다. 판 뒤에 바꾸므로 기준 문서 "바꾼 기록"에 까닭과 바꾸기 전 판정(불합격)을 남겨야 한다.
   - 선택지 D(**기준을 느슨하게 하는 쪽**): C1 창을 행동 트리 복구 시간만큼 넓힌다(예: 상한 + 20 s). 실물에서 관제가 실패를 받기까지 약 28 s를 받아들인다는 뜻이다.
2. **G0을 어떻게 읽을지.** 이번 도구는 판정 장면만 센다(`p_loop` `not_entered` 3을 뺌). 12-05 오후는 `p_loop`까지 셌다. 다음 기준에서 하나로 정해야 한다.
3. **다음 판 순서.** A를 고르면 행동 트리를 고친 뒤 상한 칸(`p_long` × 5)만 다시 돌지, 켬 칸까지 다시 돌지 정한다. 행동 트리를 바꾸면 켬 칸의 다른 장면(진행 검사기 복구)에도 영향이 있을 수 있어, 켬 칸을 다시 도는 쪽이 안전하다.
4. 실물에 켤지: 이 판정으로는 켜지 않는다(기본 꺼짐 그대로, 12-06 사용자 결정 ⑤).

## 10. 파일

- `runs/people_v3_{on,off,cap}_people.csv` · `_people_report.txt` · `_runs.txt`: 칸마다 지표 csv, `people_report` 요약, 칸 기록.
- `runs/chain_g10_lines.txt`: 스크래치 사슬 로그에서 옮긴 G10 줄(5절 2번).
- `recheck/judge_g10.txt`: 켬 칸 판정(스크래치 옛 판 도구). `recheck/judge_g10_committed_tool.txt`: 같은 자료에 커밋된 판 도구(`4f419af9`)를 돌린 출력.
- `recheck/cap_check.txt`: 상한 칸 판정. `recheck/handcheck_{on,off,cap}.txt`: 손 확인 ① · ②.
- `recheck/p_loop_contacts.tsv`: `p_loop` 접촉 풀어 보기.
- `recheck/cap_timeline.py` · `cap_timeline.sh` · `cap_timeline.txt`: 4절의 근거(판마다 선 때 · 상한 사건 · 끝, 로그의 FollowPath 실패 수와 판 0의 차례, 켬 칸 `p_long` 진행 검사기 실패 수). 판 뒤에 쓴 확인용 도구이고 판정에 쓰지 않았다.
- 원자료(판 기록 json · launch 로그)는 WSL `~/gz_runs/people_v3_on` · `people_v3_off` · `people_v3_cap`에 있다(상한 칸 1.7 MB).
