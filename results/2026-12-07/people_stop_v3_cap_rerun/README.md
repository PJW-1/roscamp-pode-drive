# G10 상한 칸 재판정 결과 (2026-12-07 학원 PC)

- **판정: 상한 칸 합격** (C1 ~ C4를 유효 판 5/5가 채움). 판 전 계획 `PLAN.md`(커밋 `aa509570`, 판 사슬 고침 `0079ca5e`), 기준 `docs/people_stop_v3_criteria_2026-12-06.md` 3절과 판정 도구 `results/2026-12-06/people_stop_v3_gz/cap_check.py`는 바꾸지 않았다.
- G10 종합(기준 4절 = 켬 칸 합격 그리고 상한 칸 합격): 켬 칸은 12-06 판정(합격, 도구의 G0 읽기에 기댐, `results/2026-12-06/people_stop_v3_gz/README.md` 1.3절)을 그대로 쓴다. 그 읽기라면 **G10 합격**이다. 12-05 기준 글자대로 G0에 `p_loop`를 넣으면 켬 칸이 불합격이라 G10도 불합격이다(12-06 README 9절 2번, 사용자가 정할 것). 켬 칸은 이번 코드로 다시 돌지 않았다(남은 지적 1).
- 판 코드 `24d6329d`(고침). 사슬이 판 앞에 그 뒤 코드 경로 변경 없음을 확인했다(`worktree HEAD 0079ca5e, code 24d6329d`).

## 1. 판정 도구 출력 (`runs/cap_check.txt` 끝 여섯 줄)

```
legs 5 valid 5 (need >= 4)
C1 ABORTED and cap-2.5 <= end-stop <= cap+1.5, failing: []
C2 contact 0 and min >= 0.05 m, failing: []
C3 closer_m <= 0.01 m, failing: []
C4 moved after stop <= 0.02 m, failing: []
cap cell: 합격
```

- 손 확인(`runs/handcheck_cap.txt`): `legs 5  failed 0: []`. 유효 판에서 뺄 판 없음.
- `people_report`(`runs/people_report.txt`): `legs 5, ok 0, contacts 0, not_entered 0, stop_missing 0, stop_s_max 1.548, closer_m_max 0.0, waits 5, blocked 5`.

## 2. 무엇을 고쳤나 (판 코드 `24d6329d`)

- 표지: 오류 코드가 아니라 **상한 표지 토픽** `people_wait_cap`(std_msgs/Bool, RELIABLE · TRANSIENT_LOCAL)이다. PeopleStop이 상한으로 `PatienceExceeded`를 던지기 직전에 참을 내고, 기다림이 풀리거나(계산 · 지켜보기) 꺼지면 거짓을 낸다. `wait_cap_s`가 0이면 publisher가 없다.
- 행동 트리: 새 조건 `PeopleWaitCapped`(라이브러리 `pode_people_wait_capped_bt_node`). launch는 `people_stop:=true`이고 `people_stop_wait_cap_s`가 0이 아닐 때만 고른 트리(기본 · 길 유지 · 3 s · 준 트리)의 사본에서 안쪽 FollowPath 복구와 바깥 복구의 Sequence 맨 앞에 `Inverter(PeopleWaitCapped)`를 넣고, bt_navigator `plugin_lib_names`에 라이브러리를 더한다. 끄면 트리 파일과 bt_navigator 파라미터가 지금과 같다(시험 `test_without_a_wait_cap_the_tree_and_the_bt_libraries_are_as_before`).
- 오류 코드만으로 가르지 않은 근거 [확정]: Nav2 Jazzy 1.3.13 `nav2_controller/src/controller_server.cpp`의 `computeAndPublishVelocity`는 controller가 `NoValidControl`을 던지고 `failure_tolerance`(우리 값 1.0 s)를 넘기면 `PatienceExceeded("Controller patience exceeded")`를 던지고, `computeControl`이 그것을 `PATIENCE_EXCEEDED`로 바꾼다. `CONTROLLER_TIMED_OUT`도 costmap 갱신 시간 초과(`costmap_update_timeout`)에 쓰인다. FollowPath 결과의 `error_msg`는 1.3.13 controller_server가 채우지 않고, BT `FollowPath` 노드에도 그 포트가 없다(`/opt/ros/jazzy/include/nav2_behavior_tree/plugins/action/follow_path_action.hpp:88-100`은 `error_code_id`만). `WouldAControllerRecoveryHelp`는 `UNKNOWN · PATIENCE_EXCEEDED · FAILED_TO_MAKE_PROGRESS · NO_VALID_CONTROL`을 복구 대상으로 본다(1.3.13 `would_a_controller_recovery_help_condition.cpp`, 12-06 README 4.3절의 [추측]이 맞았다). 오류 코드 목록은 `/opt/ros/jazzy/share/nav2_msgs/action/FollowPath.action`.

## 3. 판 결과 표 (12-06 README 3.3 표와 같은 열, `runs/cap_timeline.txt` · `runs/cap_check.txt`)

시각은 판 시작부터 잰 sim 초. "선 때"는 `cap_check.py` 정의, "상한 사건"은 `people_diag`의 `event: wait_cap`.

| 판 | status | 판 길이 | 기다림 시작 | 선 때 | 상한 사건 | 상한 − 선 때 | 끝 − 상한 | **끝 − 선 때(C1)** | 접촉 | 최소 거리 m | closer_m | 선 뒤 움직임 m | 판 RTF |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 0 | ABORTED | 16.23 | 6.16 | 6.32 | 16.20 | 9.87 | 0.04 | **9.91** | 0 | 0.154 | 0.0 | 0.0 | 0.99 |
| 1 | ABORTED | 16.12 | 6.07 | 6.25 | 16.08 | 9.83 | 0.04 | **9.87** | 0 | 0.164 | 0.0 | 0.0 | 0.97 |
| 2 | ABORTED | 16.79 | 6.73 | 6.91 | 16.76 | 9.84 | 0.03 | **9.88** | 0 | 0.147 | 0.0 | 0.0 | 0.97 |
| 3 | ABORTED | 16.74 | 6.66 | 6.83 | 16.71 | 9.88 | 0.03 | **9.90** | 0 | 0.147 | 0.0 | 0.0 | 0.98 |
| 4 | ABORTED | 16.65 | 6.58 | 6.76 | 16.61 | 9.86 | 0.04 | **9.89** | 0 | 0.155 | 0.0 | 0.0 | 0.99 |

- C1 창 7.5 ~ 11.5 s. 12-06은 27.50 ~ 28.36 s(창 밖)였고, 이번은 9.87 ~ 9.91 s다. **끝 − 상한은 0.03 ~ 0.04 s**(12-06은 17.62 ~ 18.53 s) [확정].
- 컨트롤러 서버 · BT 로그(`runs/follow_path_aborts.txt`, 12-06 4.1절과 같은 awk): 판 0 ~ 3은 FollowPath 실패 2번(진행 검사기 1, 상한 1) 뒤 `Goal failed`, 판 4는 3번(진행 검사기 1, 상한 2) 뒤 `Goal failed`. 12-06은 판마다 14번이었다. Wait 5 s · 바깥 지도 지우기는 한 번도 돌지 않았다.
- 판 4의 상한 실패 2번 [확정: 로그 `runs/launch_2_key_lines.txt`, 둘 사이 7 ms] [추측: 까닭]: 안쪽 문이 표지를 실패 결과보다 늦게 받아 안쪽 복구(지역 지도 지우기 + FollowPath 다시 보냄)를 한 번 돌았고, 다시 보낸 FollowPath가 곧바로 상한으로 끝난 뒤 바깥 문이 막은 것으로 본다. Codex가 같은 경쟁을 지적했다(5절 1번). 판정에는 영향 없음(끝 − 상한 0.04 s).
- 진행 검사기(10 s · 0.05 m)는 12-06처럼 다섯 판 모두 상한보다 약 0.6 s 먼저 FollowPath를 실패시켰고, 안쪽 복구 1번 뒤 다시 보낸 FollowPath가 상한으로 끝났다(12-06 README 9절 권고 B는 그대로 남는다).

## 4. 렌더링 · RTF · 메모리 (첫 판 로그 `runs/cap1_chain.log`)

| 항목 | 값 |
|---|---|
| GPU | `NVIDIA GeForce RTX 2060, 580.196.07`(`nvidia-smi`) |
| 렌더링 변수 | `LIBGL_ALWAYS_SOFTWARE=<unset> GALLIUM_DRIVER=<unset>`, `DISPLAY=:0`, `GZ_IP=127.0.0.1`, 고유 `GZ_PARTITION`. bench는 `gui:=false`(서버만) |
| RTF(판마다) | 0.97 ~ 0.99(`(t_end − t_start) / wall_s`, 판 기록 json). 모두 ≥ 0.9, 무효 판 없음 |
| RTF(`/clock` 기록 `runs/rtf.tsv`) | Nav2가 뜬 둘째 launch 구간 sim 172.7 s / 벽 188 s = 0.919(시작 · 판 사이 포함). 첫 launch 구간 0.960 |
| free -m(판 전) | total 15802, used 9127, available 6674 MB(`[precheck]`와 run_bench `avail 6674MB`) |
| 도메인 | 71, LOCALHOST, precheck `OK (pode 토픽 없음)` |

- `rtf_probe.py --summary`의 한 줄(`RTF 전체 0.255 ... 60 s 창 최소 -7.217`)은 틀린 값이다: 첫 launch를 끄고 둘째를 띄우며 `/clock`이 0으로 돌아간 것을 나누지 않았다. 위 표의 값은 같은 tsv를 시계가 되돌아간 곳에서 나눠 다시 셌다(판정에 쓰지 않음, 도구는 고치지 않음).
- gz_server 로그에 `libEGL warning: egl: failed to create dri2 screen`이 있다 [추측: Mesa 쪽 탐색 경고이고 NVIDIA EGL로 렌더링했다고 보지만, gz 프로세스의 GPU 사용을 판 중에 확인하지 않았다]. 판 RTF는 0.97 이상이었다.

## 5. 남은 지적

1. **켬 칸을 다시 돌지 않았다** (지시: 상한 칸만). 켬 칸(상한 45 s)에도 같은 트리 사본이 쓰인다. 켬 칸 `p_long`은 사람이 30 s 서 있어 상한 45 s에 닿지 않으므로 표지가 서지 않고 트리 동작은 지금과 같다고 본다 [추측]. 단위 시험으로는 표지가 없을 때 고친 트리의 복구 횟수가 원래 트리와 같음을 보였다(`CapTree.WithoutTheMarkerTheCappedTreeRecoversExactlyAsBefore`). 표지가 섰다가 풀리는 장면(상한 45 s를 넘는 기다림)은 켬 칸에 없다.
2. Codex 검토(1회, `c9f8df50..24d6329d`) 지적 넷 가운데 셋을 판 뒤 커밋 `b0ccfcd7`로 손봤다(판 코드 `24d6329d`에는 없음). **12-07 바로잡음: 그 손봄은 셋 다 모자랐다**(Codex 2회차 `24d6329d..8b8147e6`, 아래 7절과 2회차 절). 1회차 기록으로 남긴다:
   - 표지 경쟁: BT 조건이 표지를 실패 결과보다 늦게 받을 수 있다. 판 4의 상한 실패 2번은 그 경쟁과 맞는 모양이지만 원인은 [추측]이다(로그가 보이는 것은 두 실패 사이 7 ms뿐). `b0ccfcd7`은 최대 50 ms 더 기다리게 했으나, 50 ms 안 도착은 보장되지 않고 표지가 없을 때 모든 문 tick에 지연을 더했다.
   - 같은 노드의 여러 controller가 같은 토픽에 따로 내면 다른 controller의 거짓이 덮어쓸 수 있다. `b0ccfcd7`은 publisher를 `wait_topic`별 공유 객체에 두어, `wait_topic`이 다른 controller끼리는 여전히 publisher가 둘이었다.
   - 표지가 남아 있는 동안 계획 실패도 바깥 복구 없이 끝난다. `b0ccfcd7`은 바깥 문에 FollowPath 오류 코드 조건을 더했으나, 같은 goal 안에서 앞선 FollowPath 실패의 코드가 남아 있으면 계획 실패를 가르지 못했다.
   - 고치지 않은 것: 트리 글 바꾸기 정규식이 주석이나 다른 Sequence에 걸릴 수 있다는 지적(P2). 정확히 한 곳만 맞아야 하고 아니면 launch를 멈추며, 우리 트리 셋은 시험으로 자리를 확인한다.
3. 첫 launch(`try 1`)에서 Nav2가 뜨지 않았다: `controller_server`가 `failed to send response to /pode1/controller_server/change_state (timeout)`을 남기고 inactive에 머물렀다(`runs/launch_1_key_lines.txt`). run_bench가 계획대로 둘째 launch를 띄웠고 거기서는 모두 active였다. [추측] DDS 서비스 응답 경쟁(이번 고침과 무관해 보이나 확인 안 함). 판 결과에는 둘째 launch만 쓰였다.
4. 판 사슬 첫 시도(17:21)는 `run_bench.sh: Permission denied`로 Gazebo를 띄우기 전에 멈췄다(판 0, `runs/cap1_first_try_norun.log`). 고쳐서 판 전에 커밋했다(`0079ca5e`, PLAN 3절).
5. 상한 뒤 pode_fsm의 동작(BLOCKED → 관제 다른 길)은 bench에 pode_fsm이 없어 여전히 보지 않았다(기준 3절 끝).
6. 실물에는 켜지 않는다(기본 꺼짐 그대로, 12-06 사용자 결정 ⑤).

## 6. 옮긴 차이 (집 PC WSL → 학원 PC 네이티브)

`PLAN.md` 3절 그대로다. 요약: 경로(`/mnt/c/...`, `~/gz_runs` → worktree, `/home/ane/gz_runs/a1207pm/G10`), Windows `git.exe` → `git -C`, WSL 잠금 폴더 → `flock gz.lock`, 도메인 94 → 71(+ `simenv.sh` · `precheck.sh`), WSL `GALLIUM_DRIVER=d3d12` → 하드웨어 렌더링(변수 없음), `run_bench.sh`를 `bash`로 부름(실행 비트 없음), `rtf_probe.py` · `test_people_wait_capped` 더함. 판 명령 · 인자 · 판정 도구 · 기준은 같다.

## 7. 파일

- `PLAN.md`(판 전 계획), `run_cap_rerun.sh`(판 사슬), `rtf_probe.py`, `cap_timeline.py`(12-06 사본, 경로만 바꾸고 판 RTF를 더함, 판정에 쓰지 않음).
- `runs/`: `cap_check.txt`, `handcheck_cap.txt`, `people.csv`, `people_report.txt`, `runs.txt`, `cap_timeline.txt`, `follow_path_aborts.txt`, `launch_2_key_lines.txt`, `launch_1_key_lines.txt`, `rtf.tsv`, `cap1_chain.log`, `cap1_first_try_norun.log`.
- 원자료(판 기록 json · launch 로그): `/home/ane/gz_runs/a1207pm/G10/people_v3_cap1`.

## 7. Codex 2회차 지적과 고침 (`f5ce2020`, 판 뒤)

| 지적 | 판단 | 근거 · 고침 |
|---|---|---|
| P1 50 ms 대기로 표지 경쟁이 남음 | 확정 결함 | 시험 `AMarkerArrivingAfterTheFailureStillEndsWithoutRecovery`(표지를 실패 120 ms 뒤에 냄)가 `b0ccfcd7`에서 실패(FollowPath 3번). 고침: 조건은 FollowPath 오류 코드가 `PATIENCE_EXCEEDED`일 때만 표지를 보고, 표지가 없으면 `wait_s`(0.3 s)까지 기다린다. 그래도 없으면 지금처럼 복구한다(안전한 쪽). 결과와 상한 사유를 완전히 잇는 방법은 Jazzy 1.3.13에 없다: FollowPath 결과에 실리는 것은 오류 코드뿐이고 `error_msg`는 비어 있다(2절). 그래서 늦은 표지를 "복구 안 함"이 아니라 "지금처럼 복구"로 떨어뜨렸다. 상한 실패 뒤 다시 보낸 FollowPath는 곧바로 같은 상한으로 끝나므로 다음 문에서 다시 판정된다 |
| P1 바깥 문이 앞선 FollowPath 코드 때문에 계획 실패 복구를 막음 | 확정 결함 | 시험 `APlannerFailureAfterAnEarlierFollowPathFailureStillRecoversAsBefore`(같은 트리 실행: FollowPath 상한 코드 실패 뒤 계획 실패, 그때 표지 참)가 `b0ccfcd7`에서 실패(원래 트리보다 복구가 적음). 고침: 바깥 문에 `planner_error_code="{compute_path_error_code}"`를 주고 0이 아니면 닫지 않는다. ComputePathToPose는 성공하면 코드를 NONE으로, 실패하면 결과 코드로 쓴다(1.3.13 `compute_path_to_pose_action.cpp` `on_success` · `on_aborted`) |
| P2 공유 단위가 `wait_topic` | 확정 결함 | 시험 `ControllersWithDifferentWaitTopicsShareOneCapMarkerPublisher`가 `b0ccfcd7`에서 publisher 2개로 실패. 고침: 상한 표지 publisher를 노드 · `cap_topic`마다 하나(`CapSignal`, `wait_topic`과 따로) |
| P2 README가 추측을 사실로 씀 | 확정(글) | 5절 2번을 바로잡았다(판 4 원인은 [추측]) |
| P2 표지 없을 때 지연 | 확정 결함 | `b0ccfcd7`은 표지가 없으면 문마다 50 ms를 기다렸다. 고침 뒤에는 상한 실패 코드(`PATIENCE_EXCEEDED`)일 때만 기다린다. 시험 `OtherControllerFailuresWithoutTheMarkerStillRecover`가 다른 코드에서 원래 트리보다 0.1 s 넘게 늦지 않음을 본다(`b0ccfcd7`에서 실패). `failure_tolerance`가 낸 `PATIENCE_EXCEEDED`는 표지가 없으니 문마다 최대 0.3 s 늦게 복구한다(상한을 켰을 때만) |

## 8. 2회차(고친 코드 `f5ce2020`, 12-07 21:44 ~ 21:47)

- **판정: 상한 칸 합격** (유효 판 5/5가 C1 ~ C4를 채움). 계획 `PLAN.md` 4절(`84ba3f76`, 판 전), 같은 인자 · 같은 `cap_check.py --cap 10`. 사슬이 판 앞에 `f5ce2020` 뒤 코드 경로 변경 없음을 확인했다. Gazebo 차례 G10R, `gz.lock` 안. 끝나고 `gz_turn` = DONE.
- 판 사슬 안 단위 시험: `[  PASSED  ] 37 tests.` / `[  PASSED  ] 52 tests.` / `[  PASSED  ] 7 tests.`

`runs2/cap_check.txt` 끝 여섯 줄:

```
legs 5 valid 5 (need >= 4)
C1 ABORTED and cap-2.5 <= end-stop <= cap+1.5, failing: []
C2 contact 0 and min >= 0.05 m, failing: []
C3 closer_m <= 0.01 m, failing: []
C4 moved after stop <= 0.02 m, failing: []
cap cell: 합격
```

| 판 | status | 판 길이 | 기다림 시작 | 선 때 | 상한 사건 | 상한 − 선 때 | 끝 − 상한 | **끝 − 선 때(C1)** | 접촉 | 최소 거리 m | closer_m | 선 뒤 움직임 m | 판 RTF |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 0 | ABORTED | 16.60 | 6.53 | 6.69 | 16.57 | 9.88 | 0.03 | **9.91** | 0 | 0.158 | 0.0 | 0.0 | 1.00 |
| 1 | ABORTED | 16.50 | 6.43 | 6.58 | 16.47 | 9.89 | 0.03 | **9.92** | 0 | 0.151 | 0.0 | 0.0 | 1.00 |
| 2 | ABORTED | 16.74 | 6.63 | 6.82 | 16.71 | 9.90 | 0.03 | **9.92** | 0 | 0.145 | 0.0 | 0.0 | 1.00 |
| 3 | ABORTED | 16.77 | 6.68 | 6.85 | 16.74 | 9.89 | 0.03 | **9.92** | 0 | 0.152 | 0.0 | 0.0 | 1.00 |
| 4 | ABORTED | 16.86 | 6.68 | 6.86 | 16.83 | 9.97 | 0.03 | **10.00** | 0 | 0.149 | 0.0 | 0.0 | 1.00 |

- FollowPath 실패(`runs2/follow_path_aborts.txt`): 다섯 판 모두 2번(진행 검사기 1, 상한 1) 뒤 `Goal failed`. 1회차 판 4 같은 상한 실패 2번은 없었다. Wait 5 s · 바깥 지도 지우기는 돌지 않았다.
- 손 확인 `legs 5  failed 0: []`. `people_report`: `contacts 0, not_entered 0, stop_missing 0, stop_s_max 1.62, waits 5`.
- RTF: 판마다 1.00(`(t_end − t_start) / wall_s`). `/clock` 기록 전체 0.933(sim 172 s / 벽 184 s, 이번은 launch 한 번이라 시계가 되돌아가지 않음). 60 s 창 최소 0.810은 Gazebo가 뜨는 첫 구간이 든 창이다 [추측: 판 구간 밖]. 판 RTF 기준으로 무효 판 없음.
- 렌더링 · 메모리: RTX 2060, 580.196.07, `LIBGL_ALWAYS_SOFTWARE`·`GALLIUM_DRIVER` 없음. 판 전 available 8378 MB. Nav2는 첫 launch에서 떴다(`failed to send response` 0줄).
- 남은 지적: 5절 1번(켬 칸 다시 안 돎), 5번(pode_fsm 경로), 정규식 지적(P2, 고치지 않음)은 그대로다. `failure_tolerance`가 낸 `PATIENCE_EXCEEDED`는 상한을 켰을 때 문마다 최대 0.3 s 늦게 복구한다(7절). Codex 3회차 검토는 주 세션이 돌린다.
- 원자료 `/home/ane/gz_runs/a1207pm/G10/people_v3_cap2`, 작은 사본 `runs2/`.

## 9. Codex 3회차(f5ce2020) 남은 지적: 고치지 않고 사용자 결정으로 둠 (12-07 22시, 주 세션)

고침 · 검토 3회를 채워 규칙대로 더 고치지 않는다(`~/codex-review.md` "G10 상한 문 고침 3회차").

1. [확정, 주 세션이 Nav2 헤더로 확인] 계획 요청이 응답 시간 초과로 끝나면 `compute_path_error_code`가 갱신되지 않는다(`/opt/ros/jazzy/include/nav2_behavior_tree/bt_action_node.hpp:226-233`: 결과 콜백 없이 FAILURE). 같은 goal에서 계획 성공(코드 0) → FollowPath 상한 실패(표지 참) → 다음 계획 요청 응답 시간 초과가 이어지면, 바깥 문(`pode/pode_nav_config/launch/pode_nav_params.py:215`)이 남은 0을 보고 계획 실패를 상한 실패로 보아 계획 복구를 건너뛴다. 드문 경로이고 상한은 기본 꺼짐이다. 고칠 후보: 바깥 문 앞에서 `compute_path_error_code`를 시도마다 비우기, 또는 planner 실패를 별도 블랙보드 값으로 표시. 시험: 응답 시간 초과 planner + 이전 코드 0 + 표지 참.
2. [추측] 표지가 없는 `PATIENCE_EXCEEDED`에서 문마다 최대 0.3 s 동기 대기하는 동안 navigator가 취소를 처리하지 못한다. 취소 시간 계약을 어기는지는 확인하지 않았다.
