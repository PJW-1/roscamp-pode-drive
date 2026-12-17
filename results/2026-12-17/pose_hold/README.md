# 자세가 낡았을 때 마지막 자세 보내기 (hold_last_pose · POSE_HOLD)

- 가지: `feat/pose-hold-2026-12-17` (main `30180a58f`에서). 기본 꺼짐. main 병합 · 배포 없음.

## 1. 판 전 기준

적은 때: 2026-12-17, 코드와 시험 전. 결과를 본 뒤 바꾸지 않는다.

왜 이 단계인가: 바뀌는 것은 `RobotState`에 실리는 값뿐이라 주행 시험이 필요 없다. 단위 시험(진짜 `pode_fsm` 노드 + 가짜 Nav2)으로 본다.

합격(모두):

| 번호 | 조건 | 기준 |
|---|---|---|
| 1 | 켬, TF가 낡음, LOCALIZING 아님 | `pose`는 마지막 자세, `stamp`는 그 자세의 시각 |
| 2 | 켬, LOCALIZING | 지금과 같음(`pose` 비움, `stamp`는 현재 시각) |
| 3 | 끔 | 지금과 같음. 기존 `pode_fsm` 시험이 모두 통과 |

기록만 하는 것: 낡은 자세 경고 로그, 키트 스위치 시험.

기존 시험이 떨어지면 바탕 커밋(`30180a58f`)에서도 떨어지는지 같은 환경에서 확인하고, 떨어진 이름과 함께 적는다.

## 2. 판정: 합격

| 번호 | 결과 | 시험(`pode/pode_fsm/test/test_ros_pose_hold.py`) |
|---|---|---|
| 1 | 합격. 로봇을 (0.80, 1.20, 0.30)으로 옮긴 뒤 TF를 끊음: `pose`는 그 자세, `stamp`는 마지막 TF의 시각(1.0 s 넘게 지난 값) | `test_on_a_stale_pose_is_sent_as_the_last_one_with_its_own_stamp` |
| 2 | 합격. `pose` (0, 0, 0), `stamp`는 현재 시각. TF가 돌아오면 IDLE과 새 자세 | `test_on_localizing_still_sends_an_empty_pose_stamped_now` |
| 3 | 합격. 끔은 (0, 0, 0)과 현재 시각 그대로. `pode_fsm` 전체 799개 통과, 실패 0, 건너뜀 6(원래 건너뛰던 `test_ros_matches_fake_pode.py`) | `test_off_by_default_a_stale_pose_is_sent_empty` + 기존 시험 |

마지막 자세를 보내지 않게 고친 사본에서는 1번 시험이 떨어진다(시험이 실제로 가려낸다).

기록만: 키트 시험 `tools/test/test_real_pode.py`와 `transport_cleaner/test_robots.sh` 통과(아래 3절), 경고 로그 시험 3개 통과.

## 3. 시험을 돌린 과정

- 첫 전체 시험(키트 시험과 동시에, 부하 20 이상)에서 2개가 떨어졌다.
  - 새 시험 1번: 잠금 직전에 온 TF를 제어 박자가 못 본 시험 쪽 경합. TF를 멈추고 0.3 s 뒤에 잠그게 고쳤다. 기댓값은 그대로다.
  - 기존 `test_something_behind_stops_the_backup_and_the_path_is_tried_again`: 6 s 안에 costmap 지우기가 안 옴. 혼자 5번, 전체로 한 번 더 돌려 모두 통과.
- 같은 때 `test_robots.sh` 4건도 떨어졌고, 따로 다시 돌리니 가지 197건 · 바탕(`30180a58f`) 193건 모두 통과.
- `test_real_pode.py`는 첫 판 328개 통과 · 1개 실패(`test_deploy_rollback_marks_changed_files_newer`). 커밋하지 않은 `node.py` 때문이었고 커밋 뒤 통과. 커밋 뒤에는 이 시험과 `POSE_HOLD` 시험만 다시 돌렸다.
- 전체 시험 뒤 1번 시험을 더 조였다(처음 자세가 아닌 자세로 옮긴 뒤 끊음). 새 시험 파일만 3번 다시 돌려 모두 통과. 느슨하게 한 시험은 없다.

## 4. 코드로 본 것

**LOCALIZING이 아닌데 자세가 없는 때는 아주 짧다.**
제어 박자(20 Hz)가 자세가 없으면 바로 상태를 LOCALIZING으로 바꾸고 하던 목표를 `NAV_ABORTED`로 끝낸다(`core.py` `tick`).
그래서 (0, 0, 0)이 LOCALIZING 아닌 상태로 나가는 것은 자세가 낡은 순간부터 다음 제어 박자까지(약 50 ms) 사이에 상태 발행(200 ms마다)이 걸린 때뿐이다. 한 번 끊길 때 많아야 한 메시지이고, 걸리는 비율은 계산으로 약 4번에 1번이다(박자가 밀리면 는다. 재지 않았다).
odom이나 AMCL이 오래 멈춰도 그 뒤 메시지는 모두 LOCALIZING이라 관제가 건너뛴다.

**LOCALIZING 밖에서 기억한 자세가 한 번도 없는 경우는 생기지 않는다.**
LOCALIZING을 푸는 곳은 제어 박자 하나이고, 그 박자는 얻은 자세를 먼저 기억한다. `no_motion`은 자세가 늘 있다. 그래도 그런 경우가 오면 지금과 같이 비운 채 보낸다(시험 있음).

**이 스위치로 막지 못하는 (0, 0)이 있다.**
관제는 로봇 위치를 (0, 0)에서 시작하고(`fleet_core/traffic/zone/robots.py` `Robot`), LOCALIZING 보고의 좌표는 받지 않는다(`progress.py`).
그래서 관제를 켠 뒤 로봇이 LOCALIZING만 보고했거나 아직 보고가 없으면 `/fleet/robots`의 x, y가 (0, 0)이다.
`/pode1/state`를 바로 그리는 화면이면 LOCALIZING 메시지의 빈 자세도 (0, 0)으로 보인다.
팀원이 본 것이 어느 쪽인지는 확인하지 않았다.

## 5. 경고 로그

스위치와 상관없이 종류마다 5 s에 한 번 찍는다.

| 로그 | 뜻 |
|---|---|
| `stale pose: last one is 1.04 s old` | 자세를 잃음(LOCALIZING으로 바뀐 뒤도 포함) |
| `stale pose in state IDLE: sent an empty pose` | (0, 0, 0)이 LOCALIZING 밖에서 실제로 나감. 켰으면 `sent the last pose` |

## 6. 한계

- 기억하는 자세는 제어 박자와 상태 발행 때 얻은 것이라, 다른 콜백이 본 자세보다 최대 약 50 ms 늦을 수 있다.
- 시작할 때부터 이미 낡은 TF만 오면 경고를 찍지 않는다(상태는 LOCALIZING).
- `robots.sh`의 옛 묶음 확인은 다른 스위치처럼 `start.sh`만 본다. `start.sh`만 새것이고 launch나 `pode_fsm`이 옛것이면 조용히 무시된다.
- 실물 · Gazebo에서 켜 본 적이 없다.

## 7. 로봇에 넣을 때의 범위

- 빌드할 패키지: `pode_fsm` 하나.
- 스위치를 쓰려면 키트 파일 `start.sh` · `real_pode.launch.py`도 새것이어야 한다(`deploy.sh`가 함께 보낸다).
- PC 쪽: `transport_cleaner/robots.sh` · `conf.sh`. 시연 프로필 `demo_1214.conf`에는 넣지 않았다(끔).

## 8. Codex 검토(한 번)

지적 4건. 1번 시험이 처음 자세와 마지막 자세를 가르지 못하던 것을 고쳤고, 나머지는 6절에 한계로 적었다(동작은 바꾸지 않음).
