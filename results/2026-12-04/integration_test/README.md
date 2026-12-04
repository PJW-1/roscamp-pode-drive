# 팀 통합 시험 결과 (관제 · 로봇 쪽, 2026-12-04)

- 이 문서는 관제(fleet)와 운반 · 청소 로봇(Pode) 쪽에서 본 결과다. 다른 파트(central, bridge, Phody, Phony)는 우리 기록에 보이는 사실만 적고, 짐작은 [추측]으로 표시한다.
- 시각은 모두 한국 시각(UTC+9). 관제 기록(`fms_*.jsonl`)의 `t`는 epoch 초다.
- 숫자는 아래 "7. 기록 위치"의 파일에서 다시 읽어 확인했다. 기록 파일에 없는 값(현장에서 직접 본 값)은 "현장 확인"으로 표시한다.

## 1. 개요

### 1.1 구성

| 항목 | 값 |
|---|---|
| 네트워크 | 디스커버리 서버 192.168.0.252:11811, 도메인 6 |
| 1차 관제 | 팀 저장소 1.5 계약 브랜치 빌드 |
| 2~4차 관제 | 로컬 브랜치 `test/it-1204-sync` = 1.5 브랜치 `3d0e0db2` + 동기화 `769a83c5`(작업 트리 `~/ros2camp/wt/it-1204-sync`). 2차는 `run2/fleet_params_it2.yaml`, 3 · 4차는 같은 빌드에 `robots:="pode1 pode3"` |
| 관제 파라미터(2차 기록 머리) | `clean_max_laps 1`, `clean_reach_m 0.18`, `clean_conflict_reach_m 0.18`, `clean_hold_check all`, `clean_wait_max_s 20`, `clean_defer_limit 3`, `battery_low_pct 0`(꺼짐). 4차도 `battery_low_pct 0` |
| 도킹 | 로봇은 `DOCK_STUB=1`, PC의 `real_dock_wait`가 3 s 기다린 뒤 로봇 자리로 도킹을 판정 |
| 청소 로봇 | 2차만 pode2(청소 관제 대상 `cleaners: ['pode2']`). `CLEANER=1`은 쓰지 않음(6절) |

### 1.2 관제 띄운 차례와 로봇 자리

| 차 | 관제 기록 | 시작 → 끝 | 로봇(관제 첫 보고 자리) | 주문 보드 |
|---|---|---|---|---|
| 1 | `fleet_1.log` · `fms_1.jsonl` | 15:29:26 → 15:57:25 | pode1 P-1 (0.12, 0.10), pode3 P-3 (0.64, 0.10) | 15:37:47부터 `RUN`, 주문 없음 |
| 2 | `fleet_2.log` · `fms_2.jsonl` | 17:08:41 → 17:37:03 | pode1 P-2 (0.38, 0.10), pode2 P-1 (0.12, 0.10, 청소), pode3 P-3 | 받지 못함(central 꺼짐) |
| 3 | `fleet_3.log` · `fms_3.jsonl` | 17:37:38 → 17:40:04 | pode1 P-2, pode3 P-3 | 받지 못함(central 꺼짐). 로봇을 다시 띄우려고 멈춤 |
| 4 | `fleet_4.log` · `fms_4.jsonl` | 17:45:33 → 17:57:03 | pode1 P-2, pode3 P-3(17:46:20 IDLE) | 17:45:35 `RUN` 빈 보드 → 17:48:00 주문 1건 |

- 하루 동안 주문은 4차의 `O-20261204-0002-1` 하나뿐이다. 1~3차 관제 기록에 주문 id가 없다.
- 1차는 주문 없이 대기만 했다. 15:55:01 pode1, 15:55:09 pode3 `COMM_LOST`는 판 끝에 로봇을 멈춘 것이다.
- 2차 끝: 17:36:19 pode2 `COMM_LOST`(사용자가 17:36경 pode2 전원을 끔). 사용자가 청소를 빼고 운반 두 대로만 하기로 했다.

## 2. 주문별 표

| 항목 | 값 |
|---|---|
| 주문 | `O-20261204-0002-1` |
| 상품 | choco_bar 1, mentos 1 |
| 배정 로봇 | pode3(배차 때 배터리 5.9 %, P-3에서 출발) |
| 받음 | 17:48:00.635(PC bag `/central/orders`), 관제 입력 17:48:00.690 |
| 배차 | 17:48:00.690 `ORDER_SENT pode3-1`(받은 같은 tick) |
| W 도착 · 도킹 | 17:48:19.49 W, 17:48:22.59 `DOCKED WORK` x 1.4 cm, y -1.9 cm → `ORDER_BOUND`. 배차부터 21.9 s |
| 담기 | `FillCmd` 17:48:22.59 → 성공 17:50:40.09, 137.5 s. arm_left PICKING 17:48:53 · PLACING 17:49:34 · mentos 담김 17:49:56 · IDLE 17:50:05, arm_right PICKING 17:49:44 · PLACING 17:50:15 · choco_bar 담김 17:50:34 · IDLE 17:50:40 |
| 담긴 것 | placed {mentos 1, choco_bar 1}, missing {}, placed_confirmed 같음, uncertain {}. `FILL_PLACED_*` 경고 없음 |
| O로 · 도킹 | 17:50:40.09 출발(급행 `EXPRESS`, `LANE_DIRECTION_SET EXPRESS from W_X`) → 17:50:56.80 O → 17:50:59.89 `DOCKED OUTBOUND` x 3.9 cm, y 0.6 cm. 출발부터 19.8 s |
| 바구니 교환 | `SwapCmd`(arm_ship, take_full + put_empty) 17:50:59.89 · 17:51:01.99 · 17:51:04.09 → 모두 `REJECTED`(응답 0.1 s 안) → 17:51:04.19 `SWAP_FAILED` |
| 결과 | 17:51:04.19 `ReportOrder HELD`, hold_reason `ARM_FAULT`, placed {mentos 1, choco_bar 1}. 받음부터 183.5 s |
| 관리자 명령 | 17:52:28.07 `force_partial` ACCEPTED → `ArmReset` → `SwapCmd` 3번(17:52:28.09 · 17:52:30.29 · 17:52:32.39) 모두 `REJECTED` → 17:52:32.49 `SWAP_FAILED`, 다시 HELD |
| 끝 상태 | 출고 안 됨. pode3은 O에 선 채(관제 끝 17:57:03, (0.324, 0.888)) |

- 거절 까닭(Phony 담당 팀원이 사용자에게 전함, 17:53경): Phony가 바구니를 "찬 바구니가 아님"으로 보고 거절했다. 관제 기록에서 Phody는 2개를 담았다.
- PC bag의 `/arm_ship/state`는 17:45:36부터 bag 끝 17:57:05까지 `TAKE_WAITING`, `last_request_id`도 그대로다(교환 시도 중 상태 변화 없음).

## 3. 사건 · 경고 표

| 시각 | 출처 | 코드 | 내용 |
|---|---|---|---|
| 15:29:30 | 관제 1차 | ARM_STATE_LOST | arm_left · arm_right 상태 없음, 배차 막힘 |
| 15:30:18~15:31:17 | 관제 1차 | WAIT_LOCALIZING / LOCALIZED | pode1(P-1에 선 채) 8번 오감. 상태가 LOCALIZING, 자리 (0, 0)으로 들어옴. 가장 긴 것 18.5 s(15:30:43 → 15:31:02) |
| 15:36:21 | 관제 1차 | ARM_STATE_BACK | arm_left · arm_right IDLE (Phody) |
| 15:37:47 | PC bag | central RUNNING | `/system/mode` NORMAL 15:37:46, `/central/orders` RUN 빈 보드 |
| 15:55:01 / 15:55:09 | 관제 1차 | COMM_LOST | pode1 / pode3(판 끝에 로봇 멈춤) |
| 17:08:44 | 관제 2차 | CLEAN_LAP_START | pode2, 14줄 |
| 17:08:45 | 관제 2차 | ARM_STATE_LOST | arm_left · arm_right |
| 17:10:15~17:13:14 | 관제 2차 | CLEAN_LINE_WAIT / DEFERRED / SKIPPED | 줄 12 · 13, "P-3 is held by pode3"(5절) |
| 17:13:36 | 관제 2차 | CLEAN_LAP_DONE / CLEAN_LAPS_END | 291.9 s, 12/14줄, P-1 |
| 17:32:03.9 | 관제 2차 | arm_ship 첫 상태 | `TAKE_WAITING`(Phony 붙음) |
| 17:32:34 | 관제 2차 | ARM_STATE_BACK | arm_left · arm_right IDLE (Phody) |
| 17:36:19 | 관제 2차 | COMM_LOST | pode2(전원 끔) |
| 17:40:44.2 | PC bag | central RUNNING | CONNECTING → SYNCING → RUNNING, `/system/mode` NORMAL, `/central/orders` RUN 빈 보드 |
| 17:41 | pode3 bringup(현장 확인) | bt_navigator inactive | "Error loading XML file … navigate_to_pose_w_replanning_and…" → "Failed to bring up all requested nodes. Aborting bringup" |
| 17:45:46 | 관제 4차 | ROBOT_NOT_REPORTING | pode3(17:45:13 다시 띄우는 중) → 17:46:20 IDLE |
| 17:48:00 | 관제 4차 | ORDER_SENT | pode3-1, 주문 O-20261204-0002-1 |
| 17:48:22 | 관제 4차 | DOCKED / ORDER_BOUND | WORK x 1.4, y -1.9 cm |
| 17:50:59 | 관제 4차 | DOCKED | OUTBOUND x 3.9, y 0.6 cm |
| 17:50:59~17:51:04 | 관제 4차 | SWAP_RETRY ×2 → SWAP_FAILED | arm_ship REJECTED → HELD ARM_FAULT |
| 17:52:28~17:52:32 | 관제 4차 | force_partial → SWAP_RETRY ×2 → SWAP_FAILED | arm_ship REJECTED |
| 17:55:02.9 | 관제 4차 | ARM_STATE_LOST | arm_left · arm_right(Phody 꺼짐) |

## 4. 문제 구분

### (가) 관제 · 로봇 쪽 문제

| # | 문제 | 사실 | 원인 | 다음 할 일(제안) |
|---|---|---|---|---|
| 1 | 꺼진 로봇이 peer 장애물로 남음 | 2차 로봇은 `PEER_ROBOTS=pode1,pode2,pode3`로 떴다. pode2를 끈 뒤 pode1 · pode3의 `/pode1|3/peer_obstacles`에 pode2의 마지막 자리(P-1)가 계속 남았다(토픽 직접 확인). 반면 3차 관제(2대)는 P-1을 빈 주차 칸으로 본다 | `pode/pode_peer_obstacles/pode_peer_obstacles/node.py`는 받은 자리를 `self.poses`에 넣고(88행) 나이 제한 없이 계속 낸다(120행) | 사용자 선택으로 두 대를 `PEER_ROBOTS=pode1,pode3`로 다시 띄웠다. 코드는 마지막 상태 시각을 같이 두고 몇 초 넘게 소식이 없는 로봇은 빼는 것을 제안 |
| 2 | 로봇 다시 띄우기 한 번 거부 | pode1 재시작이 "already running"으로 한 번 거부됐다(현장 확인). `joint_state_publisher`가 `stop.sh` 뒤 20 s 넘게 남았다. 오늘 멈출 때마다 같은 일이 있었다 | `stop.sh`가 `joint_state_publisher`가 끝나기를 기다리지 않는다 | `stop.sh`에서 그 프로세스가 끝날 때까지 기다리거나 남으면 끝내기 |
| 3 | pode3 bt_navigator 못 뜸 | 17:41 bringup에서 bt_navigator가 inactive, "Error loading XML file … navigate_to_pose_w_replanning_and…" → "Failed to bring up all requested nodes. Aborting bringup". load average 7.5, throttled 0x0(현장 확인). 17:45:13 pode3만 다시 띄워 17:46:20 IDLE | 아직 모름. 같은 파일로 다시 띄우니 됐다. [추측] 부하가 높을 때 BT XML 읽기가 늦거나 실패 | 로봇 bag과 launch 기록에서 그때 파일 읽기 오류 전후를 본다. 되풀이되면 bringup 재시도 넣기 |
| 4 | 배터리가 바닥인 로봇에 배차 | pode3 배터리(관제 보고값) 17:08 31.9 % → 17:31 16.8 % → 17:45:50 4.4 % → 17:48:00 배차 때 5.9 % → 17:51 1.9 % → 17:55 0.7 %. 17:43 전압 6.87 V(현장 확인). 17:56부터 17.8 %, 끝 24.5 %로 올라감 | 관제 `battery_low_pct 0`(꺼짐)이라 배터리를 보지 않고 배차했다 | 실물 판에서는 `battery_low_pct`를 켠다(값은 사용자가 정함). 판 전 배터리 확인을 점검표에 넣기 |
| 5 | 1차 WAIT_LOCALIZING 오감 | 15:30:18~15:31:17 pode1이 P-1에 선 채 LOCALIZING(자리 (0, 0))과 IDLE을 8번 오감. 관제는 그동안 새 goal을 주지 않았다(`PARKED`). 그 뒤 판 끝까지 다시 없음 | 아직 모름. 로봇이 자리를 잃었다고 보고한 것이다(관제 판단은 정상) | pode1 로봇 bag(`bags/it_1204`)에서 그 1분의 `amcl_pose` · `/pode1/state`를 본다 |
| 6 | 청소가 P-3 대기 로봇 때문에 두 줄 포기 | 5절 | 5절 | 5절의 개선 후보 |

### (나) 다른 파트 문제 (사실만, 짐작은 [추측])

| 파트 | 사실 |
|---|---|
| Phony(arm_ship) | 1차에는 붙지 않았다(1차 관제 기록에 arm_ship 상태 없음). 17:32:03.9에 처음 붙었다(관제가 받은 첫 상태). 다른 팀원 PC에서 노드 `test_ros_pick_place_arm_ship`으로 떴고, 타입 해시가 우리 것과 같았다: ArmState `71f4df09…`, SwapBasket `58f35142…`, FillBasket `9376aba2…`(현장 확인). 4차 주문에서 바구니 교환을 6번 모두 `REJECTED`. 팀원 설명은 "찬 바구니가 아님". 상태는 그동안 `TAKE_WAITING` 그대로 |
| Phony 거절 까닭 | Phody는 mentos 1 · choco_bar 1을 담았다고 확정 보고했다(placed_confirmed). [추측] 상품이 2개뿐이라 Phony의 찬 바구니 인식 기준에 못 미쳤다. [추측] O 도킹 x 3.9 cm로 바구니가 Phony 카메라 영역에서 어긋났다 |
| Phody(arm_left · arm_right) | 1차 15:36:21 붙음. 16:37 붙음, 16:59 꺼짐(현장 확인). 17:32:34 다시 붙음. 4차 담기는 정상(137.5 s, 빠진 것 없음). 17:55:02.9 관제가 상태를 잃음(`ARM_STATE_LOST`, 3 s 통신 제한) |
| central · bridge · log_recorder | 1차 15:37:47 RUNNING. 16:21 셋 다 꺼짐(현장 확인). central · bridge는 17:40:44 다시 RUNNING(PC bag), RUN · NORMAL. log_recorder 17:41:57(현장 확인). 그래서 2 · 3차 관제는 주문 보드를 받지 못했다 |

## 5. 청소 로봇 한 바퀴 결과 (2차, pode2)

| 항목 | 값 |
|---|---|
| 시작 | 17:08:44 `CLEAN_LAP_START` lap 1, 14줄, 빈 틈 0 |
| 끝 | 17:13:36 `CLEAN_LAP_DONE` 291.9 s, 12/14줄, 미룸 8번, 포기 [12, 13], 덮은 비율 0.841, P-1 복귀 → `CLEAN_LAPS_END`(`clean_max_laps 1`) |
| 줄 0~11 | 17:08:46 ~ 17:10:15, 모두 성공 |
| 줄 12 · 13 | 17:10:15부터 번갈아 `CLEAN_LINE_WAIT` 20 s → `DEFERRED`, 각 3번. 4번째 기다림 뒤 포기: 줄 12 17:12:54, 줄 13 17:13:14. 사유는 모두 "P-3 is held by pode3" |
| 운반 로봇 | pode3이 판 내내 P-3 (0.64, 0.10)에 IDLE로 서 있었다(주문 없음) |

- 줄 12: (1.2875, 0.1375) → (0.6875, 0.1375). 서쪽 끝과 P-3 중심 거리 0.061 m.
- 줄 13: (0.6625, 0.2375) → (1.2625, 0.2375). 서쪽 끝과 P-3 중심 거리 0.139 m.
- 원인: 청소 다리는 경로에서 `clean_reach_m` 0.18 m 안의 지도 지점을 쥐려 하고, `clean_hold_check all`이라 남이 쥔 지점(P-3, pode3)이 하나라도 있으면 줄 전체가 막힌다. `clean_wait_max_s` 20 s 기다린 뒤 미루고, `clean_defer_limit` 3을 넘으면 그 바퀴에서 포기한다.

### 개선 항목: 운반 로봇이 P-3에서 기다릴 때

사용자 지적: 운반 로봇은 P-3에서 자주 기다린다. 그때마다 남쪽 통로 두 줄을 못 하는 것은 고칠 일이다. 아래는 후보만 적는다(코드는 바꾸지 않음).

1. 줄 자르기: 남이 선 주차 칸 가까이(몸 두 개 + 여유) 구간만 빼고 나머지는 청소한다.
2. 그 줄을 다음 바퀴로 넘기고, P-3이 비면 그때 청소한다.
3. 주차 칸 앞 바닥은 청소 영역에서 빼고 따로 "빈 칸 청소"로 처리한다.

## 6. 계획과 다르게 한 것

| 계획 | 한 것 |
|---|---|
| 팀 저장소 checkout을 바꿔 쓴다 | 작업 트리(`~/ros2camp/wt/it-1204*`)를 따로 만들어 썼다 |
| tmux | herdr 창을 썼다 |
| PC bag만 | 로봇 bag(pode1 · pode2 · pode3)을 더했다 |
| 관제 launch 기본 인자 | `record:=`를 더해 관제 입출력 기록(`fms_*.jsonl`)을 남겼다 |
| PC bag 전체 토픽 | `/rosout`은 뺐다 |
| pode3 기본 bringup | 사용자 말에 따라 기본 bringup을 멈추고 우리 실행 묶음으로 바꿨다 |
| pode2 `CLEANER=1` | 뺐다(로봇에 `pode_follow_wall`이 설치되어 있지 않음) |
| 2차 `real_dock_wait` 대상 | pode2도 넣었다(`DOCK_STUB=1`) |
| 2차 관제 = 1.5 브랜치 | 로컬 브랜치 `test/it-1204-sync`(1.5 `3d0e0db2` + 동기화 `769a83c5`), 파라미터 `run2/fleet_params_it2.yaml` |
| 3 · 4차 | 같은 빌드에 `robots:="pode1 pode3"` |
| 청소 로봇 함께 운영 | 17:36경 사용자가 청소를 뺐다 |
| 로봇 `PEER_ROBOTS=pode1,pode2,pode3` | 4차 전에 pode1 · pode3을 `PEER_ROBOTS=pode1,pode3`로 다시 띄웠다(4가-1) |

## 7. 기록 위치

PC(`~/real_runs/it_1204/`):

| 파일 | 내용 |
|---|---|
| `fleet_1.log` ~ `fleet_4.log` | 관제 launch 출력(이 폴더 `data/`에 복사) |
| `fms_1.jsonl` ~ `fms_4.jsonl` | 관제 코어 입출력 기록, 한 줄에 JSON 하나(0.3~5 MB, 올리지 않음) |
| `watch.log`(1차, 15:31~) · `watch2.log`(17:05~) | 감시 줄 `EVENT` · `STATE` · `POSE`(`data/`에 복사) |
| `pc_bag/`(1차, 15:30:27~15:57:26) · `pc_bag2/`(17:05:38~17:57:05) | PC bag(mcap, 올리지 않음). 녹화 출력 `pc_bag.log` · `pc_bag2.log`(`data/`에 복사). 전송 중 잃은 메시지 2 · 9개 |

로봇(올리지 않음):

| 로봇 | 위치 |
|---|---|
| pode1 · pode3 | `~/nav2fleet_real/bags/it_1204`(1차, 각 약 155 MB), `bags/it_1204b`(17:05~17:57, 각 약 277 MB) |
| pode2 | `~/nav2fleet_real/bags/it_1204b`. 17:36경 전원을 꺼서 bag이 깔끔하게 닫히지 않았다 |

관제 파라미터: `~/ros2camp/wt/it-1204-sync/run2/fleet_params_it2.yaml`(2차). 관제 launch 기록: `~/.ros/log/2026-12-04-15-29-26-…`, `-17-08-41-…`, `-17-37-38-…`, `-17-45-33-…`.
