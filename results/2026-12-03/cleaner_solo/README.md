# 청소 로봇 실물 혼자 판 (pode2, 운반 로봇 없음, 2026-12-03)

- 브랜치 `exp/cleaner-real-solo-2026-12-03`(바탕 main `3fa33596`, H4 병합 전). main에 병합하지 않는다.
- 판은 두 개만 한다(사용자 12-03): 판 1 장애물 없음, 판 2 줄 위 상자. 판 3은 하지 않는다.
- 이 문서의 "판 전" 절은 판을 돌리기 전에 적었다. 결과는 "결과" 절에 더한다.

## 1. 판 전 준비

### 1.1 관제 코드에 더한 것

- `clean_max_laps`(기본 0 = 지금처럼 끝없이 돈다). 1이면 한 바퀴를 마친 뒤 집 P-1에 서고, 다음 바퀴를 시작하지 않는다. 그때 `CLEAN_LAPS_END`를 한 번 낸다.
- 까닭: 실물 관제는 `CLEAN_LAP_DONE` 뒤 다음 tick에 바로 둘째 바퀴를 시작한다. 시뮬의 `end_after_clean_laps`는 Gazebo 시나리오 모니터의 판 끝 조건일 뿐이고 실물 관제에는 쓰이지 않아 가져오지 않았다.
- 포기한 줄이 남은 바퀴는 집에 가지 않고 다음 바퀴를 바로 잇는 길이 있다(`_clean_carry_lap`). 처음 넣은 검사는 이 길을 거치지 않아, 상자가 계속 있는 판 2가 끝나지 않을 뻔했다. 이 길에도 같은 검사를 넣었다(`24d25b67`).
- 시험: `pc/fleet_core/test/test_zone_cleaning.py`(바퀴 수 4개, 포기한 줄 2개, 음수 거절 1개), `test_params_validate.py`(빠져도 되는 키, 기본 0).

### 1.2 로봇과 관제

| 항목 | 값 |
|---|---|
| 로봇 | pode2 = pinky_07d7, 192.168.0.201, 도메인 6, 디스커버리 서버 192.168.0.252:11811 |
| 로봇 코드 | 9개 패키지(186개 파일) md5가 `3fa33596` · `b74b9911`과 같다(정렬 목록 md5 `6540c599e0e2`). 실행 묶음 `~/nav2fleet_real`은 `b74b9911`판(`start.sh` · `make_params.py`만 `3fa33596`과 다르고, 차이는 RL 선택 옵션) |
| 배포 | 하지 않는다(로봇 코드가 판 브랜치와 같다) |
| 자동 업데이트 | `apt-daily.timer` · `apt-daily-upgrade.timer` 모두 disabled(12-03 11:55 확인) |
| 배터리 | 판 직전에 잰다 |
| PC 관제 | 판 브랜치 빌드 `~/gg_build/clean-solo`(fleet_interfaces, fleet_core, fleet_manager, iponic_bringup, fake_robots, pode_fsm) |
| 판 스위치 | 가짜 central 대신 `scripts/board.py`가 주문 없는 `/central/orders`를 1 Hz로 낸다. STOP으로 시작하고, 키 `r` = RUN, `s` = STOP |

### 1.3 청소 영역과 줄

- 지도 v7, 청소 영역 셋(서쪽 넓은 곳, 가운데 통로, 남쪽 통로), 줄 14개, 줄 길이 합 6.9 m. 가장자리 한 바퀴는 끔(`clean_edge_every: 0`).
- 집: P-1 (0.12, 0.10), 북쪽을 본다(yaw 1.5708).
- 줄 좌표와 순서: `lines_and_box.txt`. 서쪽 넓은 곳 줄 0~4(가로, x 0.14~0.61), 가운데 통로 줄 5~8(y 0.638, 0.537), 남쪽 통로 줄 9~13(y 0.138~0.288).
- 헤드리스 예상(장애물 없음, seed 1~3): 한 바퀴 98~134 s, 14/14줄, 덮은 비율 0.986, P-1 복귀.

### 1.4 판 2 상자 후보 (헤드리스, 지름 10 cm, seed 1~3)

| 후보 | 자리 (x, y) m | 끝난 줄 | 포기한 줄 | 우회 시작 / 실패 | 시간 |
|---|---|---|---|---|---|
| A 줄 2 가운데 | (0.375, 0.488) | 10~11/14 | 1~4 가운데 3~4줄 | 2 / 12~16 | 182~210 s |
| B 줄 3 가운데 | (0.388, 0.588) | 11/14 | 2, 3, 4 | 5 / 12 | 197~237 s |
| C 줄 6 가운데(가운데 통로) | (1.413, 0.638) | 12/14 | 6, 7 | 0 / 8 | 128~161 s |

- 9판 모두 위반 0, 끝에 P-1에 서서 `CLEAN_LAPS_END`.
- 헤드리스의 우회는 실물 Nav2 계획기와 다르다. 위 숫자는 상자가 어느 줄을 막는지 보는 데만 쓴다.

### 1.5 고정 경로 충돌 검사

- 실행 묶음은 기본으로 `FollowPath` · `FollowPathThrough` · `FollowPathReverse`의 RPP `use_collision_detection`을 끈다(`start.sh` 머리말, "시뮬과 같다"). 청소 줄은 `FollowPath`로 달린다.
- 끈 채로 판 2를 하면 줄 위 상자 앞에서 로봇을 세울 곳이 없다(`pode_fsm` 장애물 감시는 서 있거나 기다리거나 막혔을 때만 본다).
- 그래서 판 2에는 `FIXED_LINE_CHECK=1`(검사 켬)이 필요하다. 기준을 조이는 쪽이다.

## 2. 명령

로봇(ssh `pinky@192.168.0.201`, 폴더 `~/nav2fleet_real`):

```bash
FIXED_LINE_CHECK=1 ./start.sh pode2 0.12 0.10 1.5708   # P-1에 손으로 놓은 뒤. 기록 logs/launch_*.log
./bag_record.sh start pode2 1203_clean_r1               # 판마다 이름을 바꾼다(r2)
./bag_record.sh stop                                     # 판 끝
./stop.sh                                                # 모든 판 끝
```

PC(저장소 `~/ros2camp/wt/clean-solo`, 터미널 셋):

```bash
bash results/2026-12-03/cleaner_solo/scripts/board.sh                  # 1: 판 스위치(STOP으로 시작)
TAG=1203_clean_r1 bash results/2026-12-03/cleaner_solo/scripts/fleet.sh  # 2: 관제(판마다 TAG를 바꿈)
SUPER=1 source tools/real_pode/pc_env.sh; ros2 topic echo /pode2/battery/percent --once   # 3: 배터리
```

- 판 1: 관제가 pode2 상태를 받으면 터미널 1에 `r`. 첫 줄(서쪽 넓은 곳 남쪽 가로줄, 동쪽으로)을 달리기 시작하면 `s` → 바퀴가 멈추는지 본다(STOP 시험) → `r`로 이어 간다. 집에 서서 `CLEAN_LAPS_END`가 나오면 끝.
- 판 2: 터미널 1에 `s`(새 관제가 바로 출발하지 않게) → 관제를 Ctrl+C로 내리고 다시 띄운다(TAG r2). 로봇은 P-1에 그대로 둔다. 상자를 놓고 `r`.
- 기록: 로봇 bag(scan, odom, cmd_vel, amcl_pose, particle_cloud, plan, plan_kept, tf, tf_static, state), 관제 기록 `runs/fleet_<TAG>.jsonl`(사건 포함), 판 스위치 기록 `runs/board.log`.

## 3. 결과

(판 뒤에 적는다: 끝난 줄/전체, 포기한 줄, 시간, BLOCKED · 우회 · CLEAN_STUCK 수, 집 복귀, 접촉(사용자 눈), 이상한 점)
