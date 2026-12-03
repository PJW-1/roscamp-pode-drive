# 청소 로봇 실물 혼자 판 (pode2, 운반 로봇 없음, 2026-12-03)

- 브랜치 `exp/cleaner-real-solo-2026-12-03`(바탕 main `3fa33596`, H4 병합 전). main에 병합하지 않는다.
- 판 1만 한다(사용자 12-03): 장애물 없이 한 바퀴, 집 복귀. 줄 위 장애물 대응은 아직 개발되지 않았다.
- 이 문서의 "판 전" 절은 판을 돌리기 전에 적었다. 결과는 "결과" 절에 더한다.

## 0. 지시와 다르게 한 것

| 계획(붙여 준 판 계획) | 한 것 | 까닭 |
|---|---|---|
| `end_after_clean_laps`를 가져온다 | 가져오지 않고 관제 파라미터 `clean_max_laps`를 새로 넣었다 | `end_after_clean_laps`는 Gazebo 시나리오 모니터의 판 끝 조건이라 실물 관제에 쓰이지 않는다. 실물 관제는 바퀴를 마치면 바로 다음 바퀴를 시작한다 |
| (계획에 없음) | `clean_wait_run_mode`를 넣었다 | 관제가 판 스위치의 STOP보다 로봇 보고를 먼저 받으면 첫 다리가 나간다(PC 미리 돌리기에서 확인) |
| 가짜 central로 관제를 띄운다(지난 실물 판들과 같음) | 가짜 central 없이 `use_fake:=false`, 판 스위치 `board.py`가 주문 없는 `/central/orders`를 낸다 | 가짜 central은 run_mode를 늘 RUN으로 내서 STOP 시험을 할 수 없다 |
| 판 전에 관제 STOP 시험 | 판 1의 첫 줄에서 STOP → 멈춤 확인 → RUN으로 이어 간다 | STOP 뒤 이어 가기는 줄 위에서 멈춘 경우로 시험되어 있다. 따로 판을 돌리면 로봇을 손으로 P-1에 다시 놓아야 한다 |
| 판 1 · 2 | 판 1만 | 사용자 결정(12-03): 줄 위 장애물 대응이 아직 개발되지 않았다 |
| bag에 fleet 사건 | 관제 기록 `runs/fleet_<TAG>.jsonl`(사건 포함)로 남긴다 | 사건은 로봇 bag 토픽이 아니라 관제 기록에 있다 |

## 1. 판 전 준비

### 1.1 관제 코드에 더한 것

- `clean_max_laps`(기본 0 = 지금처럼 끝없이 돈다). 1이면 한 바퀴를 마친 뒤 집 P-1에 서고, 다음 바퀴를 시작하지 않는다. 그때 `CLEAN_LAPS_END`를 한 번 낸다.
- 까닭: 실물 관제는 `CLEAN_LAP_DONE` 뒤 다음 tick에 바로 둘째 바퀴를 시작한다. 시뮬의 `end_after_clean_laps`는 Gazebo 시나리오 모니터의 판 끝 조건일 뿐이고 실물 관제에는 쓰이지 않아 가져오지 않았다.
- 포기한 줄이 남은 바퀴는 집에 가지 않고 다음 바퀴를 바로 잇는 길이 있다(`_clean_carry_lap`). 이 길에도 같은 검사를 넣었다(`24d25b67`).
- `clean_wait_run_mode`(기본 false). 관제는 첫 주문 보드를 받기 전에 RUN으로 본다. 미리 돌리기에서 판 스위치의 STOP보다 로봇 보고가 먼저 닿아 첫 다리가 0.2 s 나갔다가 거둬졌다. true면 첫 운영 상태를 받기 전에는 바퀴를 시작하지 않는다(`54c2e4ba`).
- 시험: `pc/fleet_core/test/test_zone_cleaning.py`(바퀴 수 4개, 포기한 줄 2개, 음수 거절 1개, 운영 상태 기다리기 3개), `test_params_validate.py`(빠져도 되는 키, 기본값).

### 1.2 로봇과 관제

| 항목 | 값 |
|---|---|
| 로봇 | pode2 = pinky_07d7, 192.168.0.201, 도메인 6, 디스커버리 서버 192.168.0.252:11811 |
| 로봇 코드 | 9개 패키지(186개 파일) md5가 `3fa33596` · `b74b9911`과 같다(정렬 목록 md5 `6540c599e0e2`). 실행 묶음 `~/nav2fleet_real`은 `b74b9911`판(`start.sh` · `make_params.py`만 `3fa33596`과 다르고, 차이는 RL 선택 옵션) |
| 배포 | 하지 않는다(로봇 코드가 판 브랜치와 같다) |
| 자동 업데이트 | `apt-daily.timer` · `apt-daily-upgrade.timer` 모두 disabled(12-03 11:55 확인) |
| 배터리 | 판 직전에 잰다 |
| PC 관제 | 판 브랜치 빌드 `~/gg_build/clean-solo`(fleet_interfaces, fleet_core, fleet_manager, iponic_bringup, fake_robots, pode_fsm) |
| 판 스위치 | 가짜 central 대신 `scripts/board.py`가 주문 없는 `/central/orders`를 1 Hz로 낸다. STOP으로 시작하고, 키 `r` = RUN, `s` = STOP. `fleet.sh`는 발행자가 하나이고 STOP일 때만 관제를 띄운다 |
| 관제 파라미터 | 기본 파일에서 두 줄만 바꾼다: `clean_max_laps: 1`, `clean_wait_run_mode: true`(`runs/fleet_params_<TAG>.yaml`) |

### 1.3 청소 영역과 줄

- 지도 v7, 청소 영역 셋(서쪽 넓은 곳, 가운데 통로, 남쪽 통로), 줄 14개, 줄 길이 합 6.9 m. 가장자리 한 바퀴는 끔(`clean_edge_every: 0`).
- 집: P-1 (0.12, 0.10), 북쪽을 본다(yaw 1.5708).
- 줄 좌표와 순서: `lines_and_box.txt`. 서쪽 넓은 곳 줄 0~4(가로, x 0.14~0.61), 가운데 통로 줄 5~8(y 0.638, 0.537), 남쪽 통로 줄 9~13(y 0.138~0.288).
- 헤드리스 예상(장애물 없음, seed 1~3): 한 바퀴 98~134 s, 14/14줄, 덮은 비율 0.986, P-1 복귀.

### 1.4 고정 경로 충돌 검사

- 실행 묶음의 기본값(끔)을 그대로 쓴다. `FollowPath` · `FollowPathThrough` · `FollowPathReverse`의 RPP `use_collision_detection`을 끄며, 시뮬과 같다. 청소 줄은 `FollowPath`로 달린다.
- 판 중 멈춤은 판 스위치 STOP(관제가 goal을 거둠)과 사용자의 눈으로 맡는다.

### 1.5 PC만 미리 돌리기 (`dryrun/`, 격리 도메인 63, 가짜 pode2)

| 빌드 | 판 스위치 | 결과 |
|---|---|---|
| `clean_wait_run_mode` 전(`old_build_run/`) | STOP → RUN → 판 중 STOP → RUN | 로봇 보고가 STOP보다 먼저 닿아 첫 다리가 나갔고 0.2 s 뒤 거둬짐. 판 중 STOP은 받은 tick에 거둠. 14/14줄, 112.4 s, P-1, `CLEAN_LAPS_END` |
| `54c2e4ba` | 같음 | RUN 전 출발 없음(이 판은 STOP이 로봇 보고보다 먼저 닿아, 기다리기는 단위 시험으로만 확인). 판 중 STOP을 1 ms 만에 거둠. 14/14줄, 96.0 s, P-1, `CLEAN_LAPS_END` |

- 처음 두 번은 앞 판의 판 스위치가 RUN인 채 남아 STOP과 RUN이 섞였다(입력용 `sleep`이 FIFO를 붙잡음). 그래서 `fleet.sh`에 발행자 하나 + STOP 관문을 넣었다.

## 2. 명령

로봇(ssh `pinky@192.168.0.201`, 폴더 `~/nav2fleet_real`):

```bash
./start.sh pode2 0.12 0.10 1.5708                      # P-1에 손으로 놓은 뒤. 기록 logs/launch_*.log
./bag_record.sh start pode2 1203_clean_r1
./bag_record.sh stop                                     # 판 끝
./stop.sh                                                # 판 끝
```

PC(저장소 `~/ros2camp/wt/clean-solo`, 터미널 셋):

```bash
bash results/2026-12-03/cleaner_solo/scripts/board.sh                  # 1: 판 스위치(STOP으로 시작)
TAG=1203_clean_r1 bash results/2026-12-03/cleaner_solo/scripts/fleet.sh  # 2: 관제
SUPER=1 source tools/real_pode/pc_env.sh; ros2 topic echo /pode2/battery/percent --once   # 3: 배터리
```

- 판 1: 관제가 pode2 상태를 받으면 터미널 1에 `r`. 첫 줄(서쪽 넓은 곳 남쪽 가로줄, 동쪽으로)을 달리기 시작하면 `s` → 바퀴가 멈추는지 본다(STOP 시험) → `r`로 이어 간다. 집에 서서 `CLEAN_LAPS_END`가 나오면 끝.
- 기록: 로봇 bag(scan, odom, cmd_vel, amcl_pose, particle_cloud, plan, plan_kept, tf, tf_static, state), 관제 기록 `runs/fleet_<TAG>.jsonl`(사건 포함), 판 스위치 기록 `runs/board.log`.

## 3. 결과

(판 뒤에 적는다: 끝난 줄/전체, 포기한 줄, 시간, BLOCKED · 우회 · CLEAN_STUCK 수, 집 복귀, 접촉(사용자 눈), 이상한 점. 정리: `python3 results/2026-12-03/cleaner_solo/summarize.py results/2026-12-03/cleaner_solo/runs/fleet_1203_clean_r1.jsonl`)
