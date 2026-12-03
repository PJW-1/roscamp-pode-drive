# 실물 판 B: 운반 2 + 청소 1 (2026-12-03 저녁)

- 브랜치 `exp/real-transport-cleaner-2026-12-03`(바탕 main `ae89155d`). main에 병합하지 않는다.
- 체크리스트: `docs/checklist_real_transport_cleaner_2026-12-03.md`(브랜치 `exp/gz-run5-cause-2026-12-03` `3e9ed4ae`판, 5.1절 포함).
- 판은 판 B 하나다. 운반 pode1 · pode3, 청소 pode2(FollowWall 끔, 판 1과 같은 줄 청소).

## 1. 배포 (12-03 18:2x~)

| 로봇 | 주소 | 배포 전 코드 | 배포 뒤 | 빌드 | md5 |
|---|---|---|---|---|---|
| pode1 | 192.168.0.200 (`pinky_27a6`) | `3fa33596` | `ae89155d` | 9 패키지 6분 25초 통과 | 같음 |
| pode2 | 192.168.0.201 (`pinky_07d7`) | `b74b9911` | `ae89155d` | 10 패키지(남아 있던 `pode_rl_controller` 포함) 6분 46초 통과 | 같음 |
| pode3 | 192.168.0.202 (`pinky_06c5`) | 옛 키트(`SOURCE_COMMIT` 없음, `pode_plan_keep` · `pode_timing_shim` 없음) | `ae89155d` | 9 패키지 7분 48초 통과 | 같음 |

- 배포: `tools/real_pode/deploy.sh pinky@<주소>`(main 체크아웃 `ae89155d`, 작업 트리 깨끗), 로봇에서 `colcon build --parallel-workers 2`.
- md5: `scripts/md5_check.sh ae89155d <세 주소>`가 9개 패키지 소스(파일 목록까지)와 커밋에 든 실행 묶음 파일을 비교한다. 빌드 뒤 세 대 모두 패키지 190개 파일(정렬 목록 md5 `a10b094ebb78`), 실행 묶음 44개 파일이 같다. 설치본 `pode_fsm/node.py`가 소스와 같고 `MovePlan` 메시지가 설치돼 있다.
- 시계: 세 대 모두 NTP 동기(`timedatectl`), ssh로 잰 PC와의 차이는 ssh 지연을 포함해 +2.0~+2.1 s.
- pode3 자동 업데이트: `apt-daily.timer` · `apt-daily-upgrade.timer`를 껐다(pode1 · pode2와 같은 상태). 배포 전 pode3 배터리 7.57 V, 디스크 여유 9.0 GB, 필요한 Nav2 플러그인 모두 깔려 있음.
- 넣지 않은 것: 병합 전 브랜치(MPPI 지연 보상, 명령 유실 고침, FollowWall 후보, 양보 고침 후보 2).

## 2. 판 설정

| 항목 | 값 |
|---|---|
| 로봇 | 운반 pode1(P-1) · pode3(P-3), 청소 pode2(P-2). 모두 북쪽(yaw 1.5708). 청소 로봇의 집은 코드상 P-1이다(`coverage.HOME`) |
| 로봇 실행 | `DOCK_STUB=1 PEER_ROBOTS=pode1,pode2,pode3 ./start.sh <ns> <x> <y> 1.5708`, 고정 경로 충돌 검사 기본 꺼짐, keeper 켬, `move_plan_report` 켬(기본) |
| 관제 | `scripts/fleet.sh`: 가짜 central · 팔, `scenario:=real_three_orders`(주문 4건, 20 s부터 20 s 간격), `cleaners:=pode2`, `dock_wait_robots:="pode1 pode3"`, `record:=runs/fleet_<TAG>.jsonl` |
| 관제 파라미터 | 기본 파일에서 `clean_max_laps: 1`만 바꿈(한 바퀴 뒤 집에 섬, 판 1과 같음). `clean_edge_every 0`, `clean_band_from_plan true`(기본) |
| 로봇 기록 | bag(`bag_record.sh`: scan, odom, cmd_vel, amcl_pose, particle_cloud, plan, plan_kept, tf, tf_static, state), `cpu_log.py`(component_container · pode_fsm, 보드 온도) |
| 통신 | 도메인 6, PC 디스커버리 서버 192.168.0.252:11811 |

## 3. 결과

(판 뒤 채움)
