# 12-07 main 병합 2단계(팀 dev 1.5): Gazebo 1판 판정 기준 (판 전)

작업 브랜치 `merge/main-2026-12-07-1.5`. 이 문서는 판을 돌리기 전에 커밋하고, 결과를 본 뒤 고치지 않는다(사용자 지시 12-07 13:03, 4절).
1단계 기준(`results/2026-12-07/merge_main/gazebo/CRITERIA.md`)과 같고, 가짜 브리지 대역을 켠 것만 다르다.

## 1. 판 조건

- v7 3대 cold start, 평소 기본 주문 시나리오 `gz_v7`(3대, 주문 8건), `sim_dock_stub:=true`.
- 가짜 브리지 대역 켬: `fake_bridge`를 주지 않는다(`gz.launch.py` 기본 `true`). 팀 보고 대기열은 브리지 없이 끝 보고를 central에 넘기지 않으므로, 이 대역이 Hello · ReportTrip을 받아야 주문이 끝난다.
- 새 기본값 그대로(1단계와 같음): `fsm_loc_trust`를 주지 않고, 관제는 기본 `fleet_params.yaml`.
- 명령: `ros2 launch fleet_gz_sim gz.launch.py layout:=v7 scenario:=gz_v7 sim_dock_stub:=true gui:=false rviz:=none result_dir:=<판 폴더>`.
- 환경: 1단계와 같다(학원 PC, Gazebo 한 판, 실물 시험이 이 PC를 쓰면 기다림, 도메인 84 · `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, 판 앞 `ros2 topic list` 확인, GPU · 실시간 비 기록). 빌드는 `~/gg_build/merge-1207-15`.

## 2. 합격 (모두 지켜야 한다)

1. 3대 모두 IDLE(`wait_ready`가 세 대 IDLE을 본다).
2. 제자리 로봇의 `START_POSE_SUSPECT` 0줄.
3. `Error loading XML` 0줄.
4. pode_fsm 죽음 0(판 끝 전에 pode_fsm이 죽었다는 줄 없음).
5. 주문 모두 끝: `summary.json`이 `all_orders_finished` 참, `orders_shipped` 8, `orders_partial` 0, `orders_held` 0.

## 3. 버리는 판 · 적기만 하는 것

- 1단계 기준 3 · 4절과 같다(환경 문제로 판정할 수 없으면 한 번 다시, 같은 문제 두 번이면 멈춤).
- 더 적는 것: 가짜 브리지 대역이 뜬 줄과 받은 보고 수(로그에서 셀 수 있으면).
