# 12-07 main 병합 1단계: Gazebo 1판 결과

**판정: 합격.** 기준은 판 전에 커밋한 `CRITERIA.md`(커밋 `384f0a6b`)이고, 결과를 본 뒤 바꾸지 않았다.

- 판 코드 `b5d94aff`(작업 브랜치 `merge/main-2026-12-07`, 1단계 코드 변경이 모두 들어간 커밋), 빌드 `~/gg_build/merge-1207`(전체 빌드 뒤 바뀐 5개 패키지를 그 커밋으로 다시 빌드).
- 학원 PC, 2026-12-07 14:15:23 ~ 14:19:38, 도메인 84 · `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, 판 앞 `ros2 topic list`는 `/parameter_events` · `/rosout`뿐(`run1/env.txt`). 이 PC에서 실물 시험(discovery server · RViz · 관제)은 돌지 않았다.
- GPU: NVIDIA GeForce RTX 2060, 드라이버 580.196.07, `GALLIUM_DRIVER` · `LIBGL_ALWAYS_SOFTWARE` 없음, 화면 없음(`gui:=false rviz:=none`). 실시간 비 0.951(`fleet_check.json`).
- 명령: `ros2 launch fleet_gz_sim gz.launch.py layout:=v7 scenario:=gz_v7 sim_dock_stub:=true gui:=false rviz:=none result_dir:=<run1>`. `fsm_loc_trust`는 주지 않았다(pode_fsm 기본 켬).

| 기준 | 결과 | 판정 |
|---|---|---|
| 3대 모두 IDLE | `wait_ready`: `all robots IDLE: ['pode1', 'pode2', 'pode3']` | 지킴 |
| 제자리 로봇의 `START_POSE_SUSPECT` 0 | 0줄. 세 대 모두 `start pose trusted`(pode1 0.96 · 85빔 P-3, pode3 1.00 · 51빔 P-1, pode2 0.99 · 69빔 P-2) | 지킴 |
| `Error loading XML` 0 | 0줄 | 지킴 |
| pode_fsm 죽음 0 | pode_fsm이 죽었다는 줄 없음 | 지킴 |
| 주문 모두 끝 | `summary.json`: `pass` 참, `all_orders_finished` 참, 출고 8/8, 부분 0, 보류 0, 취소 0, 224 s | 지킴 |

- 적기만 하는 것: 접촉 · 근접 0(`safety.json`, 최소 간격 0.211 m, 최소 놓아 줌 0.106 m), 정지 24번(움직이다 15번), keepout 최대 깊이 0.0019 m(EXPRESS, pode2).
- 판이 끝난 뒤(시나리오 PASS → launch가 SIGINT를 보냄) Nav2 컨테이너 셋이 끝나며 `process has died`(exit -6 · -9)를 찍었고, 그래서 launch 종료 코드는 1이다. 판 끝 뒤의 내림이라 판정과 상관없다.
- 첫 시도는 판 스크립트(`set -u`가 ROS `setup.bash`와 부딪힘)로 Gazebo가 뜨기 전에 멈췄다. 판 코드와 상관없어 "버리는 판"으로 세지 않았다.
