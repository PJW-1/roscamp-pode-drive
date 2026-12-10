# 12-07 main 병합 2단계(팀 dev 1.5): Gazebo 1판 결과

**판정: 합격.** 기준은 판 전에 커밋한 `CRITERIA.md`(커밋 `1443de8b`)이고, 결과를 본 뒤 바꾸지 않았다.

- 판 코드 `20e5712d`(작업 브랜치 `merge/main-2026-12-07-1.5`), 빌드 `~/gg_build/merge-1207-15`(`8dd37bec`에서 전체 빌드, `20e5712d`에서 fleet_core만 다시 빌드. 그 사이 커밋은 문서뿐).
- 학원 PC, 2026-12-07 14:55:59 ~ 14:59:56, 도메인 84 · `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, 판 앞 `ros2 topic list`는 `/parameter_events` · `/rosout`뿐(`run1/env.txt`). 이 PC에서 실물 시험(discovery server · RViz · 관제)은 돌지 않았다.
- GPU: NVIDIA GeForce RTX 2060, 드라이버 580.196.07, `GALLIUM_DRIVER` · `LIBGL_ALWAYS_SOFTWARE` 없음, 화면 없음. 실시간 비 0.985(`fleet_check.json`). 같은 때 nice 19 시험 한 줄(pode_fsm → pode_nav_config)이 함께 돌았다.
- 명령: `ros2 launch fleet_gz_sim gz.launch.py layout:=v7 scenario:=gz_v7 sim_dock_stub:=true gui:=false rviz:=none result_dir:=<run1>`. `fake_bridge`를 주지 않아 가짜 브리지 대역이 떴다(`fake_bridge_node-24` 시작 줄). `fsm_loc_trust`도 주지 않았다(pode_fsm 기본 켬).

| 기준 | 결과 | 판정 |
|---|---|---|
| 3대 모두 IDLE | `wait_ready`: `all robots IDLE: ['pode1', 'pode2', 'pode3']` | 지킴 |
| 제자리 로봇의 `START_POSE_SUSPECT` 0 | 0줄. 세 대 모두 `start pose trusted`(pode1 0.96 · 85빔 P-3, pode2 0.99 · 69빔 P-2, pode3 1.00 · 51빔 P-1) | 지킴 |
| `Error loading XML` 0 | 0줄 | 지킴 |
| pode_fsm 죽음 0 | 세 pode_fsm 모두 판 끝 SIGINT 뒤 `finished cleanly` | 지킴 |
| 주문 모두 끝 | `summary.json`: `pass` 참, 출고 8/8, 부분 0, 보류 0, 취소 0, 220 s | 지킴 |

- 적기만 하는 것: 접촉 · 근접 0(`safety.json`, 최소 간격 0.218 m, 최소 놓아 줌 0.105 m), 정지 22번(움직이다 15번), keepout 깊이 0.
- 가짜 브리지 대역은 받은 보고를 로그에 찍지 않아 수를 세지 못했다. 팀 보고 대기열은 ReportTrip이 받아들여져야 끝 보고를 central에 보내므로, 출고 8건이 central에 셈해진 것으로 대역이 보고를 받았다고 본다.
- 판이 끝난 뒤(시나리오 PASS → launch가 SIGINT를 보냄) Nav2 컨테이너 셋이 `process has died`(exit -6)를 찍어 launch 종료 코드는 1이다. 1단계와 같은 판 끝 내림이라 판정과 상관없다.
