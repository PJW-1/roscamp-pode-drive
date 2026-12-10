# 2단계 12-07 저녁 재판정: Gazebo 1판 계획 · 판정 기준 (판 전)

브랜치 `a1207/s2-remerge`(= `origin/merge/main-2026-12-07-1.5` `92741db4`에 새 main `ab591b4f`를 합친 `ebf7ca27`).
기준은 지난번 2단계 판 `results/2026-12-07/merge_main_15/gazebo/CRITERIA.md`(`1443de8b`)와 같다. 바뀐 것은 환경(도메인 · 빌드 · 차례)뿐이다. 판 전에 커밋하고 결과를 본 뒤 바꾸지 않는다.

## 1. 판 조건

- 명령(같음): `ros2 launch fleet_gz_sim gz.launch.py layout:=v7 scenario:=gz_v7 sim_dock_stub:=true gui:=false rviz:=none result_dir:=<판 폴더>`. `fake_bridge` · `fsm_loc_trust`를 주지 않는다(가짜 브리지 대역 켬, pode_fsm 시작 자리 확인 기본 켬), 관제는 기본 `fleet_params.yaml`.
- 환경: 학원 PC, 도메인 71, `source simenv.sh 71`(LOCALHOST 한정, 고유 `GZ_PARTITION`), 판 앞 `precheck.sh 71`(rc != 0이면 멈춤), `free -m`(available < 3000 MB면 기다림), `nvidia-smi` 이름 · 드라이버와 렌더링 환경 변수를 판 로그에 적음. Gazebo 차례 `gz_turn`이 `S2`일 때 `flock gz.lock` 안에서 돈다. 빌드 `/home/ane/ros2camp/academy_1207_pm/ws_s2remerge`. 원자료 `/home/ane/gz_runs/a1207pm/s2remerge/`.

## 2. 합격 (모두, 지난번과 같음)

1. 3대 모두 IDLE(`wait_ready`가 세 대 IDLE을 본다).
2. 제자리 로봇의 `START_POSE_SUSPECT` 0줄.
3. `Error loading XML` 0줄.
4. pode_fsm 죽음 0(판 끝 전에 pode_fsm이 죽었다는 줄 없음).
5. 주문 모두 끝: `summary.json`이 `all_orders_finished` 참, `orders_shipped` 8, `orders_partial` 0, `orders_held` 0.

## 3. 버리는 판 · 적기만

- 실시간 비(`fleet_check.json`) < 0.9면 무효로 적고 다시 돈다(무효 판은 같은 실패로 세지 않음). 다른 환경 문제(같은 도메인에 남의 프로세스, 메모리 부족 종료)로 판정할 수 없으면 한 번 다시, 같은 문제 두 번이면 멈춤.
- 적기만: `safety.json`(접촉 · 근접 · 최소 간격 · 최소 놓아 줌), 주문 완료 시각, 실시간 비, 판 시간, 가짜 브리지 대역 시작 줄.
- 판이 끝나면(결과와 상관없이) `echo G10R > gz_turn`.
