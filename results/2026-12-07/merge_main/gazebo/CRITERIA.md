# 12-07 main 병합 1단계: Gazebo 1판 판정 기준 (판 전)

작업 브랜치 `merge/main-2026-12-07`. 이 문서는 판을 돌리기 전에 커밋한다. 결과를 본 뒤 고치지 않는다(사용자 지시 12-07 13:03, 3절).
판 코드는 1단계 병합이 모두 끝난 커밋(loc_trust 기본 켬까지)이며, 판 기록 README에 그 커밋과 빌드 폴더를 적는다.

## 1. 판 조건

- v7 3대 cold start: Gazebo · 로봇 · 관제를 새로 띄운다. 로봇은 `gz_v7` 시작 자리(pode1 P-3, pode2 P-2, pode3 P-1)에 놓이고, AMCL 시작 자세도 그 자리다(어긋남 없음).
- 평소 기본 주문 시나리오 `gz_v7`(3대, 주문 8건). 도킹은 `sim_dock_stub:=true`(기본 `false`는 `pode_dock`이 없어 도크에서 늘 실패하므로, 주문 끝을 보려면 대역이 필요하다. README "도킹" 절).
- 새 기본값 그대로: `fsm_loc_trust` · `fsm_loc_trust_recover`를 주지 않는다(pode_fsm 기본 = 켬), 관제 파라미터는 기본 `fleet_params.yaml`(`eta_from_plan` 켬, `queue_spot_wait` 끔), bt 시작 순서는 새 기본.
- 명령: `ros2 launch fleet_gz_sim gz.launch.py layout:=v7 scenario:=gz_v7 sim_dock_stub:=true gui:=false rviz:=none result_dir:=<판 폴더>`.
- 환경: 학원 PC 한 대에서 Gazebo 한 판만(`~/ros2camp/.heavy_run.lock`). 실물 시험이 이 PC로 관제 · 측정 중이면 기다린다. ROS 도메인 84(실물 6과 다름), `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`. 판 앞에 그 도메인의 `ros2 topic list`에 실물 로봇 토픽이 없는지 보고, 보이면 멈춘다. GPU · 렌더링 설정(`nvidia-smi`, `GALLIUM_DRIVER` · `LIBGL_ALWAYS_SOFTWARE`)과 실시간 비를 기록에 적는다.

## 2. 합격 (모두 지켜야 한다)

1. 3대 모두 IDLE: `wait_ready`가 세 대 IDLE을 보고 관제를 띄운다(3분 IDLE 시간 초과로 launch가 끝나지 않는다).
2. 제자리 로봇의 `START_POSE_SUSPECT` 0줄(launch 로그 전체, 세 대 모두 제자리에 놓인 판이다).
3. `Error loading XML` 0줄(launch 로그 전체).
4. pode_fsm 죽음 0: launch 로그에 pode_fsm 프로세스가 판 끝(시나리오 끝 · INT) 전에 죽었다는 줄(`process has died` 등)이 없다.
5. 주문 모두 끝: `summary.json`이 시나리오 기대(`all_orders_finished` 참, `orders_shipped` 8, `orders_partial` 0, `orders_held` 0)를 만족한다.

## 3. 버리는 판

- 판 코드와 상관없는 환경 문제(실시간 비 평균 0.9 미만, 다른 프로세스가 같은 도메인에 보임, 메모리 부족으로 강제 종료)로 판정할 수 없으면 그 판은 버리고 한 번 다시 돈다. 같은 문제가 두 번이면 멈추고 기록한다.
- 버린 판도 기록 README에 이유와 함께 남긴다.

## 4. 적기만 하는 것

- `safety.json`(접촉 · 근접), 주문 완료 시각, 실시간 비, 판 시간.
