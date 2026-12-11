# RPP ETA 프로필 값 다시 재기: 판 전 기준 (2026-12-11)

브랜치 `feat/eta-rpp-values-2026-12-11`. 바탕은 ETA 프로필 코드(`feat/eta-calib-rpp-2026-12-11` 끝 `0c89c6115`)에
좁은 틈 costmap 브랜치(`origin/feat/narrow-gap-costmap-2026-12-11` 끝 `044f5cace`)를 병합한 것(병합 커밋 `e987dd648`)이다.
이 문서는 Gazebo 판을 돌리기 전에 커밋한다. 판 뒤에 기준을 바꾸면 바꾼 까닭을 이 문서 끝에 따로 적고, 원래 기준의 판정도 함께 낸다.

재는 것: `docs/eta_profile.md`의 rpp 프로필 세 값 `nav_eta_speed_ratio`(1.0), `nav_turn_rps`(1.0), `nav_goal_tolerance_m`(0.05).
프로필 코드는 바꾸지 않는다. 결과가 "바꿈"이어도 yaml 값은 사용자 결정 뒤에 넣는다.

## 1. 장면

- H4 장면: `gz.launch.py layout:=v7 scenario:=gz_v7 sim_dock_stub:=true cleaners:=pode3 cleaner_follow_wall:=false gui:=false rviz:=none fleet_record:=true`.
  운반 pode1 · pode2가 출고 8건을 나르고 청소 pode3가 돈다. 관제 파라미터는 설치본 기본 파일(rpp 프로필, `eta_from_plan` 켬, `clean_band_from_plan` 켬).
- 고른 까닭
  - 12-02 ETA Gazebo 측정(`docs/report_2026-12-02_eta_from_plan.md`, `results/2026-12-02/eta_from_plan/gz_run.log`)이 쓴 판이 이 장면(cleaner_h4 9판)이다.
  - 12-11 좁은 틈 costmap 회귀의 H4 판(`results/2026-12-11/narrow_gap_costmap/scripts/h4/run_h4.sh`)과 같은 장면이라, 이 브랜치의 costmap 위에서 그대로 돈다.
  - 시연 조건(운반 2 + 청소 1)과 같다. 운반 3대 v7(청소 없음)은 시연과 다르고 이 PC에서 지금 도는 실행기가 없다.
- 판을 끝내는 방법, 메모리 멈춤, 무효 판 검사는 `run_h4.sh`(044f5cace)와 같다. bag은 ETA 분석과 참 자세 확인에 필요한 토픽만 남겼다(아래 5절).

## 2. 판 수

- 3판(`run_eta.sh 3`).
- 근거: 남의 판으로 한 마른 돌리기(`dry_run_ngc1211_h4/`)에서 판마다 nav_goal 조각 12개, 3판에 36개, 끝 회전 재기에 쓸 조각 7개가 나왔다.
  12-02 측정은 켬 6판이지만 그것은 남은 거리 표를 위한 것이었다.
- 늘리기(판 전에 정함): 3판 결과에서 아래 가운데 하나면 `run_eta.sh 6`으로 3판을 더 돌리고 6판으로 다시 판정한다. 한 번만 늘린다.
  1. 깨끗한 nav_goal 조각(3절)이 30개 아래
  2. 끝 회전 재기 조각이 5개 아래(이때 3판 판정에서 `nav_turn_rps`는 "재지 못함, 지금 값 유지"다)
  3. 판정이 "바꿈"이고 판 하나 빼고 맞추기(4절)에서 나아진 판이 꼭 2 / 3

## 3. 세 값을 내는 방법 (`eta_rpp.py`)

공통
- 판마다 `tools/replay.py`로 fleet_record를 재생해 기록과 같은지 먼저 본다. 다르면 그 판은 분석에서 뺀다(무효 판과 같이 다룬다).
- 다시 재생하며 0.5 s마다 운반 로봇의 지금 nav_goal 조각을 읽는다(12-02 `gz_eta.py`와 같은 방법). 같은 순간에 프로필 세 값만 바꾼 params로도 계산한다.
  계산은 상태를 바꾸지 않으므로 판단은 기록과 같다.
- 조각 끝 = 그 조각의 `SEGMENT_DONE` 사건 시각. 자세 = fleet_record의 `on_robot_state`(받은 자세, 12-02 Gazebo에서 참 자세와 가운데 값 0.02 m 차이).
- 속도 · 각속도는 앞뒤 1 s 폭 차분이다(`segments.py`, 12-05 eta-speed-model과 같음).
- 조각의 끝: 그 조각 다음 edge가 nav_goal · 고정 경로면 넘어감(PASS), 아니면(후진 · route 끝) 서서 돎(STOP). 관제 `nav_end_s(PASS)`와 같은 규칙이다.
- 깨끗한 조각: 조각에서 처음 앞으로 움직인(속도 0.01 m/s 이상) 뒤부터 끝까지, 속도 0.01 m/s 아래 · 각속도 0.10 rad/s 아래로 이어 서 있던 시간(첫 서 있음 표본부터 마지막 서 있음 표본까지)이 2.0 s 아래인 조각.
  구역 · 도크 기다림이 섞인 조각을 빼려는 것이다(관제 ETA는 기다림을 세지 않는다). 출발 지연 · 출발 회전은 기다림으로 치지 않는다.

`nav_eta_speed_ratio`
- 조각마다: ETA 거리 = 첫 표본의 leg_left 거리(보고 경로 `move_plan`, 없으면 곧은 선) − 넘어감이면 `nav_pass_m`(0.12).
  움직인 시간 = 첫 표본부터 조각 끝까지 − 끝 회전 시간(STOP만).
- 값 = 깨끗한 조각 모두의 ETA 거리 합 / (`nav_speed_mps` × 움직인 시간 합). 움직인 시간이 0으로 잡힌 조각도 거리 합에 든다. 퍼짐: 판마다 같은 식의 값, 조각을 다시 뽑은 bootstrap 95 % 구간(2000번, seed 1211).
- 참고(판정에 안 씀): 받은 자세로 달린 거리 / 움직인 시간 / `nav_speed_mps`(`docs/eta_profile.md`의 "평균 속도" 글 뜻 그대로).

`nav_turn_rps`
- 끝 회전 시작 = 조각 끝 전 마지막으로 속도 0.03 m/s 이상이던 표본. 끝 회전 시간 = 조각 끝 − 그 시각, 각도 = 그 사이 yaw 변화 절댓값 합.
- 재기에 쓰는 조각: 깨끗하고 STOP이며 끝 회전 각이 0.30 rad 이상.
- 값 = 각도 합 / 시간 합. 퍼짐: 판마다 값, bootstrap 95 % 구간. 이 시간에는 각가속 · goal checker 판정 · 결과 보고 지연이 들어 있다. ETA가 알아야 하는 시간이 그 합이다.
- 출발점: avoidance.yaml `follow_path_goal.rotate_to_heading_angular_vel` 1.0.

`nav_goal_tolerance_m`
- 값 = Nav2 goal BT가 쓰는 goal checker(`general_goal_checker`, BT xml의 `goal_checker_id`)의 `xy_goal_tolerance`. 이 트리 `nav2_params.yaml` 값을 읽는다(지금 0.05).
- 참고(판정에 안 씀): 끝 회전을 시작한 자리에서 조각이 끝난 순간 자리까지 거리의 가운데 값.

## 4. 바꿈 / 유지 판정

값마다 바꿈 후보가 되는 조건(하나라도 아니면 그 값은 지금 값 유지):
- `nav_eta_speed_ratio`: |잰 값 − 1.0| > 0.03, 그리고 판마다 값이 모두 1.0의 같은 쪽. 제안 = 0.01 단위로 반올림, 1.0을 넘으면 1.0(코드가 (0, 1]만 받는다).
- `nav_turn_rps`: 재기 조각 5개 이상, 그리고 |잰 값 − 1.0| / 1.0 > 10 %. 제안 = 0.05 단위로 반올림.
- `nav_goal_tolerance_m`: yaml 값이 0.05와 다를 때만, 제안 = yaml 값.

후보가 하나라도 있으면 세 값을 함께 제안 프로필로 놓고, 다음 둘을 모두 채워야 "바꿈"이다.
1. 판단 ETA(5절)의 깨끗한 조각 MAE가 제안 프로필에서 지금 프로필보다 5 % 이상 작다.
2. 판 하나 빼고 맞추기: 판 하나를 빼고 나머지 판으로 같은 규칙의 제안을 낸 뒤, 뺀 판의 깨끗한 조각 MAE를 지금 프로필과 견준다. 나아진 판이 절반을 넘는다(3판이면 2판 이상, 6판이면 4판 이상).

- 후보가 없으면 "유지 1.0 / 1.0 / 0.05". 후보가 있어도 1 · 2 가운데 하나라도 못 채우면 "유지"이고 까닭을 적는다.
- `--scan` 참고 표(값 하나만 바꿔 가며 MAE)는 판정에 쓰지 않는다. 시간으로 잰 값과 MAE가 가장 작은 값이 크게 다르면 보고서에 적는다.
- 결과는 `eta_rpp.py`가 한 줄로 낸다(`**판정: KEEP ...**` 또는 `**판정: CHANGE to ...**`).

## 5. ETA 오차 지표 (지금 값과 제안 값)

- 판정 지표: 판단 ETA = `_eta_left_s(로봇, route, 지금 조각 끝, PASS)`(관제가 조각 넘기기 · 구역 요청에 쓰는 값, `eta_from_plan` 켬이면 보고 경로 길이)에서
  실제 조각 끝까지 남은 시간을 뺀 값. 운반 로봇의 nav_goal 조각, 0.5 s마다 표본, 깨끗한 조각만. 평균 오차 · MAE · 90 % 절대 오차를 낸다.
- 예측 함수와 오차 정의는 12-05 헤드리스 ETA 표(`results/2026-12-05/eta_plan_wait/run_compare.py` 129행: `_eta_left_s(m, m.route, cut[2])`, 0.5 s마다, 조각 끝까지)와 같다.
  모집단은 다르다: 12-05는 기다림이 든 nav_goal 표본 전부이고, 이 판정은 깨끗한 조각만 쓴다(nav_goal 전부는 참고 행으로 낸다).
- 참고 행(판정에 안 씀): 같은 표본의 nav_goal 전부(기다림 있는 조각 포함), 조각 첫 표본만, 12-02 도구의 leg_left `done_s`(다음 조각을 보내기 전에는 넘어갈 조각에도 끝 회전을 더하는 기록용 값).
- `docs/eta_profile.md`의 "2026-12-10 RPP 기준 평균 오차 3.07 s"
  - 2026-12-10에 잰 3.07 s는 저장소 모든 브랜치에서 찾지 못했다(`git grep "3\.07"`을 모든 refs의 docs · results 문서에 돌림). 날짜는 추적하지 못했다.
  - 숫자가 맞는 것은 헤드리스 판 eta 갈래 80판(조건 4 × seed 20, 400판은 갈래 5개 전부)의 nav_goal 전체 MAE 3.072 s다(`results/2026-12-05/eta_plan_wait/README.md` 3절, 표본 26181.
    12-07 main 병합 헤드리스 80판에서 같은 값이 다시 나왔다: `results/2026-12-07/merge_main/headless/README.md`). 위 판정 지표와 같은 정의지만
    가짜 로봇 헤드리스 판이고 구역 · 도크 기다림이 든 모든 표본이며, 평균 오차 −3.067 s와 MAE 3.072 s로 보아 오차 크기의 거의 전부가 "ETA가 짧은" 쪽이다(표본 수로 몇 %인지는 이 두 값으로 모른다). 원 문서는 그 대부분이 기다림이라고 [추측]으로 적었다.
  - 그래서 이 측정의 Gazebo 값과 바로 견주지 않는다. 보고서에는 "같은 함수 · 다른 모집단의 헤드리스 MAE"로만 나란히 적는다. 그것은 평균 오차가 아니라 MAE다.

## 6. 무효 판과 멈춤

- 무효 판: `h4_judge.py --check`(12-11 회귀와 같음: fleet_record 없음, MEMSTOP, RTF < 0.9 또는 없음), 판 중 메모리 감시자의 `memstop_*` 표지(MEMSTOP으로 적는다),
  이 브랜치 소스의 `tools/replay.py`로 재생한 결과가 "same as recorded"가 아님(다름, 비교 못 함, 잘린 끝 줄, 기록 뒤 비교 못 한 줄). 판 바로 뒤에 보고, 같은 번호로 다시 돈다.
- 분석에서 빼는 판(실행기를 거치지 않은 판의 안전장치): 재생이 기록과 다름, 기록된 프로필 · `nav_speed_mps` · `nav_pass_m`이 첫 판과 다름.
  쓸 수 있는 판이 3판 아래면 판정은 "판정 못 함"이다(판 하나 빼고 맞추기를 할 수 없다).
- 출고 8건을 못 채운 판도 끝난 조각은 쓴다. 보고서에 적는다.
- 멈춤: 같은 까닭의 실패가 두 번이면 멈추고 보고한다(무효 까닭이 같은 것 두 번, 재생 다름 두 번). precheck 실패와 판 앞 메모리 가드 멈춤(STOP)은 한 번에 멈춘다.
  `run_eta.sh`는 같은 무효 까닭이 두 번이면(앞 실행에서 옮겨 둔 무효 판의 `invalid_reasons.txt` 포함) 끝 코드 3으로 멈추고, 그 상태로 다시 불러도 판을 시작하지 않고 멈춘다.
- 분석은 1 ~ N번 판만 쓴다(`run_eta.sh 3`이면 남아 있는 4 ~ 6번 판은 쓰지 않는다). 늘리기 조건은 분석 출력의 "늘리기 조건" 줄에 나온다.
- 빌드: 이 브랜치 끝을 무거운 작업 칸 안에서 새 폴더에 빌드해 `BUILD_DIR`로 준다(`CODE=<커밋>`을 함께 주면 run_meta에 적힌다).
  분석은 같은 커밋의 소스(`pc/fleet_core`, `tools/replay.py`)로 재생하므로, 빌드와 소스가 다르면 재생이 달라져 판이 빠진다.

## 7. 실행

```bash
# WSL, 두 칸 가운데 빈 칸(아래는 칸 2)
S=/mnt/c/Users/pjw/ros2camp/wt/etarpp-1211/results/2026-12-11/eta_rpp
flock -n ~/ros2camp/.heavy_run.lock2 env HEAVY_LOCK=$HOME/ros2camp/.heavy_run.lock2 HEAVY_LOCK_HELD=1 \
  BUILD_DIR=<install> CODE=<커밋> R=~/gz_runs/etarpp bash $S/run_eta.sh 3
```

- 도메인 88(`ETA_DOMAIN`으로 바꿈, 70 ~ 99만), `GZ_PARTITION=etarpp_<pid>`, `GALLIUM_DRIVER=d3d12`, `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`.
- 실행기는 잠금을 잡지 않는다. `HEAVY_LOCK_HELD=1`과 바깥 flock이 이 실행에 물려준 fd로 잠금을 쥐었는지 확인하고(`heavy_lock.sh`), 아니면 돌지 않는다.
- 판 폴더 `R/runs/<번호>`, 분석 `R/analysis/table.md` · `result.json`. 결과는 이 폴더에 옮겨 커밋하고 `docs/eta_profile.md` "값 맞추기 기록"에 적는다.

## 8. 판 전 사용자 결정과 알려진 한계 (12-11 22:05, 판을 돌기 전에 더함)

- 판정 방법은 위 4절 그대로다. 마른 돌리기(`dry_run_ngc1211_h4/`)대로라면 판정은 유지(KEEP)다. `--scan`의 MAE가 가장 작은 값(마른 돌리기에서 비율 0.96, MAE 0.427 s)은 참고값으로만 결과에 적고 판정에 쓰지 않는다. 방법을 바꾸려면 다음 판에서 판 전에 정한다.
- 알려진 한계(고치지 않음): `eta_rpp.py`에 결함 셋이 있다. (1) 쓸 수 있는 판이 0개이면 "no usable run"으로 끝나고 판정 불가 줄을 내지 않는다. (2) `fleet_record.jsonl`이 비었거나 첫 줄이 깨졌으면 `eta_rpp.py:406`의 `json.loads`에서, 중간이 깨졌으면 재생(`replay.replay()`)에서 예외가 나 분석 전체가 멈춘다(그 판만 빼지 않는다). 파일이 아예 없으면 그 판만 뺀다. (3) 첫 판의 기록 프로필을 그 판의 재생 확인 전에 기준으로 잡으므로(`eta_rpp.py:407-412`), 그 판이 빠지고 다른 판이 다른 프로필이면 좋은 판까지 빠진다. `run_eta.sh`가 새 판을 DONE으로 두는 것은 재생이 "same as recorded"로 끝난 뒤뿐이지만, 이미 DONE인 판은 다시 확인하지 않고 건너뛴다(`run_eta.sh:141`). 그래서 이번 판은 **새 결과 폴더(R)에서 빌드 하나(`~/gg_build/eta1211b`, 8c94b2d0e)로 처음부터** 돌린다. 그러면 모든 판이 같은 빌드 · 같은 설치 기본값에서 재생 확인을 거치므로 (2) · (3)이 생길 길이 좁다. 다른 빌드로 앞 실행의 R을 이어 돌리면 셋 다 생길 수 있다(Codex 3회차 "eta-rpp round 3 fixes", 12-11 22시 문서 검토).
