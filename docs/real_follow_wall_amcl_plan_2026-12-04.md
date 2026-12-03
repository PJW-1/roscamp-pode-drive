# FollowWall amcl 후보 실물 판 계획 (pode2, 2026-12-04)

- 브랜치 `exp/real-follow-wall-amcl-2026-12-04`. main에 넣지 않는다(사용자 결정 12-03 23시).
- 바탕: main `ae89155d` + `fix/followpath-cancel-race-2026-12-03`(병합 `1efe9c53`) + `feat/cleaner-follow-wall-c2c4-2026-12-02`(끝 `e4debd38`, 병합 `39878613`).
- 시뮬은 더 돌리지 않는다. 이 문서는 내일 실물 판의 준비다. 5절(판정 기준)은 판을 돌리기 전에 커밋하고, 결과를 본 뒤 고치지 않는다.

## 1. 무엇을 보나

- 후보는 c2c4 보고서 11.8.17의 `amcl`이다: 청소 로봇의 AMCL만 `transform_tolerance` 1.0 → 0.3, `update_min_d` 0.15 → 0.05.
- [확정] 시뮬 a1~a6 여섯 판 모두 기준 2(가장자리 틈 2~4 cm 비율 ≥ 90 %)를 채웠다(`docs/report_2026-11-30_cleaner_follow_wall.md` 11.8.17 판정 표). 후보 없는 b1~b6은 넷이 90 % 밑이었다.
- [확정] 그 보고서는 "실물 승인이 아니다"라고 적었다. 실물에서 따로 볼 것은 Pi 4의 TF 외삽 오류와 `update_min_d` 0.05의 CPU다(11.8.17 "남은 것").
- 그래서 실물 판은 (가) 기준 2가 실물에서도 채워지는지, (나) Pi 4에서 안전 · 부하 문제가 없는지를 후보 끔 · 켬 짝으로 본다.

## 2. 후보를 넣는 방법 (구현함)

- 로봇 `start.sh`에 선택 인자 `CLEANER_AMCL`을 더했다. `CLEANER=1 CLEANER_AMCL=1 start.sh ...`이면 launch 인자 `follow_wall_options:=amcl`을 넘긴다.
- 그 값은 `real_pode.launch.py` → `nav2.launch.py`의 `follow_wall_options` → `pode_nav_params.with_follow_wall_options`로 간다. 이 함수는 그 로봇의 `amcl` 파라미터 둘만 바꾼다(c2c4에서 온 코드, 시험 `test_the_amcl_option_only_changes_two_values_of_the_cleaner_s_amcl`).
- 기본값은 지금과 같다.
  - `CLEANER_AMCL`이 없거나 0이면 `follow_wall_options`를 넘기지 않는다. launch 기본은 빈 값이고, 빈 값이면 파라미터가 그대로다(`test_no_follow_wall_option_changes_nothing`).
  - 운반 로봇은 `CLEANER=1`이 없으므로 `CLEANER_AMCL=1`을 주면 `start.sh`가 거절한다. 운반 로봇의 AMCL은 바뀌지 않는다.
  - `NO_MOTION=1`과 함께 주면 거절한다.
  - 시험: `tools/test/test_real_pode.py`의 `test_start_cleaner_amcl`, `test_start_without_cleaner_amcl_passes_no_follow_wall_options`, `test_start_refuses_bad_cleaner_amcl`, `test_start_refuses_cleaner_amcl_on_a_transport_robot`, `test_no_motion_start_refuses_cleaner_amcl`, `test_launch_declares_follow_wall_options_default_empty_and_passes_it_to_nav2`.
- bag: `bag_record.sh`에 `CLEANER=1`이면 `FollowWall/state`를 더하게 했다. 기본 토픽은 그대로다(`tools/test/test_bag_record.py`).
- 관제: `clean_edge_every: 1`과 `clean_max_laps: 1`을 함께 주면 가장자리 다리 4개 뒤 집에 서고 다음 바퀴를 시작하지 않는다(`test_one_lap_with_the_edge_ends_at_home_and_starts_no_second_lap`, 코드 변경 없이 통과).
- 판마다 `up.sh`가 띄운 뒤 `ros2 param get`으로 AMCL 값 둘과 `controller_plugins`의 FollowWall을 확인한다. 바라는 값과 다르면 판을 시작하지 않는다.
- 로봇 키트가 이 브랜치여야 한다(4절 체크리스트 2). `up.sh`는 HEAD의 deploy.sh가 보내는 패키지 소스 전부와 HEAD의 `tools/real_pode` 파일 전부의 md5 목록을 로봇과 PC HEAD에서 만들어 견주고, 다르면 아무것도 켜지 않고 멈춘다(로봇 키트 폴더의 `params` · `logs` · `bags`처럼 HEAD에 없는 파일은 보지 않는다). 로봇에서 소스를 빌드했는지는 `pode_follow_wall` 설치로만 본다.

## 3. 판 구성

### 3.1 판 1과 같은 것

판 1은 main의 `results/2026-12-03/cleaner_solo/README.md`다.

- 로봇 pode2 혼자, 지도 v7, 청소 줄 14개, 집 P-1 (0.12, 0.10) 북쪽, 속도 0.12 m/s, 고정 경로 충돌 검사 끔(실행 묶음 기본).
- 관제 설정: 기본 파일에서 `clean_max_laps: 1`, `clean_wait_run_mode: true`.
- 판 스위치 `board.py`(cleaner_solo 것 그대로)로 STOP에서 시작해 `r`로 RUN.

### 3.2 판 1과 다른 것

- 관제 설정에 `clean_edge_every: 1`을 더한다. 줄 14개를 마친 뒤 가장자리 다리 4개(edge 0~3)를 돌고 집으로 간다.
- 로봇은 `CLEANER=1`로 띄운다. FollowWall controller가 올라가고, pode_fsm의 앞 경로가 모두 FollowWall로 간다(`real_pode.launch.py` `_fsm`).
- 그래서 끔 판도 판 1과 같은 판이 아니다. 끔과 켬은 AMCL 값 둘만 다르다.
- 판 1의 STOP 시험은 하지 않는다(이미 확인함). STOP은 안전용으로만 쓴다.
- [확정] 판 1의 로봇 키트는 `b74b9911`이었다. 이 판은 이 브랜치를 배포한 키트로 돈다. 그사이 main에 들어온 로봇 쪽 변경(H4 `move_plan` 보고, 명령 유실 고침 등)이 함께 들어가므로, 판 1과 숫자를 바로 견주지 않는다.

### 3.3 판 수와 순서 (제안)

- 짝 3개, 6판: 끔, 켬, 켬, 끔, 끔, 켬(ABBA 꼴로 배터리 · 온도 흐름을 고르게 나눈다).
- 한 판은 약 10분으로 본다[추측]: 띄우기 약 2분, 줄 한 바퀴 약 2분(판 1의 127.7 s), 가장자리 4다리와 돌아오기 약 2~3분, 내리기 · 가져오기 · 로봇 다시 놓기 약 3분. 6판이면 약 1시간이다.
- 시간이 모자라면 짝 2개(끔, 켬, 켬, 끔)까지만 돈다. 그 경우 5절 판정은 짝 2개로 내고, 판 수가 적다고 적는다.
- TAG: `1204_fw_off1`, `1204_fw_on1`, `1204_fw_on2`, `1204_fw_off2`, `1204_fw_off3`, `1204_fw_on3`.
- 한계: 켬 판 3개로는 드물게 나는 미달을 볼 수 없다. 시뮬 b 판의 동쪽 토막 미달은 여섯 판 가운데 셋이었다(11.8.12).

### 3.4 판을 멈추는 규칙 (안전, 판정과 따로)

- 로봇이 벽 · 진열대에 닿을 것 같으면 사용자가 판 스위치 `s`(STOP)를 누른다. 닿을 것 같아 STOP을 누른 판은 접촉 판으로 센다.
- 접촉이 한 번이라도 나면 그 자리에서 남은 판을 모두 그만두고 보고한다.
- 배터리가 50 % 밑이면 더 돌지 않는다(판 1 직전 94.6 %, 한 판에 약 3 %p 씀[추측]).
- `CLEAN_STUCK`이 5번 넘게 되풀이되면 STOP 후 그 판을 끝낸다(판은 실패로 센다).

## 4. 체크리스트 (순서대로)

1. **lidar 옆 거리 줄자 확인(학원, 사용자와 함께, 다른 모든 것보다 먼저).**
   - 까닭: [확정] 11-30 lidar 확인에서 지도 대비 치우침이 +6~+21 mm였고, lidar 쪽인지 지도 · AMCL 쪽인지는 bag으로 가르지 못했다(`docs/STATUS.md` "실물 쪽 주의", `report_2026-11-30_follow_wall_lidar_check` 6절 1). FollowWall은 잰 거리와 지도 기대 거리의 차(e)만큼 경로를 벽 쪽으로 옮기므로(상한 2 cm), lidar가 멀게 재면 로봇이 벽에 그만큼 붙는다. 또 5절 기준 2의 틈은 lidar로 재므로 이 치우침을 빼야 한다.
   - 방법: pode2를 북쪽 벽과 나란히 놓고(Nav2 없이, bringup만 또는 `start.sh` 뒤 정지 상태), 몸 옆과 벽의 틈을 줄자로 2, 3, 4, 6 cm에 맞춘다. 자리마다 `python3 results/2026-11-26/analysis/wall_front.py --ns pode2 --scans 50 --front <벽 쪽 lidar 각> --width 15 --label gap_<cm> --out results/2026-12-04/fw_amcl_real/runs/tape.jsonl`을 돈다. 벽 쪽 lidar 각은 `--front 90`과 `--front 270`을 한 번씩 돌려 `line_perp_m`이 0.1 m 근처로 나오는 쪽이다.
   - 셈: 치우침 = `line_perp_m` − (줄자 틈 + 몸 반폭 0.056 m). 2 · 3 · 4 cm 세 자리의 평균을 B(mm)로 쓴다. 6 cm 자리는 기울기를 보는 참고 값이다.
   - **가기 · 멈추기:** 2 · 3 · 4 cm 세 자리 모두 |치우침| ≤ 5 mm면 판을 돈다. 하나라도 넘으면 판을 돌지 않고 사용자에게 알린다(FollowWall 보정 데드밴드 5 mm와 같은 크기, 제안 값). lidar 중심이 몸 옆 방향으로 가운데에 있다는 가정이 들어간다(`--front` 두 쪽의 `line_perp_m`과 줄자로 함께 확인).
2. **이 브랜치를 pode2에 배포(사용자가 실행).** `tools/real_pode/deploy.sh`는 이 브랜치의 커밋된 내용을 보낸다. `pode_follow_wall`과 `pode_timing_shim`(C++)을 로봇에서 빌드하므로 시간이 걸린다. 시험 쪽에서 막히면 `--cmake-args -DBUILD_TESTING=OFF`로 빌드한다(`docs/STATUS.md` "실물 쪽 주의"). 끝나면 `ros2 pkg prefix pode_follow_wall`이 나와야 한다. 자동 업데이트 타이머가 꺼져 있는지 다시 본다.
3. **PC 작업공간 빌드(학원 PC).** 이 브랜치를 `~/gg_build/fw-amcl-real`(다르면 `WS=`)에 빌드한다: `fleet_interfaces fleet_core fleet_manager iponic_bringup fake_robots pode_fsm pode_follow_wall`. `pode_follow_wall`은 bag의 `FollowWall/state`를 읽는 데 필요하다.
4. PC 디스커버리 서버(`tools/real_pode/discovery_server.sh`)를 띄운다.
5. 배터리를 잰다(`SUPER=1 source tools/real_pode/pc_env.sh; ros2 topic echo /pode2/battery/percent --once`).
6. 판마다 6절의 명령.

## 5. 판정 기준 (판을 돌리기 전에 고정, 결과를 본 뒤 바꾸지 않음)

### 5.1 잴 것과 방법

| # | 이름 | 무엇으로 재나 | 판정 |
|---|---|---|---|
| 2 | 가장자리 몸–벽 틈 | 아래 5.2 | 켬 판마다 2~4 cm 비율 ≥ 90 %, 측정된 비율 ≥ 80 % |
| 3 | 먼 줄 보정 | 줄 다리에서 추정 자세가 바깥 벽 0.2 m 밖인 FollowWall 주기 가운데 `applied_shift ≠ 0` 비율 | 켬 판마다 ≤ 5 % (11.2 기준 3과 같음) |
| 4 | 제자리 돌기 | 가장자리 다리마다(같은 다리를 다시 보냈으면 더해서) `cmd_vel`의 \|v\| < 0.01, \|w\| > 0.01인 시간(11.2 기준 4와 같은 셈) | 켬 판마다 다리 최대 ≤ 3 s |
| 1 | `CLEAN_STUCK` | 관제 기록 사건 수 | 켬 판의 판당 평균 ≤ 끔 판의 판당 평균(끔 판이 없으면 못 채움) |
| — | 바퀴 끝 | `CLEAN_LAP_DONE`(상세에 `skipped []`), 가장자리 다리 4개를 보냄, `CLEAN_EDGE_DONE`(상세 끝이 `skipped []`), `CLEAN_LAPS_END`, `CLEAN_STUCK` 5번 이하(3.4) | 켬 판 모두 |
| 5 | 접촉 | 사용자 눈(판마다 판 끝에 묻고 적는다). STOP으로 막은 것도 접촉으로 센다 | 모든 판(끔 포함) 0 |
| T | TF 외삽 경고 | 로봇 launch 기록에서 `extrapolat`(대소문자 무시)가 든 줄 수 | 켬 판의 판당 평균 ≤ 끔 판의 판당 평균(기록을 못 가져온 켬 판이 있거나 끔 판 기록이 없으면 못 채움) |
| C | Nav2 · AMCL CPU | `cpu_log.py`(1 s)의 `component_container` 프로세스 CPU(한 코어 기준 %), 바퀴 구간 평균 · p95, 켬 대 끔 | 기록만(아래 까닭) |
| B | 보드 CPU · 온도 | `cpu_log.py`의 board 줄: 바퀴 구간 평균 CPU, 최고 온도, `get_throttled` | 켬 판마다 평균 ≤ 90 %(TT-56의 보드 여유 10 %), 모든 표본에서 `get_throttled`를 읽었고 비트 0~3이 한 번도 없음 |
| M | 제어 주기 놓침 | launch 기록의 `Control loop missed its desired rate` 줄 수 | 켬 판마다 0 (TT-56과 같은 주기 놓침 0 규칙) |

- 판정: 켬 판이 위 판정 칸을 **모두** 채우면 "실물 판에서 후보가 기준을 채움"이라고 적는다. 하나라도 못 채우면 "못 채움"과 그 항목을 적는다. 기본값으로 올릴지는 어느 쪽이든 사용자가 정한다.
- 끔 판의 기준 2 비율도 같은 방법으로 적는다(켬이 끔보다 나은지 보는 참고). 판정에는 켬 판 값만 쓴다.
- 판이 모자라면(3.3) 남은 판으로 판정하고 판 수를 함께 적는다. 바퀴를 마치지 못한 켬 판은 "바퀴 끝" 항목을 못 채운 것이다.
- 잰 값이 없는 항목(가장자리 다리 구간을 `cmd_vel` 기록이 2 s 넘는 빈틈 없이 덮지 못함, CPU는 있는데 쓰로틀을 못 읽은 보드 표본이 있음, 기록 파일을 못 가져옴 등)은 0이나 통과로 보지 않고 못 채움으로 센다. 문턱과 견주는 값은 반올림하지 않는다.

### 5.2 실물 벽 틈(기준 2)을 재는 방법과 한계

- 실물에는 참 자세가 없다. 시뮬의 기준 2는 참 자세의 몸 발자국으로 쟀지만(`results/2026-12-01/cleaner_fix_gz/analyze.py`), 실물은 lidar로 잰다.
- 값: FollowWall이 주기마다 내는 `/pode2/FollowWall/state`의 `measured_dist`(lidar로 맞춘 벽 직선까지 몸 중심의 수직 거리)에서 줄자 치우침 B를 빼고, 맞춘 직선(`line_start` → `line_end`, 몸 틀) 쪽으로 몸 발자국(`fleet_core.coverage.FOOTPRINT`)이 나온 길이를 뺀다. 몸이 벽과 비스듬하면 나온 길이가 커지므로 yaw 몫이 들어간다.
- 표본 고르기: 관제 기록의 가장자리 다리 구간(`CLEAN_SENT edge k`부터 다음 다리 끝 사건까지) 안의 FollowWall 주기 가운데, 추정 자세가 바깥 벽 0.12 m 안이고 진행 방향이 그 벽과 15° 안인 것. 시뮬 `analyze.py`와 같은 조건이지만 참 자세 대신 추정 자세(마지막 `amcl_pose`에 그 뒤 `odom` 변화를 이은 것)를 쓴다.
- 측정된 비율: 고른 표본 가운데 `wall_seen`이 참인 것의 비율. 벽 맞추기를 거부한 주기는 거리가 없다. 이 비율이 80 % 밑이면 그 판의 기준 2는 "못 잼"으로 보고 못 채움으로 센다.
- 시각 맞추기: 관제 기록은 PC 시각, bag은 로봇 시각이다. `up.sh` · `down.sh`가 ssh 왕복으로 로봇 시계 − PC 시계를 재서 기록에 남기고, 두 값의 평균으로 맞춘다. 오차는 왕복 절반 안이다.
- 한계:
  - 표본 고르기는 추정 자세를 쓴다. 후보가 바꾸는 것이 바로 추정 자세이므로, 끔 · 켬의 표본 자리는 조금 다를 수 있다. 값(틈) 자체는 lidar로 재므로 추정 자세와 무관하다.
  - 잰 값에 lidar 오차가 남는다. 줄자로 B만 빼고, 줄자 확인 밖 거리의 배율 오차와 각도 왜곡(11-30 확인 5항: 맞춘 직선이 +2~+3° 돌아 있음)은 남는다. 그래서 2 cm · 4 cm 경계 근처 표본은 몇 mm 틀릴 수 있다[추측].
  - FollowWall이 거부한 주기(모퉁이를 도는 중 등)는 빠진다. 시뮬에서 미달은 남동 모퉁이 직후의 동쪽 벽 토막에서 났고(11.8.12), 그 토막 안 거부는 0이었다(11.8.15). 그래도 실물에서 그 자리가 빠지면 비율이 좋게 나올 수 있다. 그래서 판마다 자리별(벽 이름) 표본 수를 함께 본다.
  - 접촉 판정은 lidar 값이 아니라 사용자 눈이다.

### 5.3 그 밖의 항목의 방법과 한계

- TF 외삽: 실물 launch는 `log_level` warn이라 WARN · ERROR 줄만 남는다. AMCL이 map → odom을 0.3 s 앞당겨 내므로, TF를 읽는 쪽(costmap, controller, scan_filter)이 0.3 s 넘게 늦으면 외삽 오류가 난다. 시작 때 한 줄씩 나는 것(시뮬 11.8.17에도 있음)도 그대로 센다. `Message Filter dropping` 줄 수와 `Failed to make progress` 줄 수도 함께 적는다(판정 밖).
- Nav2 · AMCL CPU: Nav2는 `component_container_isolated` 한 프로세스에 AMCL을 함께 싣는다(`nav2.launch.py` `nav2_container`). 노드마다 스레드는 따로지만 커널 스레드 이름이 같아 `cpu_log.py`로는 AMCL 스레드를 이름으로 가를 수 없다. 그래서 컨테이너 전체를 켬 대 끔으로 적고, AMCL 몫은 그 차로 본다[추측: 그 차에는 주행 차이도 섞인다]. 문턱을 미리 정할 근거(Pi에서 AMCL만 잰 값)가 없어 판정에 쓰지 않고, 보드 여유(B)와 주기 놓침(M)으로 판정한다.
- 보드: `cpu_log.py`는 `vcgencmd measure_temp` · `get_throttled`를 1 s마다 적는다. 비트 0~3(저전압, 주파수 제한, 쓰로틀, 온도 소프트 제한)이 지금 켜진 줄이 하나라도 있으면 못 채움이다. 비트 16~19(그 뒤 한 번이라도 있었음)는 판 앞뒤 `throttle` 줄로 적는다.
- 바퀴 구간: 관제의 `CLEAN_LAP_START`부터 `CLEAN_LAP_DONE`까지다. 가장자리와 집 복귀가 들어간다(`CLEAN_LAP_DONE`은 집에 닿은 뒤 난다, `cleaning.py` `_clean_lap_done`). CPU 기록 시각은 `up.sh`가 적은 로봇 시각(`cpu 기록 시작 robot`)으로 맞춘다(약 1 s 오차).
- 시계 차는 판 앞(`up.sh`)과 뒤(`down.sh`)에 한 번씩 재서 평균을 쓴다. 두 값의 차가 판 안의 흐름이므로 함께 적는다. 판 도중 시계가 바뀌면(NTP 맞춤 등) 이 방법으로는 잡지 못한다.
- 추정 자세는 `amcl_pose`와 `odom`의 header 시각(로봇 시계)으로 잇는다. AMCL 자세보다 앞선 odom이 없으면 그 표본은 쓰지 않는다. FollowWall 상태와 `cmd_vel`은 header 시각이 없어 bag 기록 시각을 쓴다.
- 셈 도구: `results/2026-12-04/fw_amcl_real/scripts/summarize.py`(`run`이 판 숫자, `judge`가 이 절의 판정). 문턱 값은 그 파일 머리의 상수로 이 표와 같게 적었다. 셈은 만든 자료로 시험했다(`scripts/test_summarize.py`, 12개). 실물 bag으로는 아직 돌리지 않았다.

## 6. 판 명령

PC(이 브랜치 작업 폴더, 터미널 셋):

```bash
bash results/2026-12-04/fw_amcl_real/scripts/board.sh                          # 1: 판 스위치(STOP으로 시작)
TAG=1204_fw_off1 AMCL=0 bash results/2026-12-04/fw_amcl_real/scripts/up.sh     # 2: 로봇 올림(P-1에 손으로 놓은 뒤)
TAG=1204_fw_off1 bash results/2026-12-04/fw_amcl_real/scripts/fleet.sh         # 3: 관제
# 터미널 1에 r → 줄 14개, 가장자리 4다리, 집 → CLEAN_LAPS_END 뒤 터미널 3 Ctrl+C
TAG=1204_fw_off1 bash results/2026-12-04/fw_amcl_real/scripts/down.sh          # 2: 로봇 내림, 기록 가져오기
python3 results/2026-12-04/fw_amcl_real/scripts/summarize.py run 1204_fw_off1 off --tape-bias-mm <B> --contact <사용자가 본 접촉 수>
```

- 켬 판은 `AMCL=1`, 판정은 마지막에 `summarize.py judge`.
- 판마다 사용자에게 접촉 여부를 묻고 `runs/run_<TAG>.log`에 한 줄 적은 뒤, 그 수를 `summarize.py run --contact`에 넣는다.
- 로봇 bag 토픽(`bag_record.sh`, `CLEANER=1`): `scan`, `odom`, `cmd_vel`, `amcl_pose`, `particle_cloud`, `plan`, `plan_kept`, `tf`, `tf_static`, `state`, `FollowWall/state`(모두 `/pode2/` 아래).
- 가짜 실행: `bash results/2026-12-04/fw_amcl_real/dryrun/fake_run.sh <PC 작업공간 install/setup.bash>`. 로봇 없이 ssh · scp · ros2 · ss(board.sh는 python3도)를 대역으로 바꿔 보낸 명령을 `dryrun/out/calls.log`에 찍는다. 12-03 밤 결과: 끔 · 켬 올림, 관제, 내림은 끝까지 갔고(종료 0), 로봇 AMCL 값이 후보와 다른 경우, `AMCL=2`, 로봇 소스 목록이 HEAD와 다른 경우는 멈췄다(종료 1). 가짜 실행은 git이 읽히는 받은 사본(`5a5c82f3`)에서 돌았다. 소스 목록 비교는 HEAD를 풀어 만든 가짜 로봇 폴더(키트 폴더에 `params`, 패키지에 `__pycache__`를 더함)에 원격 명령 글을 그대로 돌려 PC 값과 같음을, 파일 하나를 바꾸면 달라짐을 따로 확인했다. 대역은 정해진 답만 내므로 로봇 쪽 실제 동작(Nav2가 뜨는지, 파라미터가 실제로 0.3인지)은 확인하지 않는다.

## 7. 사용자가 정할 것

- 판 수(짝 3개 제안, 최소 짝 2개).
- 줄자 확인에서 치우침이 5 mm를 넘을 때 어떻게 할지(판을 접을지, 지도 벽선이나 e 오프셋을 다룰지).
- 결과가 나온 뒤 기본값을 바꿀지. 이 문서는 바꾸지 않는다.
