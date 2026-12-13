# 마지막 H4 (사용자 12-13 18:30 지시 C, 창 2)

판정과 끝 커밋은 판이 끝나면 맨 위 "결과" 절에 적는다(아직 판 전).

## 1. 무엇을 돌리나

- 빌드: 그때 `release/demo-1214b` 끝 커밋. `merge_check.sh <끝 커밋> final`이 `~/gg_build/r1214/release/src`에 만든 빌드(`install/.built_head` = 끝 커밋)를 쓴다.
- 월요일 설정을 모두 건다.
  - 관제 파라미터: 실물 키트가 월요일 프로필(`tools/real_pode/transport_cleaner/demo_1214.conf`)로 만드는 사본 그대로(키트 `r0_profile.sh`가 만들고 `r0_params_check.py`가 검사). 지금(사용자 12-13 23:45 결정 뒤) 프로필의 바뀐 키: `dock_front` false, `dock_exit_replan` true, `clean_avoid` true, `clean_edge_every` 0, `clean_edge_corner_radius_m` 0, `clean_max_laps` 1. 가장자리 바퀴는 창 1 동쪽 벽 고침이 판에서 합격해 release에 들어가면 1(원호 0.12)로 되돌리고 고침 스위치를 켠다. 마지막 H4는 그때의 프로필 값으로 돈다(R0가 그 값을 사본으로 만든다).
  - launch: `cleaner_plan_keep:=false`(청소 로봇 길 유지 끔), `goal_controller:=FollowPathMPPI_G_settle_A3_e_f_g`(운반 로봇 Nav2 goal을 A3g로, 청소 로봇은 그대로), `wheel_shape:=real`(실물 폭 바퀴), `sim_amcl`은 기본(실물 AMCL 값).
  - 장면: `layout:=v7 scenario:=gz_v7 sim_dock_stub:=true cleaners:=pode3 cleaner_follow_wall:=false`, headless. 운반 pode1 · pode2 + 청소 pode3, 주문 8건.
- 판: 장애물 없는 H4 3판(`1_on` ~ `3_on`) + 청소 줄 6 위에 카트를 둔 H4 2판(`4_on` · `5_on`) + 마커 도킹 미리 보기 H4 2판(`6_on` · `7_on`, 사용자 12-13 23:45).
  - 도킹 판: 관제 사본은 R0 사본에서 `dock_front` 줄 하나만 true로 바꾼 것(`fh4_batch.sh`가 만들고 다른 줄이 바뀌면 멈춤). 그래서 `dock_exit_replan` · `clean_avoid` 등 나머지는 월요일 값 그대로다. 도킹은 시뮬 대역(`sim_dock_stub:=true`, 모든 판 공통). 실물 마커 도킹 노드가 오면 켤 설정을 미리 보는 판이고, 장애물은 없다.
  - 카트: 창 1 s2 자리와 크기(중심 (1.413, 0.638), 0.12 x 0.10 x 0.25 m, yaw 0, `ca_scenes.py` `SCENES["s2"]`). 첫 pode3 `CLEAN_LAP_START` 뒤 청소 로봇이 0.25 m 밖일 때 놓고 판 끝까지 둔다(`ca_mover.py --hold`).
  - 카트는 고정 길에서 0.244 m 떨어져 있다(가장 가까운 길 `express`, `fleet_map_v7.yaml`). 다만 12-13 W 출구 판(G4)에서 운반 로봇의 Nav2 다리가 카트 중심 7.7 cm 안을 지나간 적이 있어, 카트 때문에 운반 로봇이 돌아가거나 출고 · 만남 항목이 달라질 수 있다(창 1도 같은 주의를 전했다).
- 실행: 칸 1 잠금 순서 맨 끝(창 3 라티스 뒤, 창 3이 멈추면 창 1 B3 뒤). `FH4_CLEAN_AVOID=on|off WSLENV=FH4_CLEAN_AVOID/u MSYS_NO_PATHCONV=1 wsl -e bash fh4_batch.sh <끝 커밋>`. 이어 돌 때는 같은 커밋 · 같은 기대로 만든 뿌리만 받는다. 판마다 `run_fh4.sh`가 칸 1을 쥐고 놓는다. ROS 도메인 88.

## 2. 판 전 기준(판을 돌리기 전에 적음, 결과를 본 뒤 바꾸지 않음)

판정은 `fh4_judge.py run`(판마다)과 `fh4_judge.py final`(장면)이 한다. 항목 값은 지킴 · 못 지킴 · 판정 못 함.

### 2.1 판마다(일곱 판 모두, 사용자 지시의 "H4 기능 항목". 도킹 판은 DOCK_FRONT 0 대신 2.6)

| 항목 | 정의 | 출처 |
|---|---|---|
| 출고 8/8 | fleet_record의 SHIPPED 8건 | 원본 `h4_judge.py` `orders_8_of_8` |
| 접촉 0 | 만남 구간 접촉 0 그리고 판 전체 로봇 사이 접촉 0(참 자세 Nav2 발자국, 세 쌍) | `h4_judge.py` `contact_0_in_meetings` · `whole_run_touch_0` |
| 모든 로봇 IDLE | 판 끝에 세 로봇의 `robots.csv` 마지막 줄이 IDLE이고 판 끝에서 5 s 안, `fleet_robots.csv` 마지막 fault가 NONE | 여기서 셈(아래 주 1) |
| pode_fsm 죽음 0 | launch.log의 `pode_fsm_node-N]: process has died` 0 | `h4_judge.py` `pode_fsm_deaths_0` |
| D2 · D3 | 도크 실패 0(DOCK_FAILED · 도크 GOAL_RETRY · DOCK_REAPPROACH · ROBOT_ISOLATED), WORK · OUTBOUND DOCKED 각 8 이상 | 원본 `dock_check.py` |
| DOCK_FRONT 0 | events.csv의 `DOCK_FRONT` 줄 0(`dock_front` 끔 확인). events.csv가 비면 판정 못 함 | 여기서 셈 |
| CLEAN_STUCK 0 | 판의 CLEAN_STUCK 0 | `h4_judge.py` `clean_stuck_sum_0` |
| 청소 로봇 O_IN 앞 막힘 없음 | 청소 로봇이 O_IN 앞에 선 초 ≤ 191.6 s. 원본 값(시뮬 245 s까지)과 같은 셈을 판 끝까지 한 값 둘 다. 둘 가운데 하나라도 넘으면 실패. 넘지 않아도, 청소 로봇 상태를 보지 못한 시간(판 시작 → 첫 표본, 1 s 넘는 표본 사이, 마지막 표본 → 판 끝. 판 시작 · 끝은 관제 기록과 `robots.csv` 가운데 바깥쪽)을 모두 O_IN 앞에 서 있었다고 치고, 그런 구간마다 양옆에 3 s씩(원본이 버리는 3 s 이하 정지가 그 구간과 이어질 수 있음, 사용자 12-13 (가))을 더해 191.6 s를 넘으면 판정 못 함. 원본이 이미 정지로 센 빈틈도 다시 더하므로 보수적이다(거짓 합격 없음, 기준 근처의 판은 판정 못 함이 될 수 있음) | `h4_judge.py` 판 행 `cleaner_o_in_s` + 원본 `o_in_wait.cleaner_wait_s`(판 끝까지) |

- 주 1: 키트 `rel_gz_judge`와 G4 판정기의 "all robots IDLE"은 시작 때 `wait_ready`가 찍는 줄만 본다(12-13 창 2가 찾은 빈틈). 그래서 끝 상태를 따로 센다. `fleet_robots.csv`는 바뀔 때만 찍어 판이 IDLE 순간 끝나면 마지막 바뀜이 빠질 수 있으므로(12-12 r6pk0 판 1: pode3 마지막 줄 MOVING, robots.csv는 IDLE) fsm_state는 기록만 하고 fault만 본다. 원본의 launch 줄 항목도 기록한다.
- CLEAN_STUCK은 위처럼 판정하고, 사건마다 시각 · 선 시간(그 자리에서 0.05 m 넘게 움직일 때까지) · 움직인 시각 · 스스로 풀렸나(움직였고 그 뒤 CLEAN_STUCK이 아닌 청소 사건이 있음) · 그 다음 청소 사건 이름과 시각을 기록한다. "스스로 풀렸나"는 기록이고, 뜻은 사건 이름과 두 시각으로 읽는다.

### 2.2 카트 판(4_on · 5_on)에 더하는 것

창 1 `h4_obj_judge.py`(feat/clean-avoid-only-1213 ae4fdb0a1, 이 폴더에 사본)가 낸다.

| 항목 | 정의 |
|---|---|
| 청소 로봇 닿기 전 멈춤 | `a_object_contact_0`(pode3 참 자세 발자국과 카트 사이 틈 > 0) 그리고 `b_stop_before`(줄 6의 CLEAN_AVOID_STOP이 첫 접촉보다 먼저, 그 순간 틈 > 0) |
| 몸 금지 구역 0 | `i_keepout_body_0`(CLEAN_LAP_START부터 판 끝까지 발자국과 금지 구역 틈 > 0) |
| 바퀴 끝 | `e_laps_end`(pode3 CLEAN_LAPS_END가 있음) |

- `clean_avoid`가 꺼진 빌드라면(A3 불합격) CLEAN_AVOID_STOP이 나오지 않으므로 "닿기 전 멈춤"은 못 지킴이 된다. 그 결과도 그대로 적는다.

### 2.3 기록만(판정하지 않음)

- 시간 항목(사용자 지시): 판 길이, 청소 로봇 O_IN 앞 초의 합, 운반 왕복 시간.
- 사용자 목록 밖의 원본 `h4_judge.py` 항목: 벽 · 진열대 최소 틈(`wall_shelf_gap_over_0`), 만남 최소 틈 > 0.034 m(`meeting_gap_over_0.034`), launch 줄의 all robots IDLE. 앞서 키트 r6pk0 판정(12-12)은 이 셋도 판정했다. 이번에는 사용자가 적은 목록대로 판정하고 셋은 값을 적는다.
- 판 전체 최소 틈, 실시간 비, 카트 최소 틈, controller 확인 값(`vx_max`).

### 2.4 무효 · 판정 못 함

- 무효(같은 번호를 다시, 세 번까지): 원본 `h4_judge.py --check`(fleet_record 없음 · MEMSTOP · 실시간 비 < 0.9 · 칸 가드 멈춤), 카트 판은 `h4_obj_judge.py` 무효(카트를 놓은 기록 없음, 카트 자세 0.01 m 밖 등)와 카트를 판 끝까지 두지 못함(`ca_mover.jsonl`에 판 끝 3 s 앞의 remove · end 기록이 있거나, 마지막 카트 자세 기록이 판 끝보다 3 s 넘게 이름. 판 끝은 robots.csv 끝과 물체 판정기의 참 자세 창 끝 가운데 늦은 것. 놓기 답이 늦어 ok false로 적혀도 그 뒤 카트 자세 기록이 있으면 놓인 것으로 본다).
- 판정 못 함(설정을 보이지 못함): 판의 관제 파라미터가 R0 사본(월요일 프로필)과 다른 키 · 값(도킹 판은 `dock_front`를 빼고), `params dock_front` 값이 판 종류와 맞지 않음(2.6), 판이 실제로 읽은 사본의 `clean_avoid` 값이 묶음에 준 기대와 다름(`FH4_CLEAN_AVOID` on이면 True, off면 False 또는 빌드에 키 없음. `run_fh4.sh`가 load_params로 찍은 `params clean_avoid` 줄), 판에서 읽은 goal controller가 A3g가 아님(묶음은 A3g만 받음), `ctl_probe.json`이 ok가 아님(운반 로봇 `controller_plugins` 끝이 A3g이고 행동 트리 사본의 기본 controller가 A3g, 청소 로봇에는 A3g가 없고 트리가 길 유지 없는 기본 트리), launch 줄에 `wheel_shape:=real`이 없음, 세 로봇(`/pode1/amcl` · `/pode2/amcl` · `/pode3/amcl`) 가운데 하나라도 z_hit · z_rand가 실물 값이 아니거나 못 읽음, 원본 판정기 출력 없음.
- 판을 돌 수 없음(실행기 설정 · precheck · 잠금 실패)은 한 번 더 띄우고, 또 그러면 멈춘다(같은 도구 실패 두 번).

### 2.5 장면 판정

- 장애물 없는 장면: 1 ~ 3_on 세 판 모두 합격이면 합격, 한 판이라도 못 지킴이면 불합격, 그 밖은 판정 못 함.
- 카트 장면: 4_on · 5_on 두 판 모두 합격이면 합격(같은 규칙).
- 도킹 장면: 6_on · 7_on 두 판 모두 합격이면 합격(같은 규칙). `final`의 끝 코드는 앞의 두 장면(사용자 18:30 지시 C의 다섯 판)으로만 정하고, 도킹 장면은 `final.json`의 `dock`에 따로 적는다.
- 판정은 기록이고, 불합격이어도 다음 일을 계속한다(사용자 12-13 18:30).

### 2.6 도킹 판(6_on · 7_on)

사용자 12-13 23:45: "H4 기능 항목에 D1 · D2 · D3를 더하고, DOCK_EXIT_PLAN_FAIL이 나면 그 뒤 고정 길로 나갔는지를 본다."

| 항목 | 정의 | 출처 |
|---|---|---|
| (2.1 항목) | DOCK_FRONT 0을 뺀 2.1의 모든 항목 | 2.1 |
| D1 | WORK · OUTBOUND의 DOCKED마다 같은 로봇의 바로 앞 도크 사건이 DOCK_FRONT이고 그 앞 자리 · 도크가 W_F · W 또는 O_F · O | 원본 `dock_check.py` |
| D2 · D3 | 2.1과 같다 | 원본 `dock_check.py` |
| 출구 계획 실패 뒤 고정 길 | 관제 기록의 `DOCK_EXIT_PLAN_FAIL`마다: 그 로봇의 다음 `DOCK_EXIT_REOPENED`가 `left <도크>`(도크를 떠나서 다시 엶)이고, 사건부터 그 다시 열림까지 그 로봇에게 보낸 새 MoveOrderCmd(`stitch_node` 없음 = 지금 자리에서 시작하는 명령)가 하나 이상이며 그 모두의 첫 다리가 `nav_goal`이 아니다(고정 길). 이어 붙인 명령(`stitch_node` 있음)은 출구 다리가 아니라 보지 않는다. 기한이 지나 다시 열렸거나(`after N s`), 다시 열림 없이 판이 끝났거나, 떠나기 전 새 명령이 없으면 못 지킴(Codex 12-13: 첫 명령만 보면 떠나기 전에 계획기 다리로 바뀐 경우를 놓친다). 사건이 없으면 지킴(갇힘이 안 생긴 것, 사건 수는 기록) | `fh4_judge.py dock_exit_check` |

- 판정 못 함에 더하는 것: 판이 실제로 읽은 사본의 `dock_front` 값(`run_fh4.sh`가 찍은 `params dock_front` 줄)이 도킹 판은 True, 1 ~ 5판은 False가 아님. 도킹 판의 관제 파라미터 차이는 `dock_front`를 빼고 R0 사본과 같아야 한다.
- 12-13 17시 W 출구 판(G4 2판)에서는 갇힘이 안 생겨 이 고침이 0회 작동했다. 이번에도 사건이 없으면 "고침이 작동했을 때 고정 길로 나감"은 보이지 못한 것이고, 보고에 그렇게 적는다.

- 판정기 검토(Codex 네 번, 고침 넷 `9a0f409a7` · `987b7eb7c` · `4844a760b` · 이 커밋): 4회차 [확정] 둘 가운데 "보지 못한 시간 옆 짧은 정지"는 사용자 결정 (가)로 고쳤고(시험만, 재검토 없음), "빈틈 이중 셈"은 보수적인 쪽이라 그대로 둔다. 3회차의 "관제 기록 · bag · mover · robots.csv가 모두 실제 판 끝보다 일찍 끊기면 카트 유지와 판 끝을 보장하지 못한다"는 고치지 않았다. 판 끝은 시나리오 모니터가 끝낸 시각(robots.csv 끝)으로 정하고, 그보다 늦은 bag · mover 기록이 있으면 그 끝까지 넓힌다. 이 넷과 따로 판 끝을 알려 주는 기록이 판 폴더에 없다.

## 3. 파일

- `fh4_batch.sh`: 묶음(R0 → 일곱 판 → 종합).
- `run_fh4.sh`: 한 판. 창 1 `clean_avoid/run_h4_ca.sh`(ae4fdb0a1)에서 옮겼다.
- `fh4_judge.py`: 판정. `tests/test_fh4_judge.py`.
- `ctl_probe.py`: 판 중에 로봇마다 goal controller 설정을 읽는다.
- 창 1 도구 사본(ae4fdb0a1): `ca_lib.sh` · `ca_scenes.py` · `ca_judge.py` · `h4_obj_judge.py` · `ca_amcl_params.py` 그대로, `ca_mover.py`는 `--hold` 하나만 더했다.

## 4. 결과 (12-14 새벽, 창 2) — 끝나지 않음: 1판 합격, 2판 불합격, 3 ~ 7판 못 돌림

빌드 `~/gg_build/r1214/release/src` = `4dd5aec36`(merge_check ca 판이 만든 것, `.built_head` 같음), 도메인 88, `FH4_CLEAN_AVOID=on`, `CA_WHEEL=real`, R0 PASS(두 시도 모두).

### 4.1 첫 시도 (`~/gz_runs/r1214/final_h4_4dd5aec36`, 01:54 ~ 02:05) — 도구 결함으로 멈춤

- 1판(장애물 없음): 판정 rc 4. 원인 둘 다 도구였다.
  - `ctl_probe.py`가 `KeyError: 'controller_plugins'`로 죽어 goal controller를 확인하지 못했다(설정 "probe unread"). rclcpp 파라미터 서비스는 물은 이름 가운데 하나라도 선언되지 않았으면 빈 답을 주는데(청소 로봇에는 A3g 블록이 없고, Nav2는 플러그인 값을 configure 때 선언), 탐침이 그 답을 그대로 읽었다.
  - `all_robots_idle_end` False: 판은 청소 로봇의 `CLEAN_LAPS_END`(360.212 s) 순간 끝나는데 `robots.csv` 마지막 pode3 줄은 그보다 0.156 s 앞의 MOVING이었다.
  - 고친 판정기로 다시 보면 판 항목 9개 모두 True, 설정 "probe unread"만 남아 판정 못 함.
- 2판: 같은 탐침 KeyError → "같은 도구 실패 두 번"(사용자 12-13 18:30 지시)이라 02:05:48에 묶음을 멈췄다.
- 고침: `6aa0514ab`(탐침은 controller_plugins를 먼저 읽고 goal이 있을 때만 블록 값을 물음, 모자란 답은 2 s마다 다시 물음, 마감 300 s 뒤 "못 읽음"; 판정기는 청소 로봇 끝 사건 예외), `912ed1afd`(Codex 1회차 [확정] 둘: 판 끝을 사건 기록까지 넣어 잡음, 끝 사건이 그 로봇의 마지막 사건이고 마지막 줄 뒤 5 s 안). Codex 2회차 결함 없음. 시험 26개.
  - **느슨해진 잣대:** `all_robots_idle_end`에서 청소 로봇만, 마지막 줄이 IDLE이 아니어도 위 조건의 `CLEAN_LAPS_END`가 있으면 IDLE로 본다(근거를 `idle_by`에 적음). 까닭: 판이 그 사건 순간 끝나 IDLE 줄을 기록할 틈이 없다.
  - 고치지 않은 Codex 지적: 탐침 한 번 묻기(최대 15 s)만큼 마감을 넘길 수 있음(시험으로 한계 고정), `vx_max` 빈 값(기록만 하는 값).

### 4.2 둘째 시도 (`~/gz_runs/r1214/final_h4_4dd5aec36_b`, 02:10 ~ 02:36)

| 판 | 결과 | 숫자 |
|---|---|---|
| 1_on 장애물 없음 | **합격**(rc 0, 최종 판정기 `912ed1afd`로 다시 봐도 합격, `fh4_final_judge.json`) | 출고 8/8, 접촉 0, pode_fsm 죽음 0, CLEAN_STUCK 0, 모두 IDLE(pode3는 `CLEAN_LAPS_END` 361.508 s), DOCK_FRONT 0, D2 · D3 통과(도킹 W 8 · O 8, 실패 0, x 최대 3.4 cm), 탐침 ok(7.5 s, 운반 A3g · 청소 A3g 없음 · 길 유지 없는 트리), AMCL 실물 값 3대 일치, 바퀴 real, rtf 1.0. 기록만: 판 361.6 s, 청소 O_IN 앞 106.7 s, Q2 만남 틈 0.1995 m, 판 전체 최소 틈 0.0911 m, **벽 · 진열대 최소 틈 −2.3 mm**(2.3절 기록 항목), 청소 한 바퀴 14/14줄 · 덮은 비율 0.910 |
| 2_on 장애물 없음 | **불합격**(판 전 기준: 출고 8/8 아님, 격리 2). 판정기는 돌지 못함(아래) | pode1이 W에 도킹(31.7 s, 오차 x 3.1 cm · y −9.5 cm, 다른 판은 y −3 ~ −5 cm) → 44.96 s 운반 로봇끼리 0.093 m(1판은 0.205 m) → pode2 W `DOCK_FAILED` 3번 → 61.1 s `ROBOT_ISOLATED`, pode1 O `DOCK_FAILED` 3번 → 69.4 s `ROBOT_ISOLATED` → `NO_ROBOT_AVAILABLE`. 묶인 주문 1(1판 8), 도킹 성공 1(1판 16). 청소 로봇은 400.8 s에 한 바퀴 끝(11/14줄, 줄 9 · 10 · 11은 "Q1을 pode2가 쥠"으로 건너뜀). 원인은 확인 못 함([추측]: 가까이 붙으며 자세가 흐트러짐, bag `2_on/bag`) |
| 3_on ~ 7_on | **못 돌림** | 아래 사고 |

장면 판정(2.5절): 장애물 없는 장면은 2판 불합격으로 **불합격**. 카트 장면(4 · 5판) · 도킹 미리 보기(6 · 7판)는 **판정 못 함**(돌지 않음).

**사고(02:2x ~ 02:36):** 2판이 격리 뒤 시나리오 상한(1800 s)까지 서 있는 동안 `gz sim`이 12 GB까지 커졌고(시뮬 약 1000 s), Windows 메모리가 모자라 Claude Code가 묶음을 띄운 Windows 쪽 셸을 껐다("메모리가 다시 모자랄 수 있으니 요청받기 전에는 다시 시작하지 말 것"). 창 2가 02:36에 2판 `run_fh4.sh`에 TERM을 보내 Gazebo를 내렸고(결과는 이미 정해짐), 그 뒤 묶음(`fh4_batch.sh`)도 기록 없이 끝났다(표준 출력을 받던 셸이 없어 쓰기에서 죽은 것으로 봄, [추측]). 안내에 따라 묶음을 다시 띄우지 않았다. 2판 폴더에는 판 끝 파일(`robots.csv` · `events.csv` · `summary.json`)이 없다.

### 4.3 이어 할 것 (학원 또는 다음 집 판)

- 3 ~ 7판(**집 PC에서만**: 판 폴더 `final_h4_4dd5aec36_b`는 집 PC WSL에만 있다. 다른 PC에서는 그 PC의 빌드와 환경으로 1 ~ 7판을 새 폴더에 다시 돌린다. 그때 `KIT`(키트 R0 스크립트 폴더)와 `W6_ENV`(ROS · 의존 꾸러미 환경 파일)를 그 PC 경로로 주고, 키트 `r0_profile.sh` 15행의 `w6_env.sh` 경로도 그 PC에 맞춘다): 같은 빌드(`4dd5aec36`)로 `FH4_ROOT=~/gz_runs/r1214/final_h4_4dd5aec36_b FH4_CLEAN_AVOID=on bash fh4_batch.sh 4dd5aec36 3 7`(이어 돌기는 같은 커밋 · 같은 clean_avoid 기대인지 확인한다). 장애물 없는 장면은 이미 불합격이므로, 2판을 다시 돌린다면 기록에 "다시 돈 판"으로 따로 적는다.
- 2판 도킹 실패 원인: bag(`2_on/bag`)에서 44 ~ 70 s의 두 운반 로봇 참 자세 · AMCL 자세 · 도킹 대역 응답을 본다.
- 묶음은 Windows 셸 없이 WSL 안에서 `nohup`/`setsid`로 띄우고, 판 하나가 상한까지 서 있으면 메모리를 먼저 본다(Gazebo가 시뮬 1000 s에 12 GB).
