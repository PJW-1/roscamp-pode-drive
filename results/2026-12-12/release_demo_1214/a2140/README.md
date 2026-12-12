# A: ② R5 멈춤 · R6 CLEAN_STUCK 원인 (사용자 12-12 21:40 지시 A, 기록만, Gazebo 없음)

판 기록과 코드만 읽었다. 분석은 서브에이전트 둘이 하고, 핵심 주장은 창 2가 다시 확인했다(아래 "창 2 다시 확인"). `[확인]`은 기록 줄 · 코드 줄 · 다시 돈 결과로 보인 것, `[추측]`은 그렇지 않은 것이다. 스크립트와 출력은 이 폴더의 `r5/` · `r6/`에 있다.

## 1. R5 멈춤 (회귀 `gz_b1/g4/run1`, 코드 `823741704`)

### 한 줄
시뮬 도크 대역이 로봇을 W로 옮기지 않아 pode1이 W_F 근처, WORK 도크 keepout 띠 안에 섰다. 거기서 O_IN 우회 출구(Nav2 NavFn 계획)를 받았고 NavFn이 8번 길을 못 짰다. 유력한 설명은 AMCL y가 0.4141이라 NavFn 시작 칸이 사방이 keepout인 칸이 된 것이다(마스크 · Nav2 소스 · 같은 빌드 다른 판의 costmap으로 받친 추측. R5 당시 pode1 costmap 기록은 없다). 같은 바탕의 H4 세 판은 WORK에서 나갈 때 모두 계획기를 쓰지 않는 길(`base to O_X`, FollowPath)이었다. R5 멈춤의 기제(도크 대역, keepout, NavFn, 막힘 표시)에 닿는 파일은 두 트리 사이에 바뀌지 않았고, 다른 커밋이 교통 시각을 간접적으로 바꿨을 가능성은 배제하지 못한다.

### 확인한 것
1. **도킹 끝 자세 [확인]:** pode1 실제 위치 (1.8221, 0.4226, yaw −0.161 rad)(`recovery_probe.csv` 2행), AMCL (1.8269, 0.4141). W (1.887, 0.495) 대비 (−6.5, −7.2) cm(`launch.log` "dock WORK ok (-6.5, -7.2) cm"), W_F (1.83, 0.465) 대비 (−0.8, −4.2) cm. 시뮬 도크 대역은 로봇을 움직이지 않고 실제 위치를 W와 견주기만 하며, 거리 0.15 m 안이면 성공이다. 방향 오차는 재지 않고 늘 0을 적는다(`sim/fleet_gz_sim/fleet_gz_sim/dock_stand_in.py` `dock_outcome`, "레인 지도에는 도크 방향이 없어서 방향 오차는 재지 않는다(0)"). 그래서 `dock_front` 켬에서는 로봇이 W가 아니라 W_F 근처에 선 채 "도킹"이 끝난다.
2. **지시 [확인]:** `ORDER_SENT pode1-14: base to O_IN, horizon to O_F`. OUTBOUND가 바빠 O_IN 대기로 가는 길이고, 첫 구간 W → M_E는 Nav2 goal(leave_dock)이다. `pode1.planner_server`가 `GridBased plugin failed to plan from (1.83, 0.41) to (1.65, 0.55)`를 8번 냈다(`launch.log`, `grep -c "failed to plan"` = 8).
3. **keepout 마스크 [확인]:** x 1.80 ~ 1.86에서 y 0.43 아래 줄은 keepout(값 0), 0.43부터는 비어 있다(값 254). `r5/mask_rows.txt`. 실물 키트 `tools/real_pode/maps/arena_v7_keepout.pgm`은 시뮬 것과 md5가 같다(`0868e1b7…`). 같은 빌드 판 `gz_b1/h4/1_on`의 bag에서 pode2 global costmap도 x 1.76 ~ 1.90 · y 0.33 ~ 0.42 줄이 치명(100)이고, 정적 지도 · 팽창은 그 줄을 막지 않는다(서브에이전트 `r5/bag.py`, 창 2는 다시 돌지 않음).
4. **NavFn 시작 칸:** [확인, Nav2 jazzy `navfn_planner.cpp`를 서브에이전트가 읽음, 설치된 정확한 판은 대조하지 않음] 시작 위치를 `std::round`로 칸에 맞추고 그 칸 하나만 비운다. [추측] y 0.4141 → round((0.4141 + 0.15) / 0.01) = 56번 줄이고, 마스크로는 이웃 55 · 57번 줄이 모두 keepout이라 갇힌다. 마스크로는 y ≥ 0.415면 57번 줄이 되고 바로 위 58번 줄(빈칸)과 이어진다. R5 당시 실제 costmap과 계획에 쓴 TF 자세는 기록이 없어 이 계산을 판 기록으로 확인하지는 못했다. 같은 빌드 `h4/1_on`에서 pode2가 y 0.4179에서 O_IN 출구를 받았을 때는 계획 첫 점이 (1.830, 0.420), 다음 점이 (1.820, 0.430)으로 성공했다.
5. **그 뒤 [확인]:** 8번 실패 → RECOVERING → BLOCKED. 관제가 Q1→W, Q1→W_F, W_F→M_E, W→W_X, W→M_E를 (1.91, 0.41)에서 막힘으로 표시했고, 계획기가 필요 없는 출구 W→W_X까지 막혔다. W로 물러나기는 위치를 바꾸지 못했고, `BLOCK_CONFIRMED ... still blocked`가 5 s마다 판 한도(약 1078 s)까지 이어졌다.
6. **f2e2149a4 세 판과 다른 점 [확인]:** 세 판의 WORK 도킹 24번 모두 다음 지시가 `base to O_X`(FollowPath, 계획기 안 씀)였다(`r5/dockpose_f2e.txt`, 창 2가 다시 돔). 참고로 다음 지시 직전 `robots.csv` 보고 위치(최대 2 Hz, 계획에 쓰는 TF 자세와 같다는 보장은 없음)의 y는 0.4151 ~ 0.4452였다. H4 장면은 운반 로봇이 둘이라 OUTBOUND가 바빠 O_IN으로 도는 일이 없었고, R5(G4)는 운반 셋이라 그 일이 생겼다.
7. **트리 차이 [확인]:** `git log --oneline f2e2149a4..823741704` 37개(release 쪽 병합, 852ccde26 · 54906680d, 청소 붙어 서기 · plan_keep 끄기 231a7d61a · 607cf10fb · 265698777 · 4af6ae9ad · c155e4c3a, 주행 고침 eeac89244 · 7784dae3d · 26e9a31ea · 4b11391e7 · e7fbee578, 실물 프로필 da6927333 · 3a75a2f1c 등, 모서리 원호 dfccbabc1 · 95590d6e8), `823741704..f2e2149a4`는 병합 커밋 9개. `git diff --stat f2e2149a4 823741704 -- sim pode/pode_nav_config pode/pode_peer_obstacles pc/fleet_core pode/pode_fsm`에서 도크 대역 `dock_stand_in.py`, `keepout.py`, `fleet_map_v7.yaml`, `keepout.yaml`, `nav2_params.yaml`, `pode_peer_obstacles`, 막힘 표시 코드는 바뀌지 않았다. 바뀐 것은 `stand_in_node.py`(plan_keep_skip) · `gz.launch.py`(cleaner_plan_keep) · `nav2.launch.py`(goal_controller, 기본 꺼짐) · 시연 블록 · 청소 코드뿐이다. R5 멈춤의 기제에 직접 닿는 커밋은 없다. 청소 · 붙어 서기 · 주행 커밋이 로봇 움직임과 교통 시각을 간접적으로 바꿨을 가능성은 배제하지 못한다 [추측].

### 추측
- W_F보다 약 4 cm 남쪽에 서는 것은 Nav2 도착 허용치(`nav2_params.yaml:100` `xy_goal_tolerance: 0.05`) 때문으로 본다. dock_front 판 모두에서 같은 모양이다.
- 막힘 점 (1.91, 0.41)은 pode1 local costmap에서 앞쪽 가장 가까운 치명 칸으로 본다. 그 자리에 실제로 무엇이 있었는지, 어느 로봇이 CheckClear에 BLOCKED로 답했는지는 기록이 없다(R5에는 bag도 events.csv도 없다).
- 회귀 `gz_b1/h4/1_on`의 계획 실패 1건((1.73, 0.34) → Q2)도 같은 원리로 본다(넓힌 WORK_DOCK keepout 남서 모서리 안).

### 실물 설정(`dock_front: false`)에서
- [확인, 시뮬] 옛 후보 `09793918e`(`dock_front` 없음) R5에서는 로봇이 work_in 길로 W까지 가서 W보다 약 4 cm 짧게 섰다. 떠날 때 y 0.4416 ~ 0.4579(59 ~ 61번 줄)로 열린 칸 안이었고, O_IN 출구도 성공했다. 문턱 0.415까지 2.7 cm 넘게 남는다.
- [추측] 실물은 `dock_front: false` + PC 도크 대역(`dock_wait`, 로봇을 움직이지 않음)이라 로봇이 스스로 W까지 간다. R5를 멈춘 원인(W_F 근처에 선 채 도킹이 끝남)은 실물 설정에 없다. 다만 keepout 띠와 NavFn 시작 칸 규칙은 실물에도 같다(마스크 md5 같음). 로봇이 W 근처 keepout 띠 안(y < 0.43)에 선 채 O_IN 우회 출구를 받으면 같은 식으로 갇힐 수 있다(실제 costmap, 시작 x, 설치된 Nav2에 달림). 실물 AMCL 오차가 3 cm를 넘는지, 실물 도킹이 짧게 끝나는 경우가 있는지는 기록이 없다.
- [확인, 코드] 막힘 표시가 계획기가 필요 없는 출구 W→W_X까지 닫아 출구가 모두 사라지는 관제 동작은 `dock_front`와 상관없이 남는다.
- 0.12의 `r5df0` 두 판이 이것을 Gazebo에서 본다.

## 2. R6 1판 CLEAN_STUCK 2번 (회귀 `gz_b1/h4/1_on`, 코드 `823741704`)

### 한 줄
두 번 모두 청소 로봇이 집(P-1)에서 먼 곳에서 "운반 로봇에게 비킬 곳이 없어 집으로" 가려 했는데, 집 다리가 운반 로봇의 길 · base · 쥔 지점(E-2)과 겹쳐 5 s 넘게 허락되지 않았다. 붙어 서기 고침(`265698777`, `231a7d61a` 묶음)은 이 판의 기록된 입력을 다시 돌렸을 때 관제 출력을 하나도 바꾸지 않았고, 같은 모양이 동기화 전 트리 · 청소 로봇 plan_keep 끔 판에서도 났다. 운반 로봇 타이밍 문제다.

### 확인한 것
1. **CLEAN_STUCK을 내는 곳 [확인]:** `pc/fleet_core/fleet_core/traffic/zone/cleaning.py:1257-1266` `_clean_note_stuck`(`clean_stuck_s` 5.0). 집 다리가 5 s 동안 `_clean_conflict`(`:675-711`)를 통과하지 못하면 난다. 거절 이유 줄: `:685` 쥔 지점, `:690` 옆에 섬, `:695` base를 떠나지 않음, `:697` base가 가까이 지남, `:706` 길을 떠나지 않음.
2. **재생 [확인]:** 서브에이전트가 `tools/replay.py`로 `fleet_record.jsonl`을 `823741704` 코드에 다시 돌려 거절 이유를 찍었다. `replay same: True line 0 inputs 11524`(`r6/out_run1.txt`)라 재구성이 기록과 같다.
3. **STUCK 1(이벤트 237.956 s) [확인, 재생]:** pode3는 남쪽 통로 동쪽 끝 (1.499, 0.128)에서 line 11을 하다가 P-2에서 Q2를 기다리는 pode1에게 비킬 곳이 없어 `CLEAN_HOME`(233.724 s)을 냈다. 집 다리는 pode1이 쥔 E-2 · E-3을 피해 가운데 진열대 틈 → y 0.537 → E-1로 도는 길이었고, pode1이 Q2로 가는 길과 겹쳤다. 거절 이유가 "pode1의 길" → "pode1의 base" → "pode1이 옆에 섬" → "E-2를 pode2가 쥠"(pode2가 O_OUT → E-2 → P-2로 옴) → … 으로 바뀌다가 252.6 s에 통과했다. STUCK 순간: pode1 (0.531, 0.456) E-3 · Q2 쥠, pode2 (0.315, 0.846) O_F · O · O_OUT · E-2 · P-2 쥠, pode3 (1.289, 0.164) GAP_S 쥠. pode3는 약 16 s 서 있었고 273.4 s에 집에 닿았다.
4. **STUCK 2(이벤트 310.412 s) [확인, 재생]:** pode3는 E-2와 E-3 사이 북쪽 (0.522, 0.371)에 서 있었고, 305.67 s에 pode1이 P-2로 가는 지시(O → O_OUT → E-2 → P-2)를 받자 `CLEAN_HOME`을 냈다. 집 다리는 E-1 · E-2 · E-3을 지나는 곧은 길이었는데, pode3에서 E-2까지 0.193 m · E-3까지 0.176 m로 둘 다 0.23 m보다 가까워 "서 있는 자리나 끝 구간 옆 지점은 돌아갈 수 없다"(`cleaning.py` `_home_leg` 안 주석) 규칙에 걸려 돌아가는 길을 못 만들었다. 305.4 ~ 325.7 s의 거절은 모두 "E-2 is held by pode1"이었다. pode3는 약 24 s 섰다가 328.65 s에 pode2에게 비켜 (0.617, 0.568)로 갔고, 그 뒤 333.9 ~ 340.4 s에는 "pode2's base passes near" · "pode2 stands near"로 다시 거절되었다. 집 다리는 343.6 s에 허락되었고, 357.3 s에 집에 닿았다(`r6/out_run1.txt` 36 ~ 53행).
5. **판정 [확인]:** `judge_one.jsonl`에서 떨어진 항목은 `clean_stuck_sum_0` 하나다. 출고 8/8, 접촉 0(최소 틈 0.063 m).
6. **붙어 서기 고침 [확인, 창 2가 다시 돔, 기록된 입력에 한정]:** 같은 기록을 `tuck.turn_gap`을 켠 채 · 끈 채(늘 무한대) 재생해도 둘 다 `same: True`였고, `turn_gap`은 판 전체에서 1번 불렸다(`r6/noturn_run1_out.txt`). 고침이 없는 실제 주행에서 로봇 위치와 그 뒤 입력이 같았을지는 이것으로 알 수 없다. `git diff --stat 823741704^1 823741704 -- pc/fleet_core/fleet_core`는 `tuck.py`(67줄 더함) 하나다.
7. **동기화와 상관없음 [확인, 재생]:** 창 1 붙어 서기 판 5(`a56a91a0e`, 동기화 전 트리, P-1 y 0.10, `DOCK_FRONT` 0회, 청소 로봇 plan_keep 끔)의 CLEAN_STUCK(210.5 s)도 같은 모양이다. pode3가 남쪽 통로 (1.032, 0.132)에서 집 다리가 같은 틈 → y 0.537 우회였고, 거절 이유가 운반 로봇의 base · 옆에 섬 · E-2 쥠으로 바뀌다 224.3 s에 통과했다(약 18 s, `r6/out_tuck5.txt`, `same: True`).
8. **멈춤이 없던 판 [확인]:** 동기화 H4 세 판 · 회귀 R6 2판 · R6 1판의 앞 두 번은 `CLEAN_HOME`이 E-1 바로 옆(x 0.14 ~ 0.18)에서 나 바로 통과했다.

### 추측
- 원인은 운반 로봇 타이밍이고, 원래 있던 두 제약(집 우회로가 운반 로봇 길과 같음, E-2 · E-3 옆에서는 돌아갈 수 없음)이 그 타이밍에 걸린 것이다. 동기화의 도크 앞 자리가 E-2를 쥐는 시간을 늘렸는지는 표본이 하나씩이라 정하지 못했다(R6 STUCK 2 약 24 s, 붙어 서기 판 5 약 17 s).

### 실물 설정(청소 로봇 `plan_keep` 끔)에서
- [확인, 코드] `grep -rn plan_keep pc/fleet_core/fleet_core`가 0줄이다. 관제의 거절 조건과 우회 규칙은 plan_keep 값을 읽지 않는다. 주행과 입력 시각을 통한 간접 영향은 배제하지 못한다.
- [확인, Gazebo] plan_keep 끈 붙어 서기 판 5에서 같은 모양이 한 번 났다.
- [추측] 실물에서도 청소 로봇이 집에서 먼 곳에서 집으로 가려 할 때 운반 로봇이 P-2 · E-2를 드나들면 서는 일이 생길 수 있다. Gazebo에서는 16 ~ 24 s 섰고 두 번 모두 접촉 없이 스스로 풀렸다. 실물에서 얼마나 오래, 얼마나 자주 설지는 모른다.
- 0.12의 `r6pk0` 두 판이 이것을 Gazebo에서 본다(판정 항목 `CLEAN_STUCK` 0은 0.9 그대로).

## 창 2 다시 확인 (12-12 21:4x ~ 21:5x)
- `recovery_probe.csv` 2행, `launch.log`의 도킹 · 지시 · 계획 실패 줄과 개수(8).
- keepout 마스크 줄(`r5/mask_rows.txt`)과 실물 · 시뮬 마스크 md5.
- `r5/dp.sh`로 f2e2149a4 세 판의 WORK 출구 표(`r5/dockpose_f2e.txt`).
- `r6/noturn.py`를 켬 · 끔으로 다시 돎(`same: True` 둘).
- `cleaning.py:1257-1266`, `dock_stand_in.py` `dock_outcome`, `nav2_params.yaml:100`, `plan_keep` grep 0줄, `823741704^1..823741704` fleet_core diff.
- Codex 검토(한 번, 21:5x): 지적 7건을 반영했다(R5 원인을 유력한 추측으로 낮춤, 보고 위치와 TF 자세 구분, 트리 차이의 간접 영향, R6 STUCK 2 허락 시각 343.6 s, 재생 결과는 기록된 입력에 한정, plan_keep 간접 영향, 실물 시간 미확인).
- 다시 보지 않은 것: Nav2 소스의 `std::round`(서브에이전트가 GitHub에서 읽음), bag의 costmap 값(`r5/bag.py`), 재생 출력의 거절 이유 줄 하나하나.
