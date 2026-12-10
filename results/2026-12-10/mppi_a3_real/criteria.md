# MPPI(A3f · A3e) · 라티스 실물 4칸 판정 기준 (2026-12-10, 판 전에 고정)

이 파일은 판을 돌리기 전에 커밋한다. 판 뒤에 문턱이나 정의를 바꾸지 않는다. 계획 · 시뮬과 다른 점은 `docs/mppi_a3_real_plan_2026-12-10.md`, 명령은 실행서(`docs/real-runbook-2026-12-10` 브랜치 `docs/real_runbook_2026-12-10.md` 7.5절)에 있다.

## 12-10 저녁 사용자 결정 (판 전)

- **controller는 A3f다(A3e 아님).** A3f는 시뮬 V4s_hall 회전 평균 하나만 미달이었다(7.93 s, 한도 6.65 s = RPP 5.65 + 1.0).
  - MPPI 세션 분석: 10판 가운데 7판에서, 출발 직후 keeper가 틈 길을 "막힘"(`blocked`)으로 보고 남쪽 긴 길로 돌아갔다. 같은 길끼리 견주면 A3e와 거의 같다(짧은 길 5.2 s, 긴 길 9.1 s).
  - V4s_wide(3.22 s)와 V4s_two(3.46 s)에서는 A3f의 회전이 가장 짧았다. 회전 가속 3.2는 RPP와 같은 값이다.
  - **예외로 적는다:** "시뮬 hall 회전 항목 미달(길 선택 차이), 사용자 판단으로 실물 확인(A3f)". 판정 기준은 바꾸지 않는다.
- **오늘 도는 칸은 mppi_navfn(A3f) → rpp_navfn 둘뿐이다.** 칸마다 따로 띄운다(`CELLS=mppi_navfn`, 뒤에 `CELLS=rpp_navfn`). 순서는 사용자 결정(12-10 18:1x)으로 MPPI 칸을 먼저 돈다. 회전 한도(4번)의 RPP 값은 뒤에 도는 rpp_navfn 칸에서 가져온다. rpp_navfn 칸은 사용자가 시작하라고 할 때 돈다. 라티스 칸 둘은 돌지 않는다. 라티스 4차가 미달이어서(M_E → Q2 5판 가운데 1판이 진열대 모서리에 닿음) 라티스는 시연에서 빠졌다.
- **최종 규칙:**
  - 실물에서 mppi_navfn(A3f)이 아래 판정의 통과를 채우면, 시연은 MPPI(A3f) + NavFn으로 확정한다.
  - 못 채우면(미달 또는 판정 못 함), 시연은 RPP + NavFn으로 확정한다.
- **경기장 조건:** 카트 말고 정적 장애물이 3개쯤 있다. 지도에는 넣지 않았고, 로봇이 라이다로 보고 피한다(사용자 12-10 18:1x). 자리는 판 bag의 scan · costmap으로 남긴다. 판정 기준은 그대로다(카트 다리가 카트 옆이 아닌 통로로 돌면 판정 못 함).
- **장애물 배치(사용자 결정 12-10 18:3x, 앞 줄의 정적 장애물 · 아래 카트 자리를 대신함):** 카트를 포함한 장애물 3개를 사용자가 원하는 곳에 두고, mppi_navfn과 rpp_navfn 내내 옮기지 않는다. 카트 자리는 고정하지 않는다. 지도에는 넣지 않고 로봇이 라이다로 보고 피한다.
  - 그래서 12-10 판에는 "카트 다리가 카트 옆 통과가 아니면 판정 못 함" 조건과 "카트까지 몸 최소 거리" 기록을 쓰지 않는다. 나머지 판정(1 ~ 5, 장면마다, 접촉은 사용자 눈, 그 밖의 판정 못 함 조건)은 그대로다.
  - "카트 장면"은 이름만 남고 E-3 → Q2 다리 3구간이다. 장애물 자리는 판 bag의 scan · costmap으로 남긴다.
  - 사용자가 판 직전에 놓는다. 스택이 IDLE이 된 뒤 사용자가 놓았다고 하면 그때 첫 goal을 보낸다(`WAIT_GO=1`).
- **bag 더함(기록만):** 전역 · 지역 costmap(`costmap`, `costmap_updates`, `BAG_COSTMAP=1`). scan은 원래 기본 토픽이다. 이것 때문에 토픽이 빠지거나 판이 느려지면 다음 판부터 costmap만 뺀다.
- **판마다 요약에 함께 적는 것(판정 밖):** 구간마다 keeper가 길을 바꿨는지, 특히 출발 직후에 바꿨는지다. 정의는 아래 "기록만"에 있다.

## 칸과 쓰는 controller · 계획기

| 칸 | controller | 전역 계획기 | 판정 | 돌리는 조건 |
|---|---|---|---|---|
| rpp_navfn | RPP(`FollowPathGoal`) | NavFn | 비교 기준(판정 안 함) | 다른 칸을 돌릴 때 함께(같은 배포에서). 12-10은 mppi_navfn 뒤 |
| mppi_navfn | A3f 또는 A3e(아래) | NavFn | 판정 | 아래 MPPI 조건 |
| rpp_lattice | RPP | Lattice `lattice_r005_noae_pad001` | 판정 | 라티스 4차(RPP) 시뮬이 통과일 때만. **12-10: 돌지 않음(라티스 4차 미달)** |
| mppi_lattice | A3f 또는 A3e | Lattice `lattice_r005_noae_pad001` | 판정 | MPPI(A3f) + 라티스 합친 시뮬 확인이 통과일 때만. **12-10: 돌지 않음(합친 확인 안 돎)** |

- **MPPI controller(사용자 지시 12-10 오후):**
  - 기본 **A3f** = `FollowPathMPPI_G_settle_A3_e_f`. A3e에 RotationShim `max_angular_accel` 2.0 → 3.2(RPP와 같은 값)를 더한 것이다. A3f가 시뮬 세 장면(V4s_wide · V4s_two · V4s_hall)을 모두 통과하면 A3f로 돈다.
  - 예비 **A3e** = `FollowPathMPPI_G_settle_A3_e`. A3에 RotationShim `angular_disengage_threshold` 0.20을 더한 것이다. A3f가 떨어지면 사용자가 A3e로 실물 확인을 할지 정한다. 그때 A3e는 "시뮬 hall 회전 미달, 사용자 결정으로 실물 확인"으로 적는다.
  - **A3에서 바꾼 까닭:** A3는 V4s_two에서 10 s 멈춤 1판으로 미달이었다. A3d(풀림 문턱 0.15)는 V4s_wide 회전에서 미달이었다. A3e(0.20)는 V4s_wide · V4s_two를 통과했고, V4s_hall에서 회전이 한도보다 0.30 s 길어 미달이었다(나머지 넷은 채움). A3f는 그 회전을 줄이려고 회전 가속을 RPP와 같게 올린 것이다.
  - 블록 값은 `exp/mppi-v2-2026-12-09` `102fa341`의 `sim/fleet_gz_sim/nav_overrides/mppi_v2_V4s_ef.yaml`에서 그대로 옮겼다(`pode/pode_nav_config/params/mppi_a3.yaml`).
- **라티스 후보 `lattice_r005_noae_pad001`:** 최소 회전 반지름 0.05 m 조각(`params/lattice/diff_r005_res0025.json`), 해석적 확장 끔, 전역 costmap 몸 모양 다각형(local과 같은 14점), 전역 padding 0.01 m다. 명령은 `PLANNER=lattice LATTICE_PRIM=r005 LATTICE_AE=off GLOBAL_FOOTPRINT=poly GLOBAL_PAD=0.01`이다.
- 로봇 pode2, 코드 `exp/mppi-a3-real-2026-12-10`(배포한 커밋은 `SOURCE_COMMIT`과 `kit_check.sh` "같음"으로 적는다), 속도 0.12 m/s, ROS 도메인 6.

## 다리와 순서

- **왕복 장면:** O_OUT (0.18, 0.62) ↔ E-3 (0.64, 0.24, 북쪽). 12-03 실물 MPPI 판 `1203_g`와 같은 두 점이다.
- **카트 장면:** E-3 (0.64, 0.24) → Q2 (1.66, 0.15, 동쪽). 남쪽 통로에서 카트 옆을 지나는 Nav2 다리다.
- **시연 카트(0.12 × 0.10 × 0.25 m) 자리, map 좌표:** x 0.799 ~ 0.919, y 0.264 ~ 0.364, 가운데 (0.859, 0.314).
  - 0.12 m 면을 x 방향으로 두고, 남쪽 서쪽 진열대(W, x 0.704 ~ 1.014)의 남쪽 면(y 0.364)에 붙인다. 진열대 양 끝에서 0.095 m씩 안쪽이다.
  - 카트 옆 틈은 카트 남쪽 면(y 0.264)부터 남쪽 벽(y 0, 지도 기준인 단차 면)까지 0.264 m다(0.23 m 이상). 카트 북쪽은 진열대에 붙어 틈이 없다.
  - 사전 확인(근사, `precheck/navfn_precheck.md`): 카트를 지도에 칠하고 NavFn 계획을 뽑았다. 두 방향 모두 카트 남쪽 틈으로 지나가고, 다른 통로로 돌지 않는다. 틈 병목 비용은 110(253 미만)이다. Lattice로는 사전 확인하지 않았다.
- **한 묶음(칸의 controller C):**
  1. C로 O_OUT → E-3(왕복)
  2. C로 E-3 → Q2(카트)
  3. RPP로 Q2 → E-3(되돌아오기, 판정 밖)
  4. C로 E-3 → O_OUT(왕복)
- **칸마다 묶음 3개:** 왕복 6구간과 카트 3구간이다.
- **칸 순서(사용자 지시):** rpp_navfn → mppi_navfn → rpp_lattice → mppi_lattice. 앞서 적었던 ABBA 순서는 이 칸 순서로 바꿨다. 12-10에는 사용자 결정으로 mppi_navfn → rpp_navfn이다(위 12-10 저녁 결정).
- **그 밖의 진행:**
  - 계획기마다 스택을 한 번 띄운다(NavFn 칸 둘, Lattice 칸 둘). launch마다 처음 자리 잡기(P-1 → O_OUT)는 RPP로 하고 세지 않는다.
  - 네 칸을 한 번에 돌면, NavFn 칸 뒤에 RPP로 P-1로 돌아가(세지 않음) 스택을 내리고 Lattice로 다시 띄운다.
  - controller는 로봇이 멈춘 동안 `/pode2/controller_selector`로 고른다.
  - 칸마다 첫 구간 전에, 실제로 들어간 controller · 계획기 플러그인 · padding · 조각 파일을 파라미터로 읽어 확인한다. 하나라도 다르면 멈춘다(`runs/params_<TAG>.csv`).
  - 스크립트는 `scripts/run_a3.sh`(`MPPI_A3=f|e`, `CELLS=navfn|lattice|all` 또는 칸 하나, DRY 시험 `scripts/test_run_a3.py`)다. 조건을 채우지 못한 칸은 돌지 않는다.

## 판정 (판정 칸마다)

`docs/mppi_v2_criteria_2026-12-09.md` 10.2절 시연 기준 다섯 개를 칸마다, 장면마다(왕복, 카트) 적용한다. 허용 오차는 없다.

1. **성공 전부:** 왕복 6/6, 카트 3/3. 성공은 Nav2 SUCCEEDED이고, 끝 자리(AMCL, map→odom∘odom)가 goal에서 0.10 m 안인 구간이다.
2. **접촉 0:** 사용자가 눈으로 본 접촉 수다. 몸이나 바퀴가 카트 · 진열대 · 벽에 닿으면 접촉이다. 라이다는 몸 옆 약 3 cm 안쪽을 못 재므로 라이다 값으로 세지 않는다. 사용자가 판 뒤에 알려 준 값(다리 번호와 함께)을 적는다.
3. **10 s 멈춤 0:** goal에서 0.10 m 밖에서 10 s 동안 위치(AMCL)가 0.05 m 미만 움직인 구간이다. `tools/nav_bench/shim_metrics.py`의 `stall_far`(v2 브랜치)와 같은 정의다.
4. **제자리 회전 시간 평균 ≤ 같은 장면 rpp_navfn 평균 + 1.0 s:** `turn_s`는 cmd_vel 명령이 \|v\| < 0.005 m/s이고 \|w\| ≥ 0.3 rad/s인 채로 이어진 시간이다(`tools/nav_bench/metrics.py` `time_split`과 같은 정의). 장면마다 구간 평균으로 견준다. RPP 값은 같은 배포에서 돈 rpp_navfn 칸의 값이다(앞이든 뒤든).
5. **지나침 평균 ≤ 15°:** `results/2026-12-02/mppi_pi4_real/analysis/handoff_classify.py`(v2 브랜치)를 구간 창으로 bag에 돌린 `overshoot_size`의 잰 넘김 평균이다. 그 칸의 잰 넘김이 0개면 그 장면의 5번은 모름이고, 통과로 치지 않는다.

- **통과:** 그 칸이 두 장면 모두 1 ~ 5를 채운다. 이때 "실물 <칸> 시연 기준 통과"로 적는다.
- **미달:** 하나라도 못 채운다. 어느 항목, 어느 장면인지 적는다. 본 실패(실패 구간 · 접촉 · 멈춤)는 모르는 값이 있어도 미달이다.
- **판정 못 함:** 아래 가운데 하나다. 판정 못 함은 통과로 치지 않는다. 본 실패(실패 구간 · 접촉 · 멈춤)가 있으면 판정 못 함이 아니라 미달이다.
  - 판정에 쓰는 구간 값(구간 창, 끝 자리, 멈춤, `turn_s`, 넘김)을 모르는 구간이 하나라도 있다. bag에 그 구간의 AMCL 자세(tf map→odom · odom), cmd_vel, navigate_to_pose 상태가 빠진 경우다. 모르는 구간을 빼고 남은 구간으로 평균을 내지 않는다.
  - 4번에 쓸 rpp_navfn 값이 없다(그 칸을 돌지 못했거나 값을 모를 때 포함).
  - 5번의 잰 넘김이 0개다.
  - 카트 다리 가운데 카트 옆 통과가 아닌 다리가 있다. 아래 정의를 쓴다.
- **카트 옆 통과(V4s_two 11.3절과 같은 정의, 띠만 남쪽):** 실제 궤적(AMCL 자세 표본)이 카트 x 범위(0.799 ~ 0.919)에 한쪽에서 들어와 반대쪽으로 나가고, 그 횡단 구간(들어온 점부터 나간 점 바로 앞까지)의 표본이 **모두** 남쪽 띠(y 0 ~ 0.364) 안인 다리다. 표본 하나가 x 범위를 건너뛰면, 그 앞뒤 두 표본이 띠 안이어야 한다. 카트 앞에서 멈춘 다리도 쓴 통로를 적는다.
- **A3g 거르기 판(12-10 20시 사용자 결정, 시뮬 전 실물 = 사용자 예외):** A3g = A3f + RotationShim `angular_dist_threshold` 0.25 → 0.5. 다른 값은 A3f 그대로이고 `angular_disengage_threshold` 0.20도 그대로다(블록 `FollowPathMPPI_G_settle_A3_e_f_g`, `MPPI_A3=g`). 까닭: 오늘 MPPI가 도중에 멈칫한 것은 shim이 새 경로마다 0.25 rad에서 다시 끼어든 탓으로 본다. 12-02 시뮬(옛 바탕)에서 0.5는 20판 동안 접촉 0이었다.
  - 판 구성은 오늘 판정 판과 같다: 같은 장애물 자리(사용자가 놓음), 같은 키트(c9defb04의 좁은 틈 costmap) + A3g 블록, `ORDER=abba`로 A3g와 RPP를 번갈아, 판정 기준도 오늘과 같다(접촉은 사용자 눈).
  - **거르기용이다. 시연은 RPP+NavFn 확정 그대로다.** A3g가 실물 기준을 채워도 바로 바꾸지 않는다. 월요일(12-14)에 2바퀴 이상 다시 확인해 통과하면 그때 바꾼다. 미달이면 MPPI는 시연 후보에서 닫는다.
  - 배터리가 50 %를 넘기 전에는 판을 시작하지 않는다.
- **한 바퀴씩만 더(12-10 20시 사용자 결정, 묶음 수 줄어듦 = 느슨해짐):** "값이 비슷하게 나올 것"이라 칸마다 3묶음 대신 한 번 더만 돈다. 첫 ABBA 판이 O_OUT에서 끝났으므로 `START=O_OUT`(그 자리, E-3에서 온 방향 2.4511 rad에서 띄우고 자리 잡기 구간을 뺌)으로 `ORDER=abba BLOCKS=1`(MPPI 1묶음 → RPP 1묶음)을 돈다. 판정 자료는 MPPI 2묶음(첫 판 1 + 이 판 1), RPP 1묶음이다. O_OUT 시작은 start_judge.py의 G11(P-1~P-3 자리만 앎)로 판정할 수 없어 G12만 센다.
- **온도 문턱 70 → 78 °C(12-10 20시 사용자 결정, 느슨해짐):** 첫 ABBA 판(`1210_navfn_a3f_abba`)은 MPPI 1묶음 뒤 칸 사이 온도 검사(70 °C)에서 멈췄다. 스택이 켜진 채 서 있으면 온도가 72 → 74.5 °C로 계속 올라 기다림이 끝날 수 없었다. 보드 CPU는 costmap 조정 전후가 같아(69.6 · 67.7 · 65.5 %) 원인이 아니다. 다시 도는 판은 `TEMP_MAX=78`로 시작 · 칸 사이 문턱을 78 °C로 둔다(Pi 4가 스스로 늦추는 80 °C 아래). 앞 판은 묶음이 모자라 판정에 쓰지 않는다.
- **두 칸 번갈아 돌기(12-10 19:5x 사용자 결정, 앞의 "mppi_navfn → rpp_navfn 따로 launch"를 바꿈):** 한 launch에서 `CELLS=navfn ORDER=abba BLOCKS=3`으로 묶음마다 순서를 바꾼다: MPPI · RPP · RPP · MPPI · MPPI · RPP. 배터리 · 온도가 판 동안 변해도 두 칸에 고르게 걸리게 하려는 것이다. 판정 기준과 칸별 묶음 수(3)는 그대로이고, 4번(회전 대 RPP)의 RPP 값은 같은 판의 rpp_navfn 묶음에서 가져온다. 판 시작 배터리 48 %대(실행서 기준 50 % 아래)는 사용자가 알고 시작했다.
- **좁은 틈 costmap 조정(12-10 19:2x 사용자 결정, 시뮬 없이 실물 바로):** 기본 주행 2회차에서 장애물과 벽 사이 19 cm 틈(실제 몸 여유 한쪽 약 2 cm)을 MPPI는 10 s 넘게 머뭇거리며 지났고 RPP는 "collision ahead"로 섰다. 바꾼 것: local costmap 칸 2.5 → 1.25 cm · 창 3 → 2 m(Nav2는 정수 m만 받음; 1.5 m는 controller_server가 뜨지 않아 3회차가 띄우기에서 멈춤), 전역 지도 arena_v7_a(2.5 cm) → arena_v7_a1(1 cm, 같은 진열대), 전역 발자국 12 cm 정사각형 → 실제 폭 11.2 cm 정사각형(여유 0.01 그대로, inscribed 0.07 → 0.066 m). 판정 기준은 그대로이고, 이 뒤 판정 칸은 MPPI · RPP 모두 이 설정으로 돈다. 그 앞 기본 주행 두 판은 참고 기록이다.
- **goal 응답이 없는 구간(재전송 뺌, 12-10 20시 사용자 결정):** 18:4x에 더했던 "받지 않은 goal 한 번 다시 보냄"은 드문 경합에서 goal이 두 번 나갈 수 있어(Codex 3회차 지적) 뺐다. goal 응답이 없으면 예전처럼 그 구간을 NO_RESULT로 적고 판을 멈춘다.
- **판이 중간에 끊긴 경우:** 한 구간이라도 SUCCEEDED가 아니면 스크립트가 멈추고, 뒤 칸은 돌지 않는다. 사용자가 접촉을 보고 Ctrl+C로 끊을 수도 있다.
  - 끊긴 칸이 판정 칸이면 그 칸은 미달이다.
  - 끊긴 칸이 rpp_navfn이면 판정 칸의 4번은 RPP 값이 없어 판정 못 함이다. 판정 칸이 이미 돌았고 본 실패(실패 구간 · 접촉 · 멈춤)가 있으면 그 칸은 미달이다. 판정 칸을 아직 돌지 않았으면 그 칸은 판정 못 함(돌지 않음)이다.
  - 돌지 않은 뒤 칸은 판정 못 함(돌지 않음)이다.
  - 다시 돌릴지는 사용자가 정한다.

## 기록만 (판정 밖)

- 구간 시간: `ros2 action send_goal` CLI 시간(12-03과 같음).
- 휘청임: 10.2절 정의(넘김 뒤 2.0 s 동안 명령 w의 부호가 바뀐 수).
- "Control loop missed its desired rate" 경고 수: launch 로그, 구간 창마다.
- 계산 시간: MPPI 블록 `compute_ms`의 p50 · p95 · 최대 · 50 ms 초과 수(`tools/mppi_timing/timing_report.py`).
- keeper가 길을 바꿈(판마다 요약에 적는다): `/pode2/plan_keep/decision` 판단 가운데 `took_new`가 참이고 `verdict`가 `blocked` · `shorter` · `silent` · `off` 가운데 하나인 판단이다. `same`(같은 길의 새 계획)과 `fresh`(새 goal이나 지킬 길이 없음)는 길을 바꾼 것이 아니므로 세지 않는다. 구간마다 그 수, 판단(`verdict`) · 까닭(`why`), goal을 보낸 뒤 걸린 시간을 적는다.
  - **출발 직후:** 그 구간 goal을 보낸 뒤, 로봇(AMCL)이 출발 자리에서 0.05 m 넘게 움직이기 전에 나온 바꿈이다. 시뮬 V4s_hall에서 본 경우(goal 뒤 1.1 ~ 2.1 s, 출발점에서 제자리 회전하는 동안 `blocked`)가 여기에 든다.
- 전역 경로 통로: 카트 다리마다 `/pode2/plan` · `/pode2/plan_kept`가 카트 x 범위에서 지나는 통로(남쪽 · 가운데)와 그것이 바뀐 횟수, 같은 창의 keeper 판단(`/pode2/plan_keep/decision`) 줄. 카트가 남쪽 통로에만 있어 전역 경로가 두 통로를 오가는지 보려는 것이다.
- 칸마다 확인한 파라미터: `runs/params_<TAG>.csv`(controller 목록, MPPI 블록 풀림 문턱 · 회전 가속, 트리, 계획기 플러그인, 조각 파일, 해석적 확장 길이, 전역 padding · 몸 모양).
- CPU · 온도 · 쓰로틀: `cpu_log.py`가 초마다 남긴 보드 줄, 판 시작 · 끝과 칸마다의 `vcgencmd measure_temp` · `get_throttled`.
- 로봇 쪽 bag(판마다): 기본 토픽(scan, odom, cmd_vel, amcl_pose, particle_cloud, plan, plan_kept, tf, tf_static, state)에 `BAG_IMU=1`(`/pode2/imu_raw`)과 `BAG_MPPI_A3=f|e`(블록 compute_ms · delay_comp_pred, controller_selector, navigate_to_pose 상태, plan_keep/decision)를 더한다. 12-10에는 `BAG_COSTMAP=1`(전역 · 지역 costmap과 갱신)도 더한다.
- 카트까지 몸 최소 거리: 구간마다, AMCL 자세에 놓은 local 다각형 발자국(14점)과 카트 사각형(x 0.799 ~ 0.919, y 0.264 ~ 0.364) 사이의 최소 거리다(겹치면 0). 판정에는 쓰지 않는다(접촉은 사용자 눈).
- 시작 판정: launch마다(NavFn, Lattice) `start_judge.py`로 G12 · G11 맞는 자리(P-1)를 판정해 `~/real_1210/judge.log`에 쌓는다(12-10 규칙).

## 온도 · 쓰로틀 규칙

- 판 시작 전 70 °C 이하여야 한다. 넘으면 띄우지 않고, 식힌 뒤 다시 한다.
- 칸 사이마다(로봇이 멈춘 동안) 온도를 본다. 70 °C를 넘으면 70 °C 이하가 될 때까지 30 s마다 다시 보며 기다린다.
- 판 중 쓰로틀: `cpu_log` 보드 줄의 throttled 값 아래 4비트(0 저전압, 1 클럭 제한, 2 쓰로틀, 3 온도 소프트 제한) 가운데 하나라도 켜진 표본이 있으면, 그 칸에 "쓰로틀 있음"을 표시한다. 켜진 비트, 시각, 그때의 구간도 함께 적는다. 판정은 바꾸지 않는다.
