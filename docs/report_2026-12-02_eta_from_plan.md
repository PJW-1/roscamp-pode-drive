# 운반 로봇 남은 거리를 보고받은 경로로 재기 (기록만, 2026-12-02)

브랜치 `feat/eta-from-plan-2026-12-02`. `feat/cleaner-h4-real-path-2026-12-02` 위에 올린 것이다(H4 보고서 `docs/report_2026-12-02_cleaner_h4_path_flip.md`).
사용자가 정한 범위(12-02 저녁): 관제가 운반 로봇의 남은 거리를 보고받은 Nav2 경로(nav_goal 다리)와 고정 경로의 실제 선(FollowPath 다리)으로 잰다.
경로가 없거나 낡았으면 지금처럼 곧은 선을 쓴다. 배차 · 교통 판단에는 쓰지 않고 계산해서 기록만 한다(TT-53에서 쓸 때까지).
main 병합, 팀 레포 push, 로봇 배포는 하지 않았다.

## 1. 결론

- 관제(fleet_core)에 `ZoneTraffic.leg_left()`를 더했다. 운반 로봇마다 지금 달리는 조각(seq)의 남은 거리를 곧은 선과 경로로 재고, 기존 `eta_speed`로 나눈 시간도 함께 돌려준다.
  경로는 nav_goal이면 로봇이 보고한 Nav2 경로, follow_path · retreat이면 edge 꺾은선이다. 배차, 교통, 비키기, `_left_s`는 이 값을 쓰지 않는다(2절).
- 기존 동작은 바뀌지 않았다. 헤드리스 판 숫자가 이 변경 전과 판마다 통째로 같고, Gazebo 기록의 재생 결과도 변경 전 코드와 같다(4절).
- 남은 거리 예측 오차(평균 절대 오차, 조각 끝 점으로 맞춘 값. 맞춤의 뜻은 5절):

| 자료 | 묶음 | 표본 | 곧은 선 | 경로 |
|---|---|---|---|---|
| 헤드리스 v7 (H4 켬) | nav_goal | 9769 | 0.024 m | 0.009 m |
| 헤드리스 v7 (H4 켬) | 경로가 곧은 선보다 0.1 m 넘게 긴 표본 | 491 | 0.211 m | 0.009 m |
| 헤드리스 d2 (H4 켬) | nav_goal | 6268 | 0.036 m | 0.024 m |
| Gazebo 켬 6판 | nav_goal | 1498 | 0.043 m | 0.043 m |
| Gazebo 켬 6판 | 0.1 m 넘게 긴 표본 | 155 | 0.258 m | 0.107 m |
| Gazebo 끔 3판 | nav_goal | 876 | 0.037 m | 0.058 m |
| Gazebo 끔 3판 | 0.1 m 넘게 긴 표본 | 117 | 0.171 m | 0.217 m |
| 실물 (11-23 · 11-26, bag의 Nav2 plan) | nav_goal, plan 있음 | 448 | 0.070 m | 0.045 m |
| 실물 | plan이 0.1 m 넘게 긴 표본 | 110 | 0.197 m | 0.074 m |
| 실물 | follow_path (경로 = edge 꺾은선) | 1278 | 0.060 m | 0.042 m |

- 헤드리스와 실물에서는 경로로 잰 값이 곧은 선보다 정확하다. 돌아가는 길에서 차이가 크다.
- Gazebo에서는 경로가 더 낫다고 말할 수 없다. 켬 판의 돌아가는 길에서는 경로가 낫지만(0.107 대 0.258 m), 끔 판에서는 경로가 더 나쁘다(0.217 대 0.171 m).
  까닭은 확인하지 않았다(6절의 추측).
- Gazebo와 실물에서는 맞추지 않으면 nav_goal의 경로 예측이 크게 나온다(평균 오차 Gazebo 켬 +0.132 m, 실물 +0.109 m). 로봇이 끝 점 0.08~0.13 m 앞에서 조각 끝(`SEGMENT_DONE`)을 알리기 때문이다(`nav_pass_m` 0.12 m).
  헤드리스는 끝 점 0.005 m 앞에서 알리므로 이 차이가 없다. TT-53에서 이 값을 쓸 때는 기존 `nav_end_s`처럼 끝 보정이 필요하다. 어떤 보정이 맞는지는 이 표로 정하지 않았다.
- 시간 ETA 오차는 표에 같이 적었지만 판정에 쓰지 않는다. 속도 보정은 컨트롤러 결정 뒤에 한다.

## 2. 바뀐 것

- `pc/fleet_core/fleet_core/traffic/zone/robots.py`: `LegLeft` 자료형(로봇, 주문, seq, 방식, 곧은 선 거리, 경로 거리, 출처 path · edge · line, 쓴 거리, 두 시간).
- `pc/fleet_core/fleet_core/traffic/zone/order_answers.py`:
  - `_nav_plan`은 `clean_band_from_plan`을 먼저 보고, 켜져 있으면 `_plan_on_leg`를 부른다.
    `_plan_on_leg`는 원래 `_nav_plan`의 나머지 검사를 그대로 옮긴 것이다(같은 주문 · 같은 조각, `clean_plan_max_age_s` 안, 경로 끝이 조각 끝 점에서 `clean_plan_off_m` 안, 로봇이 경로에서 `clean_plan_off_m` 안).
    그래서 청소 띠가 쓰는 경로는 전과 같다.
  - `leg_left()`와 `_leg_left()`: 조각은 `route.done`을 담은 cut이다.
    - 곧은 선: nav_goal은 지금 ETA(`left_s`)가 쓰는 거리와 같다. follow_path · retreat는 로봇이 투영된 edge의 끝 점까지 곧은 선에 그 뒤 edge의 끝점 사이 곧은 선을 더한다.
    - 경로: nav_goal은 검사를 통과한 보고 경로에서 로봇 자리부터 남은 길이다(`_nav_way`가 돌려주는 점과 같다). follow_path · retreat는 조각의 모든 edge 꺾은선에 로봇을 투영해 끝까지 남은 길이다.
    - 쓸 경로가 없으면 nav_goal은 곧은 선을 쓴다(출처 line). 청소 로봇은 뺀다.
- `pc/fleet_core/test/test_zone_leg_left.py`: 시험 13건(코드보다 먼저 썼고, 그때 12건이 실패했다. 1건은 아래 Codex 지적 뒤에 더했다).
- 메시지, 계약, 파라미터 값, sim 코드는 바꾸지 않았다. `leg_left`를 부르는 곳은 시험과 `results/2026-12-02/eta_from_plan/`의 분석 스크립트뿐이다(`grep`으로 확인).

## 3. 어떻게 기록하나

- 값을 fleet_record에 새 줄로 쓰지 않는다. 새 줄 종류를 더하면 `tools/replay.py`가 옛 기록을 모두 "다름"으로 본다. 대신 도구가 공개 함수 `leg_left()`를 부른다.
  어떤 fleet_record든 재생하면 같은 값을 다시 얻는다.
- 헤드리스: `headless_eta.py`가 `w.traffic.leg_left()`를 0.5 s마다 부른다.
- Gazebo: `gz_eta.py`가 fleet_record를 재생하면서 `leg_left()`를 부른다. 기록을 만든 코드(93db97b8)에 이 변경의 두 파일을 얹은 사본으로 재생했고 9판 모두 "same as recorded"였다.
- 실물: 11-23 · 11-26 기록은 지금 코드로 재생할 수 없다. `record_legs.py`가 기록만으로 잰다(조각 끝 점과 꺾은선은 MoveOrderCmd, 자리는 on_robot_state, Nav2 남은 거리는 on_move_feedback의 distance_remaining).
  로봇이 move_plan을 보내지 않았으므로 "경로"는 로봇 bag의 `/podeN/plan`을 시각 · 끝 점 · 로봇 자리 검사로 고른 것이다(plan이 있는 판만: 11-23 ds_off2의 pode1, 11-26 express · run1 · run2).
  관제가 하는 주문 · seq 일치 검사는 bag의 plan에 그 정보가 없어 하지 못했다. 다른 조각의 plan이 섞였는지는 확인하지 않았다.
  bag과 관제 기록의 시각 어긋남은 amcl_pose와 받은 자세를 맞춰 찾았다(−0.10 ~ −0.16 s, 맞춘 뒤 약 0.01 m 차이).

## 4. 읽기 전용 확인

- 헤드리스(서브에이전트가 돌림): 변경 전(23729db2 사본)과 후를 같은 조건으로 돌려 `compare_sweeps.py`로 판마다 결과 전체를 비교했다.
  v7 seed 1~20(default · no_cleaner)과 d2 seed 1~8(d2_default · d2_no_cleaner), `clean_band_from_plan` 끔 · 켬: 112판 모두 같다(`identity.txt`, 원본은 `identity/`).
- 헤드리스(H4 고침 e58884d2와 합친 뒤 전체 구성으로 다시 돌림): v7 seed 1~120(default · no_cleaner), d2 seed 1~20(d2_default · d2_no_cleaner), 끔 · 켬, 모두 560판.
  H4 다시 재기 결과(`results/2026-12-02/cleaner_h4/remeasure/*.json`, e58884d2)와 합친 코드(8c1b0970)의 결과가 560판 모두 같고 표 행도 같다(`identity_full.txt`).
- Gazebo: `tools/replay.py`로 cleaner_h4 기록 9판을 재생한 출력이 변경 전 코드와 변경 후 코드에서 같다(`diff` 빈 출력).
  끔 3판은 "same as recorded"다. 켬 6판은 두 코드 모두 같은 줄에서 기록과 다른데, 기록 뒤에 들어간 H4 고침(0f43563b) 때문이다. 기록을 만든 코드(93db97b8)에 이 변경을 얹으면 9판 모두 "same as recorded"다.
- 단위 시험: 합친 코드(8c1b0970)에서 `pc/fleet_core` 전체 1975 passed, 7 xfailed(H4 고침 1962 passed에 새 시험 13건이 늘었고 xfail 수는 같다).
  ROS를 쓰는 시험(도메인 62, 파일 하나씩, 합친 코드): `pode/pode_fsm` · `sim/fake_robots`의 `test_ros_*` · `test_launch*` 파일 모두 exit 0, `sim/fleet_gz_sim` 656 passed, `pc/fleet_manager` 352 passed.

## 5. 오차 표

- 표본은 0.5 s마다 뽑았다. 실제 달린 거리는 표본 시각부터 `SEGMENT_DONE`까지 자세 자취의 길이다(헤드리스는 참 자리, Gazebo는 `/podeN/sim/truth`, 실물은 관제가 받은 자세).
- 오차는 예측에서 실제를 뺀 값이다. "끝 점으로 맞춤"은 실제를 "달린 거리 + `SEGMENT_DONE` 순간 끝 점까지 거리"로 바꾼 것이다.
  끝 점까지 거리 평균은 헤드리스 0.005 m, Gazebo nav_goal 0.080~0.086 m · follow_path 0.035 m, 실물 nav_goal 0.105 m다.
- "0.1 m 넘게 긴 표본"은 표에서만 쓴 나눔이다(`tables.py`의 `LONGER_M`). 코드 파라미터가 아니다.
- 전체 표(평균 오차, 90 % 값, 최대 값, 조각 시작 무렵만 본 값, 시간 오차)는 `results/2026-12-02/eta_from_plan/tables_headless.md`, `tables_gz_real.md`에 있다.
  Gazebo · 실물 표는 커밋된 표본(`gz_samples.json.gz`, `real_samples.json.gz`)에서 `tables.py`로 다시 만들 수 있고, 다시 만든 것이 커밋된 표와 같았다.
  헤드리스 표본(약 32 MB)은 커밋하지 않았다. `headless_eta.py`로 다시 만든다.

끝 점으로 맞추지 않은 값(참고): Gazebo 켬 nav_goal은 곧은 선 0.113 m, 경로 0.134 m. 실물 nav_goal은 곧은 선 0.088 m, bag plan 0.122 m, Nav2 distance_remaining 0.133 m.

헤드리스(끝 점으로 맞춘 평균 절대 오차 m. 끝 점까지 0.005 m라 맞추지 않은 값과 0.005 m 안에서 같다):

| 조건 | 묶음 | 표본 | 곧은 선 | 경로 |
|---|---|---|---|---|
| v7 켬 | nav_goal 보고 경로 | 9769 | 0.024 | 0.009 |
| v7 켬 | 경로가 0.1 m 넘게 김 | 491 | 0.211 | 0.009 |
| d2 켬 | nav_goal 보고 경로 | 6268 | 0.036 | 0.024 |
| d2 켬 | 경로가 0.1 m 넘게 김 | 284 | 0.171 | 0.029 |
| v7 끔 | follow_path (edge 꺾은선) | 11550 | 0.012 | 0.010 |
| d2 끔 | retreat (edge 꺾은선) | 2570 | 0.017 | 0.007 |

헤드리스의 가짜 로봇은 `clean_band_from_plan`이 켜진 판에서만 move_plan을 보낸다. 그래서 보고 경로 표본은 켬 판에만 있다.

Gazebo(cleaner_h4_2026-12-02 9판, 받은 자세와 참 자세 차이의 가운데 값 0.019~0.023 m), 끝 점으로 맞춘 오차(평균 / 평균 절대, m):

| 판 | 묶음 | 표본 | 곧은 선 | 경로 |
|---|---|---|---|---|
| 켬 6판 | nav_goal | 1498 | −0.014 / 0.043 | +0.039 / 0.043 |
| 켬 6판 | 경로가 0.1 m 넘게 김 | 155 | −0.258 / 0.258 | +0.070 / 0.107 |
| 켬 6판 | follow_path | 2172 | −0.011 / 0.030 | −0.008 / 0.033 |
| 끔 3판 | nav_goal | 876 | −0.011 / 0.037 | +0.055 / 0.058 |
| 끔 3판 | 경로가 0.1 m 넘게 김 | 117 | −0.170 / 0.171 | +0.200 / 0.217 |
| 끔 3판 | follow_path | 1141 | −0.008 / 0.027 | −0.005 / 0.030 |

실물(11-23 4판, 11-26 3판), 끝 점으로 맞춘 평균 절대 오차(m):

| 묶음 | 표본 | 곧은 선 | bag의 Nav2 plan | Nav2 distance_remaining |
|---|---|---|---|---|
| nav_goal, plan 있음 | 448 | 0.070 | 0.045 | 0.057 |
| plan이 0.1 m 넘게 김 | 110 | 0.197 | 0.074 | 0.090 |

실물 follow_path는 곧은 선 0.060 m, edge 꺾은선 0.042 m다(1278 표본).

시간(참고, 판정에 쓰지 않음): Gazebo 켬 nav_goal의 평균 절대 오차는 곧은 선 ETA 1.29 s, `leg_left` ETA 1.18 s다. 시간 오차에는 양보와 막힘으로 기다린 시간이 섞여 있다.

## 6. 한계와 남은 것

- `leg_left`는 조각 끝 점까지 거리를 돌려준다. TT-53에서 쓸 때 끝 보정(`nav_pass_m`)을 붙여야 한다.
- Gazebo 끔 판의 돌아가는 길에서 보고 경로가 곧은 선보다 나빴다. 조각 시작에 보고한 경로와 뒤에 실제로 간 길이 달랐을 수 있다(추측, 확인하지 않았다).
- 실물의 "경로"는 move_plan이 아니라 bag의 Nav2 plan이다. plan이 있는 판은 일부다. 조각 시작은 "처음 보인 표본 1 s 전"으로 갈음했다.
- 실물의 달린 거리는 AMCL 기반의 받은 자세로 쟀으므로 자세 흔들림만큼 길게 나올 수 있다(추측).
- 실물 방법(기록만으로 재기)의 곧은 선은 로봇에서 조각 끝 점까지 바로 잰 것이라, edge가 여럿인 nav_goal 조각에서는 `leg_left`의 곧은 선과 다를 수 있다.
- 새 Gazebo 판은 돌리지 않았다. 있는 기록의 재생으로 쟀다.
- 표의 "조각 시작 무렵"과 "끝난 순간 끝 점까지" 행은 조각의 첫 표본이 그 묶음에 드는 조각만 센다(`tables.py`). 첫 표본 뒤에 경로를 받은 조각은 빠진다(Gazebo 켬 nav_goal 70조각 가운데 66조각). 모든 표본 행은 해당하지 않는다.
- "끝난 순간 끝 점까지 거리"는 `SEGMENT_DONE` 시각 이후의 첫 자세로 잰다(`eta_err.py`). 자세 기록 간격만큼의 이동이 섞인다.

## 7. Codex 검토

- 코드 1회차(서브에이전트가 받음): 확정 1건. edge가 둘인 follow_path 조각에서 로봇이 둘째 edge 위에 있어도 첫 edge로 재었다(`route.done`은 조각이 끝나야 넘어간다. 0.175 m여야 할 값이 0.236 m).
  실패하는 시험을 먼저 쓰고(bf24e1a5) 조각의 모든 edge 꺾은선에 투영하게 고쳤다(5de39f0a). 재검토는 "검토 범위에서 결함을 발견하지 못했습니다."
- 분석 스크립트와 이 보고서(한 번): 확정 6건.
  - 1절 · 5절의 헤드리스 숫자가 "끝 점으로 맞춘 값"이라고 적고 맞추지 않은 값을 옮겼다: 표의 맞춘 행 값으로 고쳤다(차이 0.005 m 안).
  - "맞추지 않으면 약 0.1 m 크게 나온다"가 헤드리스에는 맞지 않는다: Gazebo · 실물로 한정하고 평균 오차를 적었다.
  - 실물 bag plan을 "같은 검사"로 골랐다고 썼으나 주문 · seq 일치 검사는 없다: 3절을 고쳤다.
  - `compare_sweeps.py`가 같은 (조건, seed)가 겹치거나 인자가 홀수이거나 없을 때 놓친다: 그 경우 실패하게 고치고 560판 비교를 다시 돌렸다(결과 같음).
  - `tables.py`의 첫 표본 묶음 나눔, `eta_err.py`의 끝 점 거리 자세: 숫자를 다시 내지 않고 6절 한계에 적었다.
  - 기존 판단 경로에 새 값이 들어가는 길과 느슨해진 기준은 "발견하지 못했다"고 답했다.
