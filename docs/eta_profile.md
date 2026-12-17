# ETA 프로필 (`eta_profile`)

관제 ETA 가운데 Nav2 goal controller(RPP · MPPI)에 따라 달라지는 값을 프로필 하나로 고른다.
controller를 바꾸면 `fleet_params*.yaml`의 `eta_profile` 이름 하나만 바꾼다.
코드: `pc/fleet_core/fleet_core/common/params.py`의 `ETA_PROFILE_KEYS` · `apply_eta_profile`.

## 키와 값

| 키 | 뜻 | rpp(기본) | mppi |
| --- | --- | --- | --- |
| `nav_eta_speed_ratio` | Nav2 goal 조각 순항 속도 = `nav_speed_mps` x 이 비율 (가감속 · 감속 구간을 뭉뚱그린 몫) | 1.0 | 빈 값 |
| `nav_turn_rps` | 조각 끝에서 서서 끝 방향으로 도는 각속도 (RPP `rotate_to_heading_angular_vel`) | 1.0 | 빈 값 |
| `nav_goal_tolerance_m` | 끝 회전 시간을 잴 때 끝 노드에서 이만큼 안이면 지금 yaw부터, 밖이면 다가오는 방향부터 잰다 (Nav2 goal checker `xy_goal_tolerance`에 맞춤) | 0.05 | 빈 값 |

- rpp 값은 yaml 맨 위 키 그대로다. 다른 프로필은 `eta_profiles.<이름>`에 세 키를 모두 적고, 고르면 맨 위 값을 덮는다.
- `eta_profile`이 없는 옛 파일은 rpp다. 결과는 프로필이 생기기 전 main(2c2475de)과 같다.
- 고른 프로필에 빈 값(null · 빠짐)이 있으면 파일을 읽을 때 오류를 내고 관제가 시작하지 않는다.
  rpp 값으로 대신 쓰지 않는다. 재지 않은 값으로 ETA를 내면 차선 차례 · 주문 늘리기 · 대기 자리 결정이 말없이 틀어지기 때문이다.
- 알 수 없는 이름, `eta_profiles`에 `rpp`를 다시 적는 것, 세 키 밖의 키는 거절한다.
  값 검사(비율은 0 초과 1 이하, `nav_turn_rps`는 0 이상(0이면 끝 회전 끔), `nav_goal_tolerance_m`은 0 초과)는 맨 위 키와 같다.

프로필에 넣지 않은 값:
- `nav_speed_mps`: 길 비용에도 쓴다. ETA 몫은 `nav_eta_speed_ratio`로만 바꾼다.
- `nav_pass_m`: 로봇 `pode_fsm`의 `pass_m`과 맞추는 값이라 controller와 관계없다.
- `follow_speed_mps` · `retreat_speed_mps`: 고정 경로(FollowPath) · 후진 조각은 MPPI로 바꾸는 대상(FollowPathGoal)이 아니다. `retreat_speed_mps`는 로봇에 보내는 명령 값이기도 하다.

## ETA 오차 항목과 지금 계산

| 항목 | 지금 ETA에 있나 | controller에 달렸나 | 프로필 |
| --- | --- | --- | --- |
| 출발 회전 | 없음 | 예 | 자리 없음 |
| 가감속 | 따로 없음 (`nav_eta_speed_ratio`에 섞임) | 예 | `nav_eta_speed_ratio` |
| 직진 속도 | 있음 (`nav_speed_mps` x 비율) | 예 | `nav_eta_speed_ratio` |
| 꺾는 곳 회전 | 없음 (경로 길이만 잰다) | 예 | 자리 없음 |
| 도착 마무리 | 있음 (끝 방향 회전) | 예 | `nav_turn_rps`, `nav_goal_tolerance_m` |
| 구역 기다림 | ETA에는 없음 (길 비용의 `lane_follow_gap_s` 등) | 아니오 | 넣지 않음 |

ETA는 경로의 회전 횟수 · 각도를 세지 않는다. Nav2 goal 조각은 곧은 선 또는 보고받은 경로(`move_plan`) 길이 / 속도이고,
회전은 조각 끝에서 서서 도는 몫(`nav_turn_rps`)만 더한다. 계획기를 바꿔(예: 라티스) 경로 모양이 바뀌면
길이는 보고 경로로 따라오지만 꺾는 곳에서 늦어지는 몫은 `nav_eta_speed_ratio`에 섞여 있으므로 다시 잰다.

## controller가 바뀌면 할 일

1. 시연 controller의 프로필 이름을 고른다(`rpp` 또는 `mppi`). rpp면 끝이다.
2. 그 프로필의 세 값을 잰다.
   - `nav_eta_speed_ratio`: Nav2 goal 조각에서 (실제 걸린 시간에서 끝 회전을 뺀 시간)으로 낸 평균 속도 / `nav_speed_mps`.
   - `nav_turn_rps`: controller 설정의 제자리 회전 각속도(MPPI는 RotationShim의 `rotate_to_heading_angular_vel`)를 출발점으로, 끝에서 도는 데 걸린 시간으로 확인한다.
   - `nav_goal_tolerance_m`: 그 controller가 쓰는 goal checker의 `xy_goal_tolerance`.
3. 두 yaml(`fleet_params.yaml`, `fleet_params_real.yaml`)의 `eta_profiles.<이름>`에 적고 `eta_profile`을 바꾼다.
4. 아래 두 칸에 기록을 남긴다. 견줄 참고 값으로 적었던 "2026-12-10 RPP 기준 평균 오차 3.07 s"는 출처를 찾지 못했다(아래 값 맞추기 기록).

## 값 맞추기 기록

- 값 맞추기 계획(2026-12-11, 판 전): rpp 세 값을 좁은 틈 costmap 위 Gazebo H4 장면 3판으로 다시 잰다.
  장면 · 판 수 · 값 내는 방법 · 바꿈 / 유지 판정 · ETA 오차 지표 · 무효 판 · 멈춤 규칙은 `results/2026-12-11/eta_rpp/criteria.md`,
  실행기 `run_eta.sh`, 분석 `eta_rpp.py`. (12-12 덧붙임: 판을 돌렸다. 결과는 아래 줄에 있다.)
  위 4번의 3.07 s는 2026-12-10 측정으로 찾지 못했다. 같은 숫자는 헤드리스 eta 갈래 80판의 nav_goal 전체 MAE(평균 오차가 아님) 3.072 s(12-05 · 12-07)다.
  기다림이 든 표본이라 Gazebo 값과 바로 견주지 않는다(criteria.md 5절).

- 값 맞추기 판(2026-12-12 01:45 ~ 02:08, 결과 `results/2026-12-11/eta_rpp/run_s1212eta1/`): 빌드 `8c94b2d0e`로 Gazebo H4 3판, 무효 0, 재생 3판 모두 기록과 같음, RTF 0.996 ~ 0.998.
  잰 값은 비율 0.860, 끝 회전 0.860 rad/s, tolerance yaml 0.05였다. 제안 0.86 / 0.85 / 0.05는 판단 ETA 깨끗한 조각 MAE를 0.340 → 0.804 s로 나쁘게 했고, 판 하나 빼고 맞추기도 0/3이었다.
  그래서 **판정은 유지(KEEP) 1.0 / 1.0 / 0.05**이고, 위 표의 값은 그대로다. 마른 돌리기에서 예상한 판정과 같다.
  참고(판정에 안 씀): `--scan`에서 MAE가 가장 작은 비율은 0.96(0.313 s)이다. 다음 판에서 방법을 바꾸려면 판 전에 정한다(criteria.md 8절).

- mppi 값 재기(2026-12-14, 결과 `results/2026-12-14/eta_mppi/`): 오늘 실물 A3g 3판(s3 · s5_a3g · s7_a3g)의 관제 기록을 판마다 그 판의 관제 코드로 재생했다(3판 모두 기록과 같음).
  깨끗한 nav_goal 조각이 19개(< 30)라 **판정은 재지 못함**이고, 위 표의 mppi 칸은 빈 값 그대로다.
  참고로 잰 값은 비율 0.600(95 % 0.525 ~ 0.675), 끝 회전 0.771 rad/s(5조각), tolerance 0.05였다. rpp 값의 깨끗한 조각 MAE는 2.132 s(ETA가 평균 2.1 s 짧음)이고,
  잰 값으로 낸 제안 0.6 / 0.75 / 0.05는 MAE를 2.417 s로 늘렸다(판 하나 빼고 맞추기 1/3).

- mppi 값 다시 재기(2026-12-16, 결과 `results/2026-12-16/eta_mppi2/`): 12-14 세 판에 실물 A3g 6판(12-14 8단계, 12-15 s3drive2, 12-16 na3 ~ na6의 접촉 앞)을 더해 같은 도구 · 기준으로 쟀다(9판 모두 기록과 같음).
  깨끗한 조각은 32개, 잰 값은 비율 0.603(95 % 0.550 ~ 0.661), 끝 회전 0.771 rad/s(5조각), tolerance 0.05였다.
  제안 0.6 / 0.75 / 0.05는 깨끗한 조각 MAE를 2.702 → 2.762 s로 줄이지 못해(판 하나 빼고 맞추기 5/9) **판정은 유지**이고, 위 표의 mppi 칸은 빈 값 그대로다.

## 검증 기록

(비워 둠)
