# 청소 로봇이 상자에 정면으로 박는 원인 (G-B 원자료 · 코드 읽기, 2026-12-09 저녁)

Gazebo 새 판 없이 G-B 원자료와 코드만 읽었다. 코드는 고치지 않았다. [확정]은 bag 값이나 코드 줄로 확인한 것, [추측]은 확인하지 못한 짐작이다.

- 원자료: `/home/ane/gz_runs/simplify1209/box/box_1`, `box_2`, `box/stopped_1335/box_1.invalid_1`(코드 37b2b2ed, v7, 청소 로봇 pode3 혼자, 상자 0.08 × 0.08 × 0.25 m를 (1.413, 0.638)에 놓고 치우지 않음).
- 도구: `scripts/box_probe.py`(상자가 scan에 보인 때, 닿은 때, 그 앞뒤 cmd_vel · odom · AMCL · FollowWall 상태), `scripts/box_scan_window.py`(상자 쪽 빔 거리). ws_simplify install을 source한 셸에서 돈다.
- bag에 든 토픽: `/central/events`, `/pode3/{cmd_vel, amcl_pose, state, sim/truth, odom, scan, FollowWall/state, tf, tf_static}`. **로컬 costmap과 `/pode3/plan`(0개)은 없다.**

## 1. 상자가 scan과 로컬 costmap에 언제부터 보였나

- [확정] scan: 세 판 모두 상자를 놓은 직후(box_1 11.4 s, box_2 12.0 s, invalid_1 12.6 s, 1.36 m 앞)부터 보였다. box_1은 줄 6을 가는 47~53 s 동안 모든 scan에 상자 쪽 빔이 있었다(`box_scan_window.py`). box_2 · invalid_1은 이 구간을 따로 보지 않았다.
  - 예: box_1 51.0 s에 상자 쪽 빔이 0.256 m를 쟀다(상자 중심까지 0.296 m, 앞면은 그보다 0.04 m 가깝다).
  - 라이다는 `rplidar_link`가 `base_link`에 대해 yaw 180도이고 높이는 바닥에서 약 0.125 m다(bag `tf_static`). 상자 높이 0.25 m보다 낮다.
- [추측] 로컬 costmap: bag에 없어 직접 보지 못했다. 들어가는 값으로는 칸이 찍혔어야 한다.
  - obstacle_layer는 scan만 쓴다(`obstacle_max_range` 2.5 m, `max_obstacle_height` 2.0 m). 설정은 box_1 때 만든 `/tmp/nav2_params_sim_pode3_501823.yaml`에서 확인했다.
  - 스캔 거르개는 띠 안에서 벽 · 진열대 0.05 m 안의 점만 지운다. 상자 면은 북쪽 진열대(y 0.754)에서 0.076 m 떨어져 있어 지워지지 않는다.

## 2. 줄 다리를 어떤 방식과 controller로 갔고, 충돌 검사가 켜져 있었나

- [확정] 방식은 고정 경로다.
  - 관제가 `MoveCmd target clean_line_6`을 보냈다(box_1 50.9 s). 경로는 (1.1125, 0.6375) → (1.6625, 0.6375)이고, 상자 중심(1.413, 0.638)이 줄 위에 있다.
  - pode_fsm은 이것을 Nav2 FollowPath로 보낸다.
- [확정] controller는 FollowWall이다.
  - 판의 launch 인자가 `cleaner_follow_wall:=true`라서 pode_fsm의 `controller_id`는 FollowWall, `through_controller_id`는 빈 값이다(`sim/fleet_gz_sim/fleet_gz_sim/launch_parts.py:342-357`).
  - FollowWall은 RPP를 품고 있고, 품은 RPP의 속도는 0.12 m/s다.
- [확정] 충돌 검사는 꺼져 있었다. 꺼진 경로는 다음과 같다.
  1. 판에 `fixed_line_collision_check` 인자가 없어 기본값 false가 쓰였다(`gz.launch.py:71`, `run_meta.txt`).
  2. 그래서 `sim_nav_params`가 FollowPath · Through · Reverse의 `use_collision_detection`을 false로 만든다(`launch_parts.py:221-223`). 생성 파일에서도 FollowPath가 False였다.
  3. 이어서 `with_follow_wall`이 FollowWall.rpp의 `use_collision_detection`을 FollowPath 값으로 덮는다(`pode/pode_nav_config/launch/pode_nav_params.py:84`, `:92-93`). `cleaner_follow_wall.yaml`에 적힌 `true`는 이때 덮어써져 효과가 없다.
  - 실행 중 FollowWall 값을 덤프한 기록은 없다. 결론은 코드 경로로 낸 것이다.
- [확정] FollowWall 자체에는 앞 물체에 서는 기능이 없다.
  - FollowWall이 하는 일은 옆 벽 거리를 재서 경로를 최대 0.02 m 옮기는 것뿐이다(`cleaner_follow_wall.yaml`, `follow_wall.cpp`).
  - 닿은 뒤 로봇이 ±35도 흔들리자 `wall_seen`이 false가 됐다.

## 3. 왜 0.12 m/s 그대로 박았고, 왜 BLOCKED가 안 왔나

- [확정] RPP가 costmap을 보고 서지 않았다. 경로는 다시 짜지 않는 고정선이어서 상자를 그대로 지난다.
  - cmd_vel은 닿는 순간과 그 뒤 약 2.5 s 동안 +0.120을 유지했다. box_1 기준 52.63 s → 55.1 s였다.
- [확정] Nav2 진척 검사는 걸리지 않았다(10 s 안에 0.05 m). 바퀴가 헛돌아 odom과 AMCL은 움직였다고 셌기 때문이다.
  - 닿은 뒤 5 s 동안의 odom 이동과 참 이동은 다음과 같다.

    | 판 | odom 이동 | 참 이동 |
    |---|---|---|
    | box_1 | 0.352 m | 0.011 m |
    | box_2 | 0.365 m | 0.000 m |
    | invalid_1 | 0.331 m | 0.053 m |

- [확정] pode_fsm의 막힘 감시도 돌지 않았다.
  - 이 감시는 로봇이 서 있거나(odom 속도 < 0.02 m/s가 1 s, `pode_fsm/obstacle_watch.py:20-40`, `params.py:18-20`) FollowPath가 중단된 뒤에만 costmap 앞길을 본다.
  - 그런데 속도는 odom twist에서 읽는다(`node.py:370-372`). 헛돌던 동안 odom twist는 0.12로 나왔다.
  - 결과적으로 이 판들에서는 BLOCKED가 나지 않았다. FollowPath가 중단되면 복구나 `follow_stale` 길로 BLOCKED가 날 수 있지만, 바퀴가 헛돌아 FollowPath가 성공으로 끝나서 그 길도 열리지 않았다. 규칙 1(`clean_box_skip`)은 BLOCKED가 와야 걸린다.
- [추측] RPP의 비용 감속(`use_cost_regulated_linear_velocity_scaling`)은 로봇이 선 칸의 비용만 본다. `cost_scaling_dist`가 0.05 m라서, 앞에 있는 상자에는 거의 줄지 않는다(bag에서도 줄지 않음).

## 4. 박힌 동안 AMCL이 앞으로 가서 줄을 다 닦음으로 끝낸 일

- [확정] 줄은 닿은 채로 "성공"으로 끝났다.
  - pode_fsm은 FollowPath succeeded에 자세가 도착 허용 안이면 Finish(True)를 낸다(`pode_fsm/core.py:258-263`). 그러면 관제가 `CLEAN_LINE_DONE`을 낸다.
  - 판별 값은 다음과 같다.

    | 판 | 줄 끝 시각 | 참 x | AMCL x | 차이 |
    |---|---|---|---|---|
    | box_1 | 55.61 s | 1.326 | 1.542 | 0.216 m |
    | box_2 | 55.70 s | 1.331 | 1.562 | 0.232 m |
    | invalid_1 | 56.60 s | 1.325 | 1.573 | 0.255 m |

    줄 6의 목표 x는 1.6625다. 로봇이 보고한 자세는 box_1 1.614로, 허용(0.05) 안이었다.
- [확정] box_2는 더 나빴다.
  - 로봇이 상자와 북쪽 진열대 사이에 약 100 s(52.7 s → 150 s 무렵) 끼어 있었다. 참 y는 0.698로, 몸 끝이 진열대 면 0.754에 닿는 자리다.
  - 그동안 AMCL은 최대 0.78 m까지 벗어났고, 줄 7~13이 모두 "끝"으로 처리됐다.
  - 207.6 s에 AMCL이 제자리로 튀었다(`LOCALIZATION_SUSPECT`: 0.2 s에 0.22 m).
  - 그래서 관제 덮음은 0.986인데 참 덮음은 0.444였다.
- [추측] AMCL이 odom을 따라간 까닭:
  - 줄 6은 긴 진열대를 따라간다. scan은 y와 방향은 잘 잡지만, 진열대를 따라가는 x 방향은 약하게만 잡는다.
  - 상자는 지도에 없다.
  - Gazebo diff-drive odom은 바퀴가 헛돌아도 바퀴 회전을 그대로 적분한다.
- [추측] 실물에서 같은 일이 생길지는 모른다. 실물 pinky가 8 cm 상자에 막혀 헛도는지, 모터가 서는지에 달렸다.
  - 헛돌면 엔코더 odom도 앞으로 가므로 같은 일이 생긴다.
  - 실물 기본값도 고정 경로 충돌 검사가 꺼져 있다(`tools/real_pode/make_params.py:270`, `fixed_line_check=False`).

## 5. 예전 시도(feat/cleaner-static-v3-2026-12-06)와 같은 점 · 다른 점

- 같은 점: 줄 다리를 고정 경로 FollowWall로 몰고, 고정 경로 충돌 검사는 쓰지 않는다.
  - v3 설계는 이 검사를 일부러 쓰지 않았다. 까닭은 "벽을 1~3 cm로 따라가는 다리와 부딪힌다"였다(v3 `docs/design_cleaner_static_obstacle_2026-12-03.md:14`).
  - 같은 검사를 켰던 옛 기록도 있다. 거르개를 넣은 뒤에도 모퉁이 · 도크 후진 · out_in에서 거짓 `collision ahead`로 멈췄다(`sim/fleet_gz_sim/results/fixed_line_results.md`).
- 다른 점: v3는 로봇 쪽에 감지 · 서기를 따로 넣었다. HEAD에는 이것이 없다(`static_watch` · `clean_static_obstacle` grep 0건).
  - `static_watch`: FollowWall 안에서 scan 점 가운데 지도(1 cm)에 없는 점을 경로 앞 띠(반폭 0.076, 앞 0.30 m)에서 찾는다. 찾으면 √(2·0.05·(d−0.06))로 줄여 0.06 m에서 선다.
  - pode_fsm은 1 s 뒤 BLOCKED를 낸다.
  - 끼임은 scan 맞추기(`progress_mode match`)로 본다.
  - 관제 쪽에는 미루기, 몸 틈 길 검사, 가장자리 후진 상한이 있었다.
- v3 G9 재판(합 3 · 불 7, `results/2026-12-07/cleaner_static_v3_rerun/README.md`)의 불합격 까닭은 주로 관제 쪽 길 규칙이었다.
  - 몸 틈 검사가 다시 시도를 막았다.
  - 가장자리 다리가 상자 쪽으로 갔다.
  - `c37b2f0f`의 첫 구간 예외 제거로 V1 · V2가 회귀했다.
  - 로봇 쪽 감지가 놓쳐 닿은 판이 있었는지는 이번에 판별 자료까지 열어 보지 않았다.
- simplify의 규칙 1은 "BLOCKED가 온다"를 전제로 한다. 그런데 지금 HEAD에서는 고정 경로 위 정적 상자에 닿아 바퀴가 헛도는 동안 FollowPath가 성공으로 끝나므로 BLOCKED가 나지 않는다(FollowPath가 중단되면 복구 · `follow_stale` 길로 날 수는 있다). G-B에서 "판정 못 함(BLOCKED 안 옴)"이 나온 직접 까닭이 이것이다.

## 6. 고칠 방법 후보

목표 동작은 상자 앞에서 닿기 전에 서고 BLOCKED를 알리는 것이다. 그러면 규칙 1이 걸린다. 서면 바퀴가 헛돌지 않으므로 AMCL이 앞으로 가는 일도 함께 없어진다.

| 후보 | 하는 일 | 비용 | 위험 |
|---|---|---|---|
| A. pode_fsm 앞길 검사를 주행 중에도 | 지금 서 있을 때만 도는 앞길 costmap 검사(`obstacle_on`: 경로 중심선 0.5 m를 2 cm 간격으로 보고 비용 ≥ INSCRIBED)를 청소 줄 다리에서는 주행 중에도 돌린다. 막힌 점이 코 앞 일정 거리 안이면 FollowPath를 멈추고 BLOCKED로 둔다. `obstacle_on`은 참 · 거짓만 내므로 경로를 따라 막힌 점까지의 거리 셈과 상태 전이 코드가 새로 든다. 장애물 점 보고도 지금 길(`_obstacle_ahead`, 앞 띠 반폭 0.12 m에서 가장 가까운 칸이라 진열대를 알릴 수 있다) 대신 경로 위 막힌 점으로 바꿔야 한다 | 작음. Python(pode_fsm)만 바꾸고, 시험 몇 개와 G-B 5판, 벽 따라가기 기준판이 필요하다 | AMCL 옆 오차만큼 경로가 벽 쪽으로 밀리면 INSCRIBED 칸에 닿아 거짓으로 설 수 있다(판 전 점검 결과는 7절). 서는 거리는 costmap 갱신 주기와 0.12 m/s에 묶인다. 라이다에 안 보이는 낮은 물체는 못 잡는다 |
| B. v3 로봇 쪽만 옮기기 | v3의 `static_watch`(지도 차분 · 감속 · 0.06 m 정지)와 pode_fsm BLOCKED 보고, 끼임 `match`만 가져오고 관제 쪽은 simplify 규칙 1을 쓴다 | 큼. C++ 약 900줄과 pode_fsm +112줄을 b5b850d8 바탕에서 지금 main으로 옮겨야 하고, 빌드와 V 장면 판이 필요하다 | 옮길 때 충돌이 날 수 있다. Pi 4 CPU(주기마다 scan 처리)를 재지 않았다. v3 로봇 쪽만 따로 검증한 판은 없다. 끼임 판정은 12-04에 제자리 회전 중 거짓 의심을 낸 적이 있다 |
| C. FollowWall만 충돌 검사 켜기 | `with_follow_wall`이 FollowPath 값을 복사하지 않고, 청소 로봇 FollowWall.rpp의 `use_collision_detection`만 true로 둔다 | 아주 작음. 설정 몇 줄과 판이 필요하다 | 높음. 벽을 1~3 cm로 따라가는 다리와 모퉁이에서 거짓 `collision ahead` 이력이 있다(v3 설계 · fixed_line_results). 보는 거리가 당근까지(0.10~0.25 m, 0.6 s × 0.12 = 0.07 m)로 짧다 |

더할 수 있는 것: 낮은 물체처럼 라이다에 안 보이는 것에 닿을 때를 대비해 끼임 감지를 둘 수 있다(v2/v3 `match`, 또는 "odom은 가는데 scan 앞 거리가 안 줄어듦"). 끼임이 감지된 다리는 성공으로 끝내지 않는다. 닿는 일 자체는 막지 못하고, 줄을 거짓으로 끝내는 일만 막는다.

## 7. 그 뒤 (12-09 저녁, 사용자 결정: 후보 A)

- 코드: `pode_fsm` 파라미터 `ahead_stop`(기본 false = main), `ahead_stop_m` 0.15, `ahead_stop_prefix` `clean_line_`. 시뮬 `gz.launch.py cleaner_ahead_stop:=true`(청소 로봇만). 커밋 57fc2fa4 · 5e03baaf · de3b0153(검토 두 차례 반영).
- 판 전 점검(거짓 멈춤): v7 청소 줄 14개 중심선은 모두 벽 · 진열대에서 0.113 m 이상 떨어져 있다(가장 가까운 곳: 줄 4와 진열대 0.113 m, 스캔 거르개 띠 안 · 줄 9~11과 동쪽 벽 0.117 m, 띠 밖). INSCRIBED 칸은 면에서 내접 반경 0.040 + costmap 칸 0.025 m 안이고, AMCL 옆 오차 0.035 m까지 더해도 0.100 m다. 그래서 AMCL 옆 오차로 거짓 멈춤이 날 줄은 없다고 본다(`line_clearance.py`, 학원 PC 스크래치).
- 판 기준: `docs/cleaner_simplify_criteria_2026-12-09.md` 4절. 결과: `ahead_stop.md`.
- 다음 일로 남김: 끼임 감지(odom은 가는데 scan 앞 거리가 줄지 않음). 앞길 정지는 라이다에 보이는 물체만 잡으므로, 낮은 물체에 닿았을 때 줄을 거짓으로 끝내는 일은 여전히 남는다.
