# 12-11 저녁 ~ 12-12 새벽 집 PC 창 3 보고 (주행 · 비교 판)

- 쓴 곳: 집 PC 창 3. 기간 12-11 19:00(사용자 지시 갱신) ~ 12-12 아침. 사용자는 12-12 02:5x에 취침하면서 "선택 · 결정은 자율로, 중요한 것은 보고에 남겨 push, 세 창이 끝나면 컴퓨터 종료"를 지시했다(창 2가 전달). 종료는 창 3이 맡았다.
- **main 병합 · 실물 · 배포는 12-12 02:40 지시 뒤로 하지 않았다.** 그 전에 사용자가 승인한 main 변경은 두 번이다(아래 1절).
- 로봇 접속 · 배포, 팀 저장소 push · 병합, Drive · Jira 수정은 하지 않았다.

## 0. 한눈에

| 일 | 브랜치 | 끝 SHA | 상태 |
|---|---|---|---|
| 좁은 틈 costmap H4 다시 재기 | `feat/narrow-gap-costmap-2026-12-11` → main | main `a3b81e005` | 3판 통과 → main 병합(12-11 20:1x, 사용자 조건부 승인), 진열대 틈 도구 고침 셋째까지 main(21:50 사용자 승인) |
| Smac 2D 50판(잠금 4번) | `exp/smac2d-2026-12-10` | `e1a68fd2d` | 50판 유효, "Smac 2D 후보"(차이 작음). 시연 기본은 NavFn 그대로 |
| A3h 80구간(잠금 5번) | `exp/mppi-a3h-2026-12-11` | `3052b8daf` | A3h1 · A3h2 모두 미달 → 월요일 후보는 A3g 그대로 |
| clean_tuck 4판(8.5번) | `analysis/clean-tuck-2026-12-11` | `918a97ac8` | 4판 중 장면이 생긴 판 1개(회전 없음, 최소 틈 2.70 cm) |
| A 네 계열 비교 150판(9번) | `exp/nav-families-rules-2026-12-11` | `beb4a74fc` | 끝. 표 · 한 쪽 정리 · 다섯 줄 요약, Codex 1회 반영. 12-12 낮 c_moving 접촉 정리 더함(14.2) |
| B 배포 nav 묶음 | `feat/demo-nav-1214` | `eeac89244` | 끝(push). 창 2에 확정 SHA · 쓰는 법을 알림(release/demo-1214에 넣는 것은 창 2) |
| C 월요일 nav 절 | `docs/monday-nav-1214` (`docs/monday_1214/nav.md`) | `2b892a54f` | 끝. 창 2에 넘김(창 2가 docs/monday-readme-1214에 합침) |
| D 감속 원인 분석 도구 | `analysis/slowdown-cause-2026-12-12` | `418106ca4` | 끝. 판 전 기준 커밋, 가짜 bag 시험 27 통과, 월요일 학원 PC에서 12-10 bag에 돌림 |
| (C 약속) 회전 · 멈춤 세기 도구 | `tools/turn-stop-count-2026-12-12` | `efb17aea8` | 끝. 정의 판 전 커밋, 시험 31 통과, 12-10 결과 표 |
| E 감속 회전 구간 shim | `feat/turn-band-shim-2026-12-12` | `e84710ee5` | 코드 · 시험 · 판 준비 끝(기본 꺼짐). 새벽 Gazebo 판은 도구 결함 둘로 멈춤(7.1). **12-12 13:1x 사용자 승인으로 한 번 돌아 판정 미달**(14.1) |


## 1. 12-11 저녁 일 (잠금 순서 1 · 4 · 5 · 8.5번)

### 1.1 좁은 틈 costmap H4 다시 재기 → main
- 새벽(12-11 03:37) H4 불합격의 원인은 실행기였다. 원본 H4 실행기가 "stop: ships 8, laps 1"에서 launch 묶음 전체에 SIGINT를 보내 pode_fsm 셋이 -2로 끝났다. 실행기를 고친 뒤(044f5cace: launch에만 SIGINT, summary.json 기다림) 다시 쟀다.
- 결과: 3판 통과, 진열대 최소 틈 2.63 · 2.37 · 2.15 cm, pode_fsm 죽음 0. 사용자의 조건부 승인대로 main을 fast-forward했다(64e16a2cf, 문서 고침 뒤 fca2b0403).
- 진열대 틈 도구 고침은 세 번 끝냈다(남은 한계 둘은 README). 21:50 사용자 답 "2 main 넣음"에 따라 main은 **a3b81e005**다.

### 1.2 Smac 2D (잠금 4번)
- `exp/smac2d-2026-12-10` 50판(열 칸 × 5), rtf 최소 1.00, 모두 유효. 판정은 "Smac 2D 후보"(시간 합 50.6 대 51.5 s, 회전 593 대 616°)인데 차이가 작다.
- 사용자 결정(12-11 21:5x): Smac 2D는 A3g 다음의 월요일 후보로 남긴다(e1a68fd2d). 시연 기본 planner는 NavFn 그대로다.
- costmap은 cherry-pick(1585835a7)으로 들였고 merge가 아니다. 제품 차이는 compute_bench.sh 한 줄뿐인 것을 확인했다.

### 1.3 A3h (잠금 5번)
- 80구간, rtf ≥ 0.994. **A3h1 미달**: v4s_wide에서 몸 거리 0.031 m < A3g 0.038 − 0.005, 속도 1.04배. **A3h2 미달**: two · hall · side에서 "회전 ≤ RPP + 1 s"를 못 채움, 속도 1.06배.
- 그래서 **월요일 후보는 A3g 그대로**다(`exp/mppi-a3h-2026-12-11` 3052b8daf).
- 판 전제 하나를 기준 문장대로 채우지 못했다: 기준은 "좁은 틈 costmap이 들어간 개인 main을 이 브랜치에 합친 뒤" 돌리라고 했지만, 실제로는 costmap 커밋 c66b51f09만 cherry-pick한 트리(1f906fccf)에서 돌렸다. costmap 값은 판 전 `check_setup.py`로 확인했지만, **main의 다른 변경(12-10 팀 dev 동기화 등)은 이 판 트리에 없다**. 그래서 이 결과는 "MPPI 실험 브랜치 + 좁은 틈 costmap"에서 잰 것이고, main을 합친 트리의 결과로 읽으면 안 된다(README에 그대로 적음).

### 1.4 clean_tuck (8.5번)
- `analysis/clean-tuck-2026-12-11` 918a97ac8. 4판 가운데 장면이 생긴 판은 1판(2판)이었고, 청소 로봇은 제자리 회전 없이 최소 2.70 cm 틈으로 비켰다.
- 3판은 23:09에 칸 가드가 끊었다(Windows 여유 4.4 GB, 약 375 s까지만 봄). 실행기는 판 전 기준의 글자대로 이 판을 유효로 셌고, 판 뒤에 무효 사유를 넓히지 않았다. 그래서 **"4판 중 1판"의 분모에는 시나리오를 끝내지 못한 3판이 들어 있다.** 무효 검사(`h4_judge.invalid`)는 실행기 자신의 사유만 보고 칸 가드의 멈춤을 잡지 못한다. 같은 검사를 H4 판정도 쓴다(12-11 H4 재시험에서는 그런 멈춤이 없었다). 이 한계는 고치지 않았다. 대신 사용자 23:3x 지시("막혀서 그만두기로 한 것은 다시 진행")에 따라 4판을 더 돌았다(12-12 02:09 ~ 02:15, 유효, clean_tuck 명령 없음).
- "1 cm 아래 틈 · 같은 모서리 반복 회전 없음"은 관측한 clean_tuck 구간(1 · 2판)에만 해당한다고 범위를 좁혔다(Codex 지적, 950ad6eb8 · 918a97ac8).

## 2. A 네 계열 비교 (잠금 9번)

- `exp/nav-families-rules-2026-12-11` 573fd8cf2, `results/2026-12-11/nav_families/README.md`.
- 12-12 02:16 ~ 04:12, 칸 1, 도메인 88, 실행기 9babb196f. 시나리오 다섯 × controller 다섯 × 6판 = 150판. 멈춘 controller · 칸 실패 · 다시 돈 칸은 없었다.
- 실시간 비 0.9 미만은 c_moving의 3판(DWB 0.73 · RPP 0.82 · RL+shim 0.89, 셋 다 ABORTED)이다. 기준대로 수만 적고 빼지 않았다. 창 1의 칸 2 헤드리스 판(03:19:42 ~ 03:23:55)과는 시각이 겹치지 않았고, 느려진 까닭은 모른다.
- 결과 요약(시연 결정에 쓰지 않는 기록):
  - 통로 장면 둘(a_hall, e_corridor)에서 다섯 모두 6/6. MPPI A3g의 도리도리가 RPP의 40 % 아래(a_hall 18 대 49 /분)이고 시간 · 몸 여유는 RPP와 비슷했다.
  - 마주 오는 로봇(d_robot): DWB · 감싸지 않은 RL 0/6(접촉 6판), RPP · A3g · RL+shim 6/6.
  - 건너는 사람(c_moving): 다섯 설정 모두 성공 4 ~ 5/6, 접촉 4 ~ 6판. 이번 다섯 설정으로는 풀리지 않았다. A3g는 이 장면에서 32.9 s로 가장 느렸고 제자리 회전이 11.6 s였다.
- Codex 문서 검토 1회: [확정] 넷(e_corridor를 "장애물 없음"으로 쓴 것, "controller만으로는 못 푼다"는 단정, RPP · DWB 회전 시간을 통로 값으로만 쓴 것, A3g 도리도리 비교가 c_moving에서 틀린 것)을 모두 고쳤다(573fd8cf2).

## 3. B 배포 nav 묶음 (`feat/demo-nav-1214`, main a3b81e005에서)

- 끝 **eeac89244**(커밋 일곱, 23파일). 서브에이전트(Opus)가 만들고 창 3이 확인 · push했다. 새 선택은 모두 기본 꺼짐이다. 진짜 부딪힘 검사(254, collision_cost)와 몸 모양 검사(consider_footprint)는 건드리지 않았다. `transport_cleaner/`(창 2 몫)도 건드리지 않았다.
- 들어간 것
  - `pode_delay_comp`를 exp/mppi-a3-real e1b30b503에서 들여오고 `deploy.sh` 꾸러미 목록에 넣었다(A3g의 DelayCompShim이 로봇에 가야 한다). deploy.sh 변경은 이것 하나다.
  - `pode/pode_nav_config/params/nav_ctl_blocks.yaml`: A3g 블록(b4b50866 mppi_a3.yaml 그대로)과 A3h1 블록(exp/mppi-a3h mppi_a3h.yaml 그대로, 기록 칸용). 창 3이 YAML로 읽어 두 블록이 원본과 같은 것을 확인했다.
  - `make_params.py --nav-ctl a3g|a3h1 --planner smac2d --local-inflation F,R`, `start.sh`의 `NAV_CTL` · `NAV_PLANNER` · `LOCAL_INFLATION`(한 줄로 고름), `MPPI_A3=g` = `NAV_CTL=a3g` 별칭, launch 인자 `goal_controller`.
  - `bag_record.sh`: 12-10 판의 `BAG_COSTMAP` · `BAG_MPPI_A3` · `BAG_IMU`와 새 `BAG_MAX_BYTES`(아래 8절).
  - LOCAL_INFLATION 범위 검사: 기울기 > 0, 반지름 ≥ local 발자국 외접 반지름(0.0845 m), 외접 반지름에서 팽창 비용이 0이 되는 기울기는 거절(Nav2처럼 발자국 padding을 모서리마다 적용).
- 창 3 확인(WSL 사본, 도메인 150 · 152)
  - 아무 선택도 주지 않은 `make_params.py` 출력이 main a3b81e005와 **바이트까지 같다**(nav2_params.yaml · avoidance.yaml sha256).
  - `--nav-ctl a3g --local-inflation 100,0.0875`는 local `cost_scaling_factor` 3.0 → 100.0, `inflation_radius` 0.15 → 0.0875 두 줄만 바뀐다. `--nav-ctl a3h1 --planner smac2d`는 두 블록과 `nav2_smac_planner::SmacPlanner2D`가 들어간다. `--local-inflation 100`은 rc 2.
  - 시험: nav_choice 107 통과, real_pode · real_pode_rl · bag_record · nav_config 실패 0, nav2 launch 186 통과. 실패 2는 main에도 있는 FollowWall launch 시험으로, 검증 사본에 `pode_follow_wall`을 빌드하지 않아 난 것이다. 시험 뒤 고아 ros2 프로세스 0.
  - 처음 다시 돌렸을 때 nav2 launch 시험 103개가 실패했는데, 원인은 검증 사본에 `pode_nav_config` 설치본이 없던 것이었다(`PackageNotFoundError`). `--packages-up-to pode_nav_config`로 칸 2에서 빌드한 뒤 위 결과가 나왔다.
- Codex: 서브에이전트가 세 번 고치고 검토했다(26e9a31ea · 7784dae3d · eeac89244, 모두 시험 먼저). 남은 두 지적은 동작에 영향이 없어 고치지 않았다: 기울기 제안값이 "0.0"으로 보이는 것은 외접 반지름 약 60 m에서만 생기고, 시험 정리의 `pkill -f` 경로는 pytest 임시 폴더 이름에 정규식 특수 문자가 들어가지 않는다. 세 번 규칙대로 넷째 검토는 하지 않았다.
- 바뀐 동작: `start.sh`는 make_params가 거절하면 exit 2(main은 1). 그래서 잘못된 SPEED · RL 정책 이름도 이제 2다.
- 로봇에서 확인하지 않은 것: `nav2_smac_planner` 설치 여부, 로봇 빌드. 기록 빈틈: `BAG_MPPI_A3=g`는 h1 블록 토픽을 녹화하지 않는다. 월요일 nav.md 9절에 같은 내용을 적었다(a4386b37c).

## 4. C 월요일 nav 절 (`docs/monday_1214/nav.md`)

- `docs/monday-nav-1214` 2b892a54f. 서브에이전트가 쓰고(149145c50 · bdf3349de, Codex 1회 [확정] 다섯 반영) 창 3이 고쳤다(49c027e45 · 2b892a54f). 창 2가 `docs/monday-readme-1214`에 합쳤다.
- 단계: 1 RPP 한 바퀴(배포 확인) → 2 A3g 다시 재기(12-10 README "남은 일" 1번 그대로: P-1, ABBA, 2바퀴 이상, 같은 장애물 셋, 충전한 배터리) → 5 Smac 2D 한 칸 → 8 A3h1 기록 칸(A3g와 같은 launch에서 번갈아, 시연 controller는 안 바꿈), 시간이 남으면 A3h2.
- 단계마다 칠 명령 · 통과 기준 · 대안 한 줄을 적었다. bag에는 local costmap · scan · cmd_vel · odom · tf가 들어간다(`BAG_COSTMAP=1 BAG_MPPI_A3=g`).
- 창 3이 넣은 것: 손 goal 도우미 `g()`가 run_a3.sh와 같은 꼴의 legs CSV 줄을 남긴다(`legs_init <TAG>`, 칸 이름 rpp_navfn · rpp_smac2d · a3g_navfn · a3h1_navfn · a3h2_navfn). Git Bash에서 가짜 ros2로 줄이 바르게 써지는 것을 확인했다.
- 출발 자세: pode2 = P-1 = 0.12 0.10 1.5708(0.38은 P-2). main의 bag_record.sh에는 costmap이 없다(B 브랜치에 들어감).

## 5. D 감속 원인 분석 도구

- `analysis/slowdown-cause-2026-12-12` 418106ca4(exp/mppi-a3-real e1b30b503 기반). 기준 `criteria.md`를 도구보다 먼저 커밋했다(e3ff6122f, 02:47).
- 시간 단계마다 (1) 몸 사각형 0.12 × 0.112 m 아래 최대 비용, (2) 명령을 time_steps × model_dt만큼 굴린 궤적 점의 비용 등급 비율(254 / 253 / 1~252 / 0, **근사**임을 문서에 적음), (3) 로봇 주변 costmap 칸 깜빡임 수를 낸다. 10~15 cm 표본을 느림(vx < 0.08) · 빠름으로 나눠 표로 낸다.
- 판정(결과 전 커밋): 느림의 253/254 비율 ≥ 빠름의 2배 → "비용 가설 지지", 아니면 "지지 안 함". 깜빡임은 기록만.
- Nav2 Jazzy CostCritic 근거: 1.3.13 `cost_critic.cpp` 30행 near_collision_cost 253 · critical_cost 300, 196 ~ 200행(발자국은 충돌 검사에만, 점수는 중심점 비용). 창 3이 `gh api ...?ref=1.3.13`으로 직접 대조했다.
- 12-10 bag 로그(abba.log:15 ~ 16, full.log:16 ~ 17)에 local costmap 토픽 구독이 있다. 메시지 수 · Hz는 월요일에 도구가 낸다.
- 가짜 bag 시험 27 통과(WSL). 월요일 명령(학원 PC, 로봇 · Gazebo 없음):
  `source /opt/ros/jazzy/setup.bash && python3 results/2026-12-12/slowdown_cause/slowdown_cause.py results/2026-12-10/mppi_a3_real/robot/1210_navfn_a3g_abba results/2026-12-10/mppi_a3_real/robot/1210_navfn_a3g_full` → `out/report.md`
- 알아 둘 차이: 10~15 cm 구간 끝 처리는 이 도구가 계획 끝점을, `clearance_speed.py`(exp/mppi-a3h 55행)는 구간 끝 odom 위치를 쓴다. 결과 전에 criteria.md에 적었다(418106ca4).

## 6. 회전 · 멈춤 세기 도구 (C에서 약속한 것)

- `tools/turn-stop-count-2026-12-12` efb17aea8. 정의(definition.md, 02:58)를 결과보다 먼저 커밋했다.
- 정의: 구간 [t0, t1] 안에서 첫 전진(tf)과 마지막 전진(tl) 사이에 시작한 제자리 회전 조각(cell_summary.rot_pieces) 가운데 0.3 s 이상만 센다. 멈춤은 odom |vx| < 0.01 · |wz| < 0.05가 0.5 s 넘게 이어진 것(tf ~ tl 안). 전진 명령이 없으면 "모름".
- Codex가 [확정] 하나를 짚었다: 실제 시계(약 1.8e9 s)에서 EPS 1e-9로는 0.300 s 조각을 놓친다. 시험을 먼저 쓰고 EPS 1e-6으로 고쳤다(efb17aea8). 재검토는 "정의와 다르게 세는 결함 없음". 시험 31 통과.
- 12-10 결과: A3g 한 바퀴에서 cart 구간 회전 4(1.07 ~ 1.71 s), trip 구간 3(1.19 ~ 1.35 s). 사용자가 본 "4 ~ 5번, 1 ~ 3 s"와 일부 맞는다. ABBA 3바퀴째 RPP는 대부분 1 s 아래로 맞지 않는다. [추측] is_rot(v == 0)가 v ≈ 0인 회전을 놓친다.
- 월요일 명령(`results/2026-12-10/mppi_a3_real`에서): `python3 scripts/turn_stop_count.py --summary summary/<요약>.csv --motion motion/<TAG> --csv out.csv`

## 7. E 감속 회전 구간 shim (디벨롭 D1, 기본 꺼짐)

- `feat/turn-band-shim-2026-12-12`(exp/mppi-a3h 3052b8daf 기반). 설계 · 판 전 기준(057225c5d, 02:50) → 시험 → 구현(c0cb664f7) → Codex 1회 고침(b4d8d0d0f, 지적 다섯) → Gazebo 준비(7fff0cba8).
- 사슬: RotationShim(켜면 문턱 75°) → TurnBandShim → TimingShim → DelayCompShim → MPPI. 29° 아래는 MPPI 그대로, 29 ~ 75°는 속도를 0.12에서 0.03 m/s로 직선으로 낮추며 경로 쪽으로 최대 1.0 rad/s, 75° 넘으면 지금처럼 제자리 회전. 원호 미리 보기: 몸 사각형이 원호를 쓸며 254에 닿으면 v/2 → v/4 → 제자리 회전 → MPPI로 넘김. 기존 검사는 그대로다.
- 빌드(칸 2, 03:10 ~ 03:15, 15꾸러미 rc 0), pytest 11 · gtest 16 통과, tb_check · check_setup 통과.
- 판정의 셈은 shim_metrics(cmd 기준)이고, 실물 도구(odom 기준)와 정의가 다르다. 둘을 바로 견주지 않는다.


### 7.1 Gazebo 판(잠금 3번): 못 돌고 멈춤

- 첫 시도(04:52:53, 커밋 b4d8d0d0f, 도메인 151): Gazebo launch가 바로 거절했다(`ROS_DOMAIN_ID='151': 43~101 사이로 정해야 한다`, `sim/fleet_gz_sim/fleet_gz_sim/isolation.py:29`). 사슬이 두 번 시도하고 멈췄다. 판 전 `check`는 dry 계획만 읽어서 잡지 못했다.
  - 고침 6829075d8: 실행기 기본 도메인 92(Codex "결함 없음"). 22:00 규칙(도구 결함 확정 · 기준과 제품 코드 그대로면 한 번 다시)에 따라 한 번 다시 돌았다.
- 다시 돈 판(04:55:32, 도메인 92): Gazebo는 떴지만 Nav2 노드가 모두 `Will not support aliasing at line 344`로 죽었다. 원인은 덮어쓰기 `mppi_turnband.yaml`의 YAML 앵커 · 별칭(아홉 쌍)이었다.
  - **규칙대로 Gazebo는 여기서 멈췄다**("다시 실패하면 멈추고 보고"). 창 3이 05:02에 사슬을 내리고 칸 1을 놓았다(남은 프로세스 · 도메인 92 노드 없음 확인).
  - 고침 8d280bfa5(다음 판을 위해): 덮어쓰기를 별칭 없이 다시 씀(값 같음), `tb_check`가 앵커 · 별칭을 오류로 냄(시험 먼저, 13 통과). rcl로 직접 확인: 옛 파일은 "Will not support aliasing at line 145"로 거절, 새 파일은 정상. Codex 검토: 코드 결함 없음, README가 "판을 돌리지 않았다"로 남은 것 하나([확정])를 고침(75d585458).
  - 헤드리스 확인(05:08 ~ 05:10, 칸 2, Gazebo 없음): Gazebo launch와 같은 함수(`launch_parts.sim_nav_params`)로 설정을 합쳐 controller_server를 configure했다. 옛 덮어쓰기는 합친 파일에 별칭 18개가 남아 같은 오류로 죽었고, 고친 덮어쓰기는 별칭 0개로 `inactive`까지 가며 `pode_turn_band::TurnBandShim`을 만들었다. activate · 주행 · Gazebo 전체 기동은 아직 보지 못했다.
- 판정: 유효 판 0, **판정 못 함**. A3g 대비 가던 중 회전 · 0.5 s 멈춤이 줄었는지는 아직 모른다.
- 다음에 돌린다면: `S=/mnt/c/Users/pjw/ros2camp/wt/turnband-1212/results/2026-12-12/turn_band/scripts; TB_COMMIT=fee38259d GZ_WATCH_WIN_MB=2048 bash $S/run_tb.sh run && bash $S/run_tb.sh judge`(칸 1, 약 11분). 같은 일에서 실패가 두 번 났으므로 돌릴지는 사용자가 정한다.

## 8. 느슨하게 한 기준 · 기본 켬 (빠짐없이)

1. **칸 가드 Windows 여유 문턱 `GZ_WATCH_WIN_MB` 4500 → 2048 MB**: 사용자 결정(12-11 23:29 "2기가로 문턱낮춰"). 환경 변수로만 줬고 코드 기본값 · 판 전 문턱(10000/12000) · WSL 문턱 1500은 그대로다. 이 문턱으로 돈 판: clean_tuck 4판, 네 계열 150판, 감속 회전 구간 판.
2. **`BAG_MAX_BYTES` 기본 켬(90000000)**: "새 동작은 모두 기본 끔" 원칙의 예외다. 근거는 사용자가 창 2에 준 지시(월요일 bag은 `--max-bag-size 90000000`로)이고, 기본 녹화 명령에 그 인자가 붙는다. 안전 검사가 아니라 녹화 파일 크기다. 0을 주면 예전처럼 나누지 않는다.
3. B의 Codex 셋째 검토 뒤 남은 두 지적을 고치지 않았다(3절). 동작을 깨지 않는다고 확인했다.
4. 감속 회전 구간 판을 같은 실패 두 번 뒤 한 번 다시 돌았다(7.1). 12-11 22:00 규칙의 허용 범위이고, 고침은 실행기 기본 도메인 한 줄이다(판정 기준 · 장면 · 제품 코드 그대로, Codex "결함 없음").
5. 판 전제를 기준 문장대로 채우지 못한 것: A3h 판은 "main을 합친 뒤" 대신 costmap 커밋만 cherry-pick한 트리에서 돌았다(1.3). 결론은 그 트리에 한정된다.
6. 알고도 고치지 않은 판정 한계: clean_tuck · H4의 무효 검사는 칸 가드 멈춤을 잡지 못한다(1.4). clean_tuck 3판은 기준 글자대로 유효로 셌다.
- 그 밖에 기준을 낮추거나 시험을 건너뛰거나 검사를 끈 것은 없다. 네 계열의 실시간 비 0.9 미만 3판은 판 전 기준대로 빼지 않고 수만 적었다.

## 9. 창 3이 자율로 정한 것 (사용자 02:5x 지시 "결정은 자율로, 중요한 것은 보고에")

1. nav.md 8단계 A3h1 기록 칸은 돈다(02:40 지시가 A3h 기준 6.2절 후보 규칙보다 뒤의 지시라서). A3g가 2단계에서 떨어지면 하지 않는다.
2. nav.md 2.1절 대안은 (가)(run_a3.sh 사본)를 먼저 쓰기로 했다. 다만 B가 `MPPI_A3=g`를 받으므로 (가)도 필요 없게 됐다(a4386b37c).
3. 손 goal 칸도 legs CSV를 남기도록 `g()`를 바꿨다(cell_summary.py가 그대로 읽게).
4. 가던 중 회전 · 0.5 s 멈춤을 세는 도구를 따로 만들었다(6절). 정의는 결과 전에 커밋했다.
5. B에 `MPPI_A3=g` 별칭, `NAV_CTL=a3h1`이면 두 블록을 함께 넣기, 12-10 bag 변수 들여오기를 요청했다.
6. 감속 회전 구간 실행기의 도메인을 92로 고치고 한 번 다시 돌았다(7.1).
7. 네 계열 README의 비교 문장 넷은 Codex 지적대로 표가 보여 주는 범위로 좁혔다.

## 10. 사고와 교훈

- **B 시험이 남긴 고아 프로세스 24개**: 서브에이전트가 "고치기 전" 확인으로 main의 bag_record.sh에 새 시험을 돌렸고, main 판은 새 변수를 몰라 가짜 `ros2 bag record`를 띄운 채 시험이 실패했다(pytest-175 ×16, pytest-179 ×8, 부모 /init). 창 1이 찾았고 창 3이 04:01에 정리했다(남은 것 0). 서브에이전트가 시험마다 가짜 녹화기를 끄는 fixture를 넣었다(380ccb8b8). 이후 시험 뒤 고아 0을 매번 확인했다.
- **네 계열 헤드리스 확인이 남긴 controller_server**(PID 243404, 도메인 146, 4시간): 창 2가 찾았고 02:11에 INT로 내렸다.
- **감속 회전 구간 첫 시도 실패**: 실행기 기본 도메인 151이 시뮬 격리 검사 범위(43~101) 밖이었다. 판 전 `check`가 dry 계획만 읽고 launch를 띄우지 않아 잡지 못했다. 교훈: 새 실행기의 도메인은 `isolation.py` 범위에서 고르고, 판 전 확인에 launch 격리 검사 한 번을 넣는다.
- **B 검증의 첫 실패 103개**: 코드가 아니라 검증 사본에 설치본이 없어서였다. launch 시험은 `--packages-up-to`로 빌드한 설치본을 source해야 한다.
- 실행기 기록의 "commit -dirty"와 "fatal: not a git repository"는 WSL git이 Windows worktree를 못 읽어서 나는 줄이다. 판의 커밋은 `TB_COMMIT`(commits_tb.txt) · Windows git으로 따로 적었다.

## 11. 다른 창 결과 (창 3이 받은 알림 기준)

- 창 1: 04:01 "끝, push 완료". feat/fw-corner-arc-1214 95590d6e8, docs/monday-cleaner-1214 7b9d6acdb, feat/rotate-safe-2026-12-10 835f9bbb0, exp/person-model-gz-2026-12-10 8cb563945, 보고 docs/home-2026-12-12-win1 c2535f186.
- 창 2: 팀 dev H4 3판(칸 1, 04:13:46 ~ 04:48:33): 1판 기능 합격, 2판 `h4:wall_shelf_gap_over_0` 불합격, 3판 도크 판정 불가(dock.json 없음, 실행기 쪽 일) → 팀 dev 병합 조건을 못 채워 병합하지 않았다.
  - 2판 원인(창 2 분석, origin/analysis/h4-1212-fail 283f7ed60): 청소 로봇이 진열대 쪽에 붙어 선 뒤(면에서 clean_tuck_clear_m 0.03 + 반폭 0.056 = 0.086 m) 제자리에서 −50° → −75° 돌 때 뒤 모서리가 0.0845 m까지 나가 shelves[2] 남쪽 면에 최대 2.0 mm 겹쳤다. 계획 자리에서도 여유가 1.5 mm뿐이다. tuck.py · 붙어 서기 값은 main과 같아 release에도 들어간다. 창 2는 시연 설정을 바꾸지 않고 월요일 시트에 "붙어 선 뒤 제자리 회전 때 진열대 쪽 확인"을 적는다.
  - release 회귀(잠금 2번)는 feat/demo-nav-1214 확정을 기다렸고, 창 3이 05:0x에 eeac89244를 알렸다. 창 2 알림(05:0x): `release/demo-1214` = 09793918e(main a3b81e005 + demo-nav eeac89244 + 원호 95590d6e8 + 1284ed4ed + 프로필 b66bc9035 + md5_check가 pode_delay_comp도 보게 한 고침). 헤드리스 회귀 뒤 칸 1에서 Gazebo(운반 1 · H4 1 · 청소 칸 2, 도메인 86 · 87 · 88). 결과는 창 2 보고서에 있다.
  - nav.md 고침 785083a17은 창 2가 `docs/monday-readme-1214`에 합쳤다(e91b3f599).
  - 창 2 알림(05:28:10 칸 1 놓음): release/demo-1214 09793918e Gazebo 회귀 합격. R5 운반 1판 PASS(8/8, 225.6 s, 접촉 0, 도크 실패 0), R6 H4 1판 PASS(O_IN 87.8 s, 벽 · 진열대 틈 0.024), R7 청소 RPP + 가장자리 1 + 원호 0.12 2/2 PASS(가장자리 4/4, LAPS_END, 벽 틈 0.0177 · 0.0155 m, 진열대 0.043 · 0.038 m). 헤드리스 회귀는 그 시각에 아직 도는 중이었다.
  - 잠금 순서 4번(그 밖의 디벨롭 Gazebo): 창 3에 준비된 판이 없어 쓰지 않았다. 감속 회전 구간은 같은 실패 규칙으로 멈춘 일이라 다시 돌리지 않았다(12절 1번).

## 12. 사용자가 정할 것

1. **감속 회전 구간 Gazebo 판을 다시 돌릴지**(7.1) → 12-12 11:45 사용자 승인으로 한 번 돌았고 판정 미달이다(14.1). 아래는 그 전의 글이다. 도구 결함 둘(도메인 · YAML 별칭)을 고쳤고, 헤드리스로 controller_server가 TurnBandShim 사슬을 configure하는 것까지 봤다. Gazebo에서 Nav2 전체가 뜨는 것은 아직 보지 못했다. 돌리면 약 11분, 칸 1. 월요일 실물에는 어차피 넣지 않는다.
2. **청소 로봇 붙어 서기 여유**(창 2 분석, 11절): 붙어 선 자리에서 제자리 회전하면 뒤 모서리가 진열대 면까지 1.5 mm(계획 자리 기준) 여유뿐이고, 팀 dev H4 2판에서 2.0 mm 겹쳤다. `clean_tuck_clear_m` 0.03을 올릴지, 붙어 선 뒤 회전을 막을지는 시연 설정을 건드리는 일이라 사용자 결정이다. 창 2는 월요일 시트에 "붙어 선 뒤 제자리 회전 때 진열대 쪽 확인"만 적었다.
3. **`BAG_MAX_BYTES` 기본 켬 유지**(8절 2): 월요일 bag이 90 MB 조각으로 나뉜다. 분석 도구는 폴더째 열면 모두 읽는다. 끄려면 `BAG_MAX_BYTES=0`.
4. **월요일 Smac 2D 칸**: 로봇에 `nav2_smac_planner`가 깔려 있는지 아무도 확인하지 않았다. nav.md 9절에 확인 명령을 적었다. 없으면 5단계를 건너뛴다.
5. **네 계열 비교의 쓰임**: 포트폴리오 · 학습 기록으로만 썼다. 건너는 사람 장면(모든 계열 접촉 4 ~ 6판, 사람 대역 접촉만은 3 ~ 6판, 14.2)을 더 파고들지는 정하지 않았다.
6. **A3h 판 전제**(1.3): 기준 문장은 "main을 합친 뒤"였는데 costmap만 cherry-pick한 트리에서 돌았고 main의 다른 변경(12-10 팀 dev 동기화 등)은 빠졌다. 결론(A3g 유지)을 그대로 받을지, main을 합친 트리에서 다시 잴지.
7. **칸 가드 멈춤을 무효로 치는 검사**(1.4): clean_tuck · H4 판정의 무효 검사가 칸 가드 멈춤을 잡지 못한다. 다음 판 전에 고칠지(판정 기준 변경이므로 판 전에 커밋해야 함).

## 13. 마무리

- 창 1: 04:01 "끝, push 완료"(11절).
- 창 2: 마지막 push 05:32(`docs/monday-readme-1214` b6da36377, 보고 `docs/report_2026-12-12_win2.md`). 창 3은 창 2의 끝 알림을 받기 전에 아래 재부팅을 맞았다.
- **컴퓨터 종료는 창 3이 하지 않았다.** 05:41:09에 Windows 업데이트(`C:\WINDOWS\uus\AMD64\MoUsoCoreWorker.exe`, NT AUTHORITY\SYSTEM, 사유 "운영 체제: 서비스 팩(계획됨)", 다시 시작)가 컴퓨터를 다시 시작했다(시스템 로그 1074 · 6006). 그 시각에 칸 1 · 칸 2는 비어 있었고 창 3의 판 · 빌드도 없었다. 창 3의 결과 · 기록 · 보고는 05:10까지 모두 push돼 있었다.
- 12-12 11:31에 이 세션이 다시 열렸을 때 사용자가 컴퓨터를 쓰고 있었다(창 1이 사용자 요청으로 칸 1 사용). 그래서 종료하지 않았다.

## 14. 12-12 11:45 지시 (사용자 외출 중, 13:2x 끝)

지시 요지: 집 PC Gazebo 잠금 순서를 1 붙어 서기 장면 5판(창 1) → 2 팀 dev H4 3판(창 2) → 3 release/demo-1214 다시 만든 뒤 회귀(창 2) → 4 감속 회전 구간 Gazebo 한 번(창 3) → 5 그 밖 디벨롭으로 바꿨다. 창 3 일은 A 감속 회전 구간 Gazebo 한 번(사용자 승인, 이번에도 실패하면 고치지 말고 멈춤, 월요일에는 안 씀), B c_moving 접촉 정리(기록만), C 창 2가 release를 다시 만들면 nav.md 맞추기다. 원칙(시연 설정 고정, 새 동작 기본 꺼짐, 254 · collision_cost · consider_footprint 손대지 않음, 같은 실패 두 번 규칙, 판 전 기준 커밋)과 "main 병합 · 실물 · 배포 금지", "끝나면 보고 push, 컴퓨터는 켜 둠"은 그대로다.

### 14.1 A 감속 회전 구간 Gazebo (끝, 판정 미달, `feat/turn-band-shim-2026-12-12` e84710ee5)

- 판 전 확인(12:0x, WSL, `wt/turnband-1212` fee38259d, 빌드 `~/gg_build/turnband`): `isolation.problems()` 통과(도메인 92, LOCALHOST, `~/gz_runs`에 Fast DDS 파일 없음), 도메인 92를 쓰는 프로세스 없음, `run_tb.sh check`에서 `check_setup: OK` · `tb_check: OK`(덮어쓰기 YAML 별칭 0 포함). 설치본의 덮어쓰기 파일은 worktree 파일을 가리키는 링크이고 별칭 0개였다. 앞 시도 기록은 `~/gz_runs/turn_band_2026-12-12_try2_alias`로 옮겼다.
- 판: 13:11:19 칸 1 잡음 → 13:21:05 끝(rc 0), 판정 13:21:17. 명령은 7.1절 그대로(`TB_COMMIT=fee38259d GZ_WATCH_WIN_MB=2048 bash $S/run_tb.sh run && bash $S/run_tb.sh judge`), 판 전 기준은 바꾸지 않았다. 칸 가드 pre ok · post clean. 두 controller 각 5판 유효, 실시간 비 모두 1.000.
- **판정: 미달.** 판 전 기준 일곱 항목 중 두 항목을 못 채웠다.

| 항목 | 판정 | TB | A3g |
|---|---|---|---|
| TB 성공 5/5(조임) | 채움 | 5/5 | 5/5 |
| 가던 중 제자리 회전 < A3g | 채움 | 14 | 25 |
| 0.5 s 넘는 멈춤 < A3g | **못 채움** | 7 | 2 |
| 닿음 0 | **못 채움** | 2 | (5) |
| 몸 최소 거리 ≥ A3g − 0.005 m | 채움 | 0.001 | 0.000 |
| 구간 시간 ≤ A3g | 채움 | 평균 29.89 s | 평균 37.69 s |

- 참고(판정 항목 아님): 제자리 회전 시간 합 TB 46.3 s · A3g 63.6 s, 멈춤 시간 합 TB 13.4 s · A3g 18.2 s. TB는 0.5 s 넘는 멈춤이 더 잦았지만 멈춘 시간의 합은 더 짧았다. "닿음"은 판정 지표로 몸과 장애물 면 거리 0.005 m 이하인 사건이다. A3g도 5판 중 4판에서 이 지표에 걸렸고(그중 0 · 1판은 몸 최소 거리 0.000 m), 이 좁은 틈 장면은 기준 controller도 지표에 걸리는 장면이다.
- 추측: TB의 원호 검사가 감속 구간에서 회전 대신 멈춤을 고르는 때가 있어 0.5 s 넘는 멈춤이 늘었을 수 있다. 확인하지 않았다.
- 지시대로 여기서 멈췄다. 기준 · 장면 · 코드는 바꾸지 않았고 다시 돌리지 않는다. TB는 기본 꺼짐 그대로이며 월요일 실물에 넣지 않는다.
- `chain.log`의 "commit -dirty"는 사슬이 WSL git으로 커밋을 읽지 못해 빈 값이 찍힌 것이다. 돈 커밋은 `commits_tb.txt`의 fee38259d이고 판 전 worktree는 깨끗했다.

### 14.2 B c_moving 접촉 정리 (끝, `exp/nav-families-rules-2026-12-11` beb4a74fc)

- 무엇: 네 계열 비교의 c_moving 30판 기록(WSL `~/gz_runs/nav_families_2026-12-11/c_moving/legs`)에서 접촉 사건을 하나씩 뽑았다. Gazebo는 쓰지 않았다. 몸 · 장애물 · 문턱 · 사건 셈은 report.py와 같고, controller별 접촉 판 수가 본 표와 같다(사건 77: 사람 63 · 카트 13 · 진열대 1). 결과 `results/2026-12-11/nav_families/c_moving_contacts/`(contacts.py · contacts.csv · test_contacts.py · README.md).
- 확인한 것:
  - 사람 대역과 닿은 판은 설정마다 6판 중 3 ~ 6판(DWB 6, RPP 5, MPPI A3g 5, RL 4, RL+shim 3)이다. 12절 5번의 "4 ~ 6판"은 카트 · 진열대 접촉을 함께 센 것이다.
  - 사람 접촉 63건 중 57건은 사람 쪽이 더 빨리 다가왔다. 3건(DWB, 출발 뒤 약 9 s)은 로봇이 0.10 ~ 0.12 m/s로 달리는데 사람이 로봇 앞 오른쪽에서 걸어 들어와 로봇 쪽이 더 빨리 다가갔다. 3건(RL 5판)은 서 있는 로봇의 뒤 모서리를 사람이 스쳤다.
  - 판마다 첫 사람 접촉 23판은 모두 접촉 전 0.5 s 안에 로봇이 움직였고(17판은 로봇도 사람 쪽으로 다가감), 로봇이 접촉 전 0.5 s 동안 서 있던 26건은 모두 첫 접촉 뒤의 접촉이다.
  - 카트 접촉 13건 중 12건은 로봇이 카트 쪽으로 다가가지 않았고, 10건은 로봇이 동쪽에서 25° 넘게 돌아 있었다. 진열대 접촉 1건(RPP 3판)만 대역 없이 로봇의 제자리 회전이 만든 것이다.
- 추측(판 기록으로 확정 못 함): 로봇이 사람을 보고 느려졌는지, 닿지 않고 지나간 접근이 얼마나 되는지는 이 기록으로 알 수 없다. costmap · controller 안쪽 기록은 남기지 않았다.
- 창 2에 넘김: 월요일 운영 규칙 "시연 중 사람이 로봇 바로 앞을 가로지르지 않는다"의 근거 단락(README "창 2에 넘긴 단락"). 창 2가 `docs/monday_1214/README.md` 7단계에 넣었고, 고친 판 두 번(숫자 · 문장, 한 구절)을 다시 보냈다.
- Codex 검토 세 번(코드 고침 3회 상한까지):
  - 1차(5a17dc533): [확정] 다섯 건, 모두 맞음. 속도를 접촉 앞뒤 0.2 s 평균으로 구해 접촉 뒤 자료가 섞였다(서 있던 로봇을 0.05 m/s로 셈). README의 "63건 모두 사람이 줄였다" · "첫 접촉 18판" · "모든 설정 4 ~ 6판" · 인과 단정이 틀렸다. 시험부터 쓰고 고침(e3f41ab46).
  - 2차(e3f41ab46): [확정] 셋 + 문서 둘. 창 시작 경계 앞 표본, 접촉 뒤 대역 자세 · 명령을 썼다. 시험 2개를 더해 고치기 전 실패를 보고 고침(22b6e9340, 4 passed). 단락의 "걸어오면 닿는다"를 "닿은 경우가 많았다"로 줄였다.
  - 3차(22b6e9340): [확정] 셋. 이 30판 결과를 바꾸지 않아(첫 명령 ≤ 0.100 s · 첫 대역 표본 ≤ 0.044 s, 가장 이른 접촉 8.5 s, 참 자세 표본 간격 ≤ 0.052 s) 코드는 고치지 않고 README 한계에 적었다. "0.5초 넘게 서 있던"만 "접촉 전 0.5초 동안 서 있던"으로 고쳤다(beb4a74fc). 다른 판 기록에 이 도구를 쓰려면 앞선 표본이 없을 때의 처리와 `events()` 전체 시험부터 고쳐야 한다.

### 14.3 C nav.md를 새 release에 맞추기 (할 일 없이 끝)

- 창 1의 붙어 서기 장면 5판이 판 전 기준 글자대로 불합격이었다(창 2 알림: 유효 4판, 5판에서 CLEAN_LAPS_END 없음. 청소 로봇이 "no place out of its way"로 집에 세 번 갔고 바퀴를 끝내기 전에 시나리오가 끝남. 붙어 서기 틈 · 접촉 항목은 모두 통과). 사용자 지시("창 1의 B가 떨어졌으면 C는 돌지 말고 보고")대로 창 2가 잠금 2 · 3번(팀 dev H4 3판, release 다시 만들기 · 회귀)을 건너뛰었다.
- 그래서 main 병합도 release 다시 만들기도 없고, **월요일 후보는 `release/demo-1214` 09793918e 그대로**다. nav.md는 고치지 않았다.

### 14.4 창 3이 놓친 것: 09793918e 회귀 R2 불합격의 원인

- 창 2 알림: 09793918e 회귀의 R2 불합격은 창 3의 B 묶음 커밋 5e10093fe(`bag_record.sh` 토픽 변수) 뒤 `tools/test/test_coverage_report.py`가 명령 줄의 `"$3"`을 토픽 이름으로 읽은 낡은 시험 탓이다.
- 창 3이 확인한 것: a3b81e005의 명령 줄 토픽 목록 `scan|odom|cmd_vel|amcl_pose|particle_cloud|plan|plan_kept|tf|tf_static|state`과 eeac89244의 `topics='...'` 기본 목록이 같다. 실물 녹화 토픽은 바뀌지 않았고 시험만 낡았다. 창 2의 고침 `fix/bag-topics-test-2026-12-12` 798c1e61a(eeac89244 위, 시험 한 파일)는 기본 목록 줄을 읽고 `$`로 시작하는 토픽이 없는지 본다.
- 교훈: 3절 B 검증에서 nav_choice · real_pode · bag_record · nav_config · nav2_launch 시험만 돌렸고 `tools/test` 전체는 돌리지 않았다. 공용 스크립트를 바꾸면 그 스크립트를 글자로 읽는 시험까지 `grep -rl <파일 이름> tools pode sim`으로 찾아 돌린다.

### 14.5 잠금 · 알림 기록

- 11:4x 창 1 칸 1 잡음(사용자 요청 청소 로봇 다시 보기, 도메인 74) → 11:58 놓음(남은 프로세스 없음).
- 12:3x 창 1 칸 1 잡음(잠금 1번, 붙어 서기 5판, `fix/clean-tuck-clear-1212` 8af297af2, 도메인 89) → 13:08:47 놓음.
- 13:1x 창 2 알림: 잠금 2 · 3번 건너뜀. 13:11:19 창 3 칸 1 잡음(잠금 4번) → 13:21:05 놓음(남은 프로세스 0). 잠금 5번(그 밖 디벨롭)은 창 3에 준비된 판이 없어 쓰지 않았다.
- 창 2 끝 알림: push 완료, 보고 `docs/monday-readme-1214` 99f4d99bf의 `docs/report_2026-12-12_win2.md` 0절, 월요일 시트 같은 브랜치 `docs/monday_1214/README.md`(주차를 E-x에서 후진으로 고침, 원호 0.12의 Gazebo 범위 고침). 창 2는 오늘 낮에 칸을 잡지 않았다.
- 컴퓨터는 켜 둔다(11:45 지시).
- 재부팅 뒤 다른 창의 세션 주소가 바뀌어 창 2로 처음 보낸 메시지가 실패했다(ENOINBOX). 세션 이름으로 다시 보내 닿았다.

### 14.6 사용자가 정할 것 (11:45 지시에서 새로 생긴 것)

1. **감속 회전 구간 shim(TB)을 어떻게 할지**: 판 전 기준으로 미달이다(0.5 s 넘는 멈춤 7 vs 2, 닿음 2). 가던 중 회전 · 구간 시간 · 닿음 수는 A3g보다 나았다. 기본 꺼짐으로 브랜치에 남겨 둘지, 멈춤을 줄이는 설계를 다시 할지, 접을지. 기준 controller도 "닿음"(5 mm 이하) 지표에 걸리는 장면이라 "닿음 0" 항목을 장면에 맞게 다시 정할지도 함께 정해야 한다(판 뒤 기준 바꾸기가 아니라 다음 판 전 기준).
2. **c_moving 운영 규칙 단락**(14.2): 창 2가 월요일 README 7단계에 넣었다. 사람이 건너는 규칙을 시연 진행자에게 어떻게 알릴지.

### 14.7 Codex 검토 (문서 한 번씩)

- 보고 14절(4b002920c..967bbbccb): "결함을 발견하지 못했습니다".
- 감속 회전 구간 결과 README(fee38259d..711774777): [확정] 한 건. "A3g도 4판에서 닿았다", "기준 controller도 닿는 장면"이 실제 접촉처럼 읽히지만 판정의 닿음은 거리 5 mm 이하 사건이고, A3g 3 · 4판과 TB 0 · 4판은 몸 최소 거리가 0보다 크다(0.8 ~ 4.9 mm). 맞아서 README(e84710ee5)와 이 보고 14.1 · 14.6절을 지표 말로 고쳤다. 판정은 그대로다.
