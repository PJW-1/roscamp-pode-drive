# A3g + NavFn / Smac 2D Gazebo 다시 (12-13 창 3, 사용자 12-13 18:30 지시 C)

판을 돌기 전에 1 ~ 3절을 커밋한다. 결과를 본 뒤에는 기준을 바꾸지 않는다. 결과는 4절에 판 뒤에 적는다.

## 1. 지시와 다른 판과의 관계

- 지시(사용자 12-13 18:30 C): "Smac 2D 정식 판 다시: 12-12 판(`exp/a3g-smac2d-gz-2026-12-12`)과 같은 여섯 장면 × 5판 × 두 계획기(A3g + NavFn, A3g + Smac 2D). 판 전 기준은 12-12 기준 그대로이고, 조건만 새 시뮬 AMCL과 실물 폭 바퀴다. 결과가 '후보'면 월요일 5단계를 'A3g + Smac 2D 기록 칸'으로 둘지 사용자가 정한다."
- 12-12 판 결과는 "후보 아님"이었다(`results/2026-12-12/a3g_smac2d/README.md`). 이 판은 그 판을 바뀐 시뮬 조건 둘로 다시 돈다.
- 결과 쓰는 법: **후보**면 월요일 5단계를 "A3g + Smac 2D 기록 칸"으로 둘지 사용자에게 묻는다(이 창은 정하지 않는다). **후보 아님 · 판정 불가**면 5단계는 그대로(NavFn) 두고 결과만 기록한다. main 병합 · 실물 · 배포는 하지 않는다.

## 2. 판 전 기준

### 2.1 12-12 기준 그대로

- 판정 · 유효 판 · 다시 돌기 · 지표 · 멈춤 규칙은 **`results/2026-12-12/a3g_smac2d/criteria.md` 4 ~ 6절과 9절의 판 전 해석 그대로**다. 같은 판정 도구(`results/2026-12-12/a3g_smac2d/scripts/judge.py`, 시험 `test_judge.py`)와 같은 계획 파일(`plan.txt`: 장면 여섯 × 두 설정, 칸마다 A3g 5판, 장면마다 앞 설정을 바꿈), 같은 장면 · 덮어쓰기 파일(`scenes/`, `overrides/a3g_navfn.yaml` · `a3g_smac2d.yaml`)을 쓴다. 이 폴더에는 그 파일들을 옮기지 않는다.
  - 후보 = 1 안전(여섯 장면 모두 Smac 2D 칸 유효 5판 성공, 접촉 0판, 10 s 멈춤 0번, 카트 · 모서리 몸 최소 거리 Smac 2D ≥ NavFn − 0.005 m) ∧ 2 가던 중 제자리 회전 30판 합 Smac 2D < NavFn ∧ 3 장면별 평균 구간 시간 합 Smac 2D ≤ NavFn. 판정 도구 끝 코드 0 후보, 1 후보 아님, 2 판정 불가.
  - 유효 판 = 구간 기록이 있고, 실시간 비 ≥ 0.9이고, 참 자세(와 카트가 있으면 카트 궤적)가 잰 구간을 덮는 판. 무효 판은 `<칸>_r1`로 한 번 다시 돈다.
  - 멈춤: 불합격은 기록하고 뒤 칸은 이어서 돈다. 같은 일에서 같은 실패(도구 · 안전)가 두 번일 때만 멈춘다(사용자 12-12 15:00, 12-13 18:30).
- 공통 조건도 12-12와 같다: controller A3g(`FollowPathMPPI_G_settle_A3_e_f_g`) 하나, 명령 응답 모형 `v_delay=0.03,v_tau=0.065,w_delay=0.03,w_tau=0.072`, 각가속도 한계 20 rad/s², odom 30 Hz, 전역 1 cm 지도(`nav_map_variant:=a1`), 라이다 잡음 0.003, `mppi_auto:=false`, 길 유지 켬, 돌아가기 RPP(재지 않음), ROS 도메인 92, localhost만, 칸 1 잠금.

### 2.2 바뀐 것: 트리와 시뮬 조건 둘

- 트리: 브랜치 `exp/a3g-smac2d-real-1213`.
  - 바탕 `origin/release/demo-1214b` **91efe5603**(12-12 판의 823741704 뒤 release가 바뀐 것 가운데 시뮬에 닿는 것은 시뮬 AMCL 실물 값 `da809e796` · `7c9fd2652`이고, 나머지는 ZoneWorld · 관제 시험과 실물 쪽이다).
  - 12-12 판 브랜치를 merge(`ea405a36b`: 시험 도구 · 명령 응답 모형 · 각가속도 · odom 주기 연결. 충돌 한 곳 `launch_parts.pode()` 서명은 `sim_amcl`과 `angular_accel` · `odom_hz`를 모두 남김).
  - 실물 폭 바퀴 커밋 둘을 cherry-pick(`753fe3f48` = main `7af9af742`, `61980c01e` = main `0baa380b1`. B2 Gazebo 확인 합격, `results/2026-12-13/real_wheel/` on main).
  - 로봇 코드(`pode/`) · 실물 도구(`tools/real_pode/`) · 지도는 91efe5603 그대로다.
- 바뀐 조건(사용자 지시의 "조건만"):
  1. **시뮬 AMCL = 실물 값**(`sim_amcl:=real`): 시뮬 Nav2 설정이 AMCL 블록을 실물 `pode_nav_config/params/nav2_params.yaml` 그대로 쓴다. 12-12 판은 옛 시뮬 값(`z_hit` 0.95, `z_rand` 0.05, `max_beams` 120, `laser_max_range` 12.0, `update_min_d` · `update_min_a` 0.05)이었다.
  2. **바퀴 충돌 모양 = 실물 폭**(`wheel_shape:=real`): 바닥에 닿는 원판(disc와 같음)에 바닥에 닿지 않는 고리를 더해 바퀴 포함 폭 0.112 m. 12-12 판(청소 로봇 없는 one_pode)은 sphere(폭 15.3 cm)였다.
  - `run.sh`는 두 값을 기본값에 기대지 않고 `TUNE_LAUNCH_EXTRA="nav_map_variant:=a1 wheel_shape:=real sim_amcl:=real"`로 적어 준다.
- 판 전 확인(`scripts/run.sh check`, 통과해야 시작): 12-12 `check.py`(설치본이 이 트리와 같음, xacro 각가속도 · odom, 덮어쓰기 · 장면이 만드는 스크립트 결과와 같음, 계획기 플러그인 · A3g 블록) + `scripts/cond_check.py`(바퀴 모양 도구가 이 트리 파일이고 기본이 real, 설치본 `one_pode.launch.py`의 `wheel_shape` · `sim_amcl` 기본이 real, 설치본 xacro를 real 바퀴로 바꾸면 폭 0.112 m, `sim_amcl` real은 AMCL 덮어쓰기가 빔).
- **판 중 조건 기록(이 판에서 더함, 조임):** 판 중에는 ROS를 부르지 않는다(사슬의 칸 앞 확인이 도메인의 노드를 보면 멈추므로).
  - AMCL · 계획기: 시뮬 launch는 합친 Nav2 설정을 `/tmp/nav2_params_sim_pode1_<launch pid>.yaml`로 노드에 넘긴다(`launch_parts.py`). `record_conditions.py watch`가 사슬과 함께 돌며 칸 launch 출력(`launch_<try>.out`)의 로그 폴더 pid로 그 파일을 찾아 `$AS_ROOT/conditions/<칸>/`에 복사한다(파일 복사만).
  - 바퀴: 칸 bag에 `/pode1/robot_description`을 더 담는다(`BENCH_BAG_REGEX`에 한 토픽 더함, 12-12와의 차이는 이것뿐).
  - 판 뒤 `record_conditions.py table`이 칸마다 벤치가 쓴 launch(가장 큰 try 번호)의 설정 파일과 bag을 읽어 가른다.
  - 기록이 있는 칸에서 바퀴가 실물 폭이 아니거나(`conditions.wheel_verdict`: 바퀴마다 원통 둘, 원통 축이 바퀴 축과 나란함, 폭 0.112 ± 0.001 m), 옛 시뮬 AMCL 키 여섯(`conditions.LEGACY_KEYS`)이 실물 블록과 다르거나, 계획기가 칸 이름과 다르면 **그 칸은 무효**다. 그 칸 폴더를 `$AS_ROOT/badcond_<칸>_<시각>`으로 옮기고, 같은 이름으로 5판 전체를 다시 돈다(사슬은 없는 칸만 돈다). `run.sh judge`는 조건 표에 어긋난 칸이 있으면 판정을 내지 않고 끝 코드 3으로 끝난다(12-12 판정 도구는 조건 기록을 읽지 않으므로 그 앞에서 막는다).
  - 기록이 없는 칸(읽기 도구 실패)은 판 전 확인으로 대신하고, 결과에 "기록 없음"으로 적는다(판정에 쓰지 않음).
  - 실물 블록과 다른 다른 AMCL 키(예: 시작 자세, `use_sim_time`)는 기록만 한다.

### 2.3 한계

- 12-12 criteria.md 8절 그대로다(시뮬 시험 도구에 기댐, 로봇 한 대, 5판).
- 이 판은 조건 둘을 함께 바꾼다. 12-12 판과 결과가 다르면 어느 조건 때문인지는 이 판으로 가를 수 없다.

## 3. 실행

```bash
# Git Bash
AS_COMMIT=$(git -C C:/Users/pjw/ros2camp/wt/smacreal-1213 rev-parse --short HEAD)
# WSL(스크립트 파일로): AS_COMMIT=<위 값> bash results/2026-12-13/a3g_smac2d_real/scripts/run.sh run
```

- 설치본 `~/gg_build/smacreal`(12-13 18:49 ~ 18:53 빌드, 14개 패키지, `--symlink-install`), 원자료 `~/gz_runs/a3g_smac2d_real_2026-12-13/`.
- 칸 1 잠금 순서(사용자 12-13 18:30): 창 3 실물 폭 바퀴 확인 → 창 1 clean_avoid 기본 띠 판 → **창 3 이 판** → 창 1 돌아가기 고침 판 → 창 3 라티스 → 창 2 마지막 H4.

## 4. 판 전에 바꾼 것(판을 하나도 돌기 전, 12-13 Codex 판 전 검토 반영)

- 처음 기록기는 판 중에 ROS로 읽었다(늘 떠 있는 노드, 다음 고침에서는 짧은 CLI 호출). 두 번의 검토에서 사슬의 칸 앞 확인과 겹칠 수 있고, try 1 · 2를 가르지 못하고, 같은 이름으로 다시 만든 칸에 앞 기록이 남는다는 지적이 나와, 판 중에는 파일 복사만 하고 판 뒤에 launch가 넘긴 설정 파일과 bag을 읽는 방식으로 바꿨다(위 2.2).
- 판 구분은 칸 폴더 안의 launch 출력 · bag으로 한다. 같은 이름으로 다시 만든 칸은 새 폴더의 것만 본다.
- 조건이 어긋난 칸을 판정에서 빼는 길을 위 2.2처럼 정했다(처음 글은 `_r1`로 다시 돈다고 했지만, 12-12 판정 도구는 원래 칸이 5판이면 `_r1`을 쓰지 않는다).
- 바퀴 판정에 원통 축 방향(관절 · 충돌 rpy)을 넣었다(조임).

## 5. 결과

판: 12-13 23:08:07 ~ 23:59:57, 칸 1, 도메인 92, 묶음 `43de1dd93`(`AS_COMMIT`), 12칸 모두 rc 0(`DONE`, 조기 멈춤 없음). 판정: 12-14 00:00:16 ~ 00:00:45, 칸 2, nice 19. 판정 원문은 `judge/summary.md` · `judge/summary.json`, 조건표는 `judge/conditions.md`.

### 5.1 판정: **후보 아님** (judge 끝 코드 1)

| 기준 | 판정 | Smac 2D | NavFn |
|---|---|---|---|
| 1. 안전(장면 여섯) | **못 채움** | e3q2_cart_side 카트 0.013 < NavFn 0.019 − 0.005, oi_me 모서리 0.089 < NavFn 0.095 − 0.005 | - |
| 2. 가던 중 제자리 회전 합 Smac 2D < NavFn | **못 채움** | 14 | 11 |
| 3. 장면별 평균 구간 시간 합 Smac 2D ≤ NavFn | 채움 | 76.57 s | 82.73 s |

- 1번은 두 장면이 문턱을 1 mm씩 못 넘었다(문턱 0.014 · 0.090, 값 0.013 · 0.089). 둘 다 5판 중 한 판의 최솟값이다(e3q2_cart_side 판 0, oi_me 판 3). 판 전 기준(2.1절, 허용 0.005 m)을 결과를 본 뒤 바꾸지 않는다.
- 1번이 채워졌더라도 2번(14 > 11)이 못 채워서 판정은 같다. 2번의 차이는 대부분 tb_drop(5 대 2)과 e3q2_cart_aisle(1 대 0)에서 나왔다. 나머지는 me_q2 7 대 7, oo_oi 1 대 1, oi_me 0 대 0이고, e3q2_cart_side는 0 대 1로 Smac 2D가 적다.
- 3번에서 Smac 2D는 6.16 s(7.4 %) 빨랐다. 여섯 장면 모두에서 평균 시간이 짧다(tb_drop 18.02 대 20.67, oo_oi 5.93 대 7.31, 나머지 넷은 0.25 ~ 0.98 s 차이). 10 ~ 15 cm 구간의 전진 속도도 표본이 있는 다섯 장면에서 Smac 2D가 같거나 빠르다(oo_oi는 표본 없음, 기록만).
- 안전 쪽 사건 수: 60판 모두 성공, 접촉 0, 5 mm 사건 0, collision ahead 0. 10 s 멈춤은 Smac 2D 0번, NavFn 2번(oo_oi 판 1, tb_drop 판 1)이다.

월요일: 지시대로 "후보"일 때만 5단계를 "A3g + Smac 2D 기록 칸"으로 둘지 사용자가 정한다. 이번 판정이 후보 아님이므로 5단계는 NavFn 그대로 둔다.

### 5.2 12-12 판(옛 시뮬 조건)과 견줌

| 항목 | 12-12 (옛 AMCL · 구 바퀴) | 12-13 (실물 AMCL 값 · 실물 폭 바퀴) |
|---|---|---|
| 판정 | 후보 아님 | 후보 아님 |
| Smac 2D 실패 · 접촉 · 10 s 멈춤 | 2판 · 1판 · 4번(e3q2_cart_aisle 2, tb_drop 2) | 0 · 0 · 0 |
| NavFn 실패 · 접촉 · 10 s 멈춤 | 1판 · 0 · 6번(e3q2_cart_aisle 4, tb_drop 2) | 0 · 0 · 2번(oo_oi 1, tb_drop 1) |
| 1번을 못 채운 장면 | e3q2_cart_aisle(실패 · 접촉 · 모서리 0.000), e3q2_cart_side(모서리 0.069 < 0.071), tb_drop(10 s 멈춤) | e3q2_cart_side(카트 1 mm 모자람), oi_me(모서리 1 mm 모자람) |
| 가던 중 회전 합 Smac 2D / NavFn | 51 / 46 | 14 / 11 |
| 시간 합 Smac 2D / NavFn | 88.31 / 91.42 s | 76.57 / 82.73 s |

새 시뮬 조건에서 두 계획기 모두 회전이 1/4 안팎으로 줄고 시간도 짧아졌다. 실패는 두 계획기 모두 0이 됐고(12-12 Smac 2D 2판 · NavFn 1판), 12-12에 Smac 2D에만 있던 접촉 1판도 사라졌다. 10 s 멈춤은 Smac 2D가 4번에서 0번, NavFn이 6번에서 2번으로 줄었다. 그래도 판정을 가르는 두 기준(1번 여유 5 mm, 2번 회전 수)에서 Smac 2D가 NavFn을 넘지 못했다.

### 5.3 판 기록 확인

- 조건표(`judge/conditions.md`): 12칸 모두 계획기 · 실물 폭 바퀴(0.112 m) · AMCL 실물 값이 맞고, "못 읽은 것"이 비었다. 어긋난 칸 0.
- 실시간 비: 60판 모두 0.999 ~ 1.000(문턱 0.9). 무효 판 0, `_r1` 보충 없음.
- 띄우기 실패 1번: oi_me__navfn 첫 launch(23:40:27, pid 230078)에서 AMCL `change_state` 응답이 시간을 넘겼고(`launch_1.out` 40행), global_costmap이 `base_footprint`→`map` 변환을 받지 못해 Nav2가 뜨지 않았다(59 ~ 61행). 사슬이 두 번째 launch(pid 245579)로 5판을 다 채웠다. 판으로 세지 않는 도구 실패 1번이다. 그 무렵(23:4x) 이 사슬 밖의 c++ 빌드가 돌았다(가드 기록, 창 1 것은 아니라고 창 1이 답함). 부하 때문이었는지는 [추측]이다.
- 기록기 한계(2.3절, Codex 3회차 지적 셋)는 손 대조로 확인했다: 복사본 13개(첫 launch 것 포함)를 `/tmp` 원본과 `cmp`로 견줘 모두 같았다. 원본이 쓰인 시각은 모두 그 칸이 시작한 뒤 몇 초 안이다(예: tb_drop__smac2d 칸 시작 23:55:53, 원본 23:55:57). 따라서 pid가 다시 쓰여 옛 파일을 읽은 것도, 쓰는 중에 복사한 것도 아니다. 못 읽은 항목도 없다.
