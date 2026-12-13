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

(판 뒤에 적는다)
