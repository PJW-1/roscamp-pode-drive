# H4 진열대 최소 틈의 순간 (2026-12-11, 좁은 틈 costmap 회귀)

H4 셋째 판(3_on)에서 진열대 최소 틈이 2.4 mm(pode3, 시뮬 232.6 s)까지 줄었다. 그 순간을 기록으로 확인하고, 같은 셈을 재시험 판에도 돌릴 수 있게 도구를 만들었다.

- 도구: [`../../scripts/h4/shelf_gap_moment.py`](../../scripts/h4/shelf_gap_moment.py)(시험 `test_shelf_gap_moment.py`). 판 폴더를 여러 개 받는다.
- 이 문서의 표 원본: [`shelf_gap_moment_table.md`](shelf_gap_moment_table.md), 판별 전체 값: [`shelf_gap_moment.json`](shelf_gap_moment.json).
- 원자료는 WSL `~/gz_runs`에 있다(새 판 `ngc1211/h4/{1,2,3}_on`, 옛 판은 아래 4절).

돌린 명령(WSL, `w6_env.sh`와 `~/gg_build/ngc1211/new/src/install/local_setup.bash`를 source, `PYTHONPATH`에 저장소 `pc/fleet_core`):

```
python3 results/2026-12-11/narrow_gap_costmap/scripts/h4/shelf_gap_moment.py \
  ~/gz_runs/ngc1211/h4/{1_on,2_on,3_on} \
  ~/gz_runs/cleaner_yield_gz_s1/fleet8_baseline_{1..5} ~/gz_runs/cleaner_yield_gz/fleet8_baseline_{1..3} \
  ~/gz_runs/yieldgz_v6ref/fleet8_v6ref_{1..3} \
  --md results/2026-12-11/narrow_gap_costmap/gazebo/h4/shelf_gap_moment_table.md \
  --json results/2026-12-11/narrow_gap_costmap/gazebo/h4/shelf_gap_moment.json
```

## 틈의 정의와 원본과 맞춰 본 값

틈은 원본 `analyze_gz.gaps`(`results/2026-12-02/cleaner_v7_stuck/gz/analyze_gz.py`, 그 자리에서 import)와 같은 셈이다. bag의 `/<로봇>/sim/truth`(참 자세)에 Nav2 발자국(`fleet_core.coverage.FOOTPRINT`)을 놓고, fleet map arena_v7의 `shelves` 사각형까지 거리를 잰다. 로봇 중심이 사각형 0.15 m 안일 때만, pode1 표본 하나 걸러 잰다.

[확정] 새 도구의 판 전체 최소는 `analyze_gz.gaps`(= `analyze_h4`의 `truth_gaps.shelf`)와 같다. 같은 bag에서 `gz.gaps`를 따로 돌린 값과 도구 값이 세 판 모두 같았다.

| 판 | `gz.gaps` shelf | 도구 |
|---|---|---|
| 1_on | 0.0266 m, 109.19 s, pode1 | 0.0266 m, 109.19 s, pode1 |
| 2_on | 0.0268 m, 185.51 s, pode2 | 0.0268 m, 185.51 s, pode2 |
| 3_on | 0.0024 m, 232.6 s, pode3 | 0.0024 m, 232.6 s, pode3 |

## bag에 있는 토픽 (새 판 셋 모두 같은 목록)

출처는 `~/gz_runs/ngc1211/h4/*/bag/metadata.yaml`이다.

- 공통: `/central/events`
- pode1 · pode2(운반): `amcl_pose`, `cmd_vel`, `global_costmap/costmap`(OccupancyGrid, 약 1 Hz), `global_costmap/costmap_updates`(0개), `move_plan`, `plan`, `plan_kept`, `scan`, `sim/truth`, `state`, `tf`, `tf_static`
- pode3(청소): `amcl_pose`, `cmd_vel`, `move_plan`(0개), `scan`, `sim/truth`, `state`, `tf`, `tf_static`
- **없는 것:** 세 로봇 모두 `local_costmap`이 없다. pode3에는 `plan` · `global_costmap`도 없다. controller 선택이나 pode_fsm 내부 상태를 따로 내는 토픽도 없다. FSM 상태는 `/podeN/state`(RobotState.state)와 fleet_record의 `on_robot_state` 뿐이다.

## 1 ~ 3. 판마다 최소 틈 순간

| 판 | 최소 틈 · 시각 | 로봇 | 진열대 · 면 | 하던 일 | 움직임 | 계획 선 → 진열대 m | costmap 칸 값 |
|---|---|---|---|---|---|---|---|
| 1_on | 0.0266 m · 109.19 s | pode1(운반) | 진열대 A(북쪽 긴) 북쪽 면 | MoveOrderCmd 구간 2 `follow_path` → O(급행, FollowPath) | 0.12 m/s 앞으로 | 명령 경로 0.088(참 중심 이탈 0.005) | global 100 · 100 |
| 2_on | 0.0268 m · 185.51 s | pode2(운반) | 진열대 A 북쪽 면 | MoveOrderCmd 구간 1 `follow_path` → O_X(급행, FollowPath) | 0.12 m/s 앞으로 | 명령 경로 0.088(이탈 0.005) | global 100 · 100 |
| 3_on | **0.0024 m · 232.6 s** | **pode3(청소)** | **남쪽 서쪽 진열대 남동 모서리** (1.014, 0.364) | **MoveCmd `clean_tuck` #100(229.4 s, 비키기), FollowPath** | **제자리 회전** (v 0, w −0.77 rad/s) | 명령 경로 0.086(참 중심 이탈 0.030) | bag에 없음 |

### 3_on의 그 순간 [확정, 기록으로 본 것]

1. **하던 일**: 청소 FollowWall도, 청소 줄의 모서리 회전도 아니다. 운반 로봇 pode1에게 길을 비키는 `clean_tuck`이다.
   - 226.4 s: `CLEAN_YIELD` "stops for pode1: its way meets pode1's way"가 나오고 앞 명령(E-1로 돌아가기)을 취소했다.
   - 229.4 s: `CLEAN_YIELD` "tucks in for pode1 at (0.999, 0.278) … stands in pode1's way"와 `CLEAN_SENT` "yield to clean_tuck, holds ['GAP_S']"가 나왔다. 이어 `MoveCmd` `clean_tuck` #100을 보냈다. 경로는 (1.129, 0.304) → (1.049, 0.278) → (0.999, 0.278)이고 끝 방향은 π(서쪽)다.
   - 232.7 s에 `on_move_result` 성공이 왔다. 관제가 받은 상태는 232.6 s까지 MOVING, 232.7 s부터 IDLE이다. 출처는 `fleet_record.jsonl`이다.
   - H4 장면은 `cleaner_follow_wall:=false`다(`criteria.md` 39행). 3_on 기록에는 FollowWall 명령(`clean_edge_*`)이 없다.
   - 경로가 있는 `MoveCmd`는 pode_fsm이 Nav2 FollowPath로 보낸다(`pode_fsm/follow_ros.py:45-66`). 컨트롤러는 `FollowPath`이고 RPP다(`pode_nav_config/params/nav2_params.yaml:114-115`).
2. **움직임**: `/pode3/cmd_vel`을 보면 231.61 ~ 231.76 s에 앞으로 0.056 ~ 0.075 m/s, w +0.48로 갔다. 231.81 s부터 v가 0이 됐다. w는 +0.32에서 줄어 232.06 s에 음으로 바뀌었고, 232.55 s에 −0.96이 됐다. 232.60 s에 w 0(멈춤)이다. 참 자세로 잰 232.6 s 앞뒤 0.25 s도 v 0.000, w −0.767 rad/s다. **서서 시계 방향으로 도는 중에 몸의 앞 오른쪽 모서리**(로봇 좌표 (0.028, −0.056))가 진열대 남동 모서리에 2.4 mm까지 다가갔다. 서쪽을 보는 로봇이 시계 방향으로 돌면 앞이 북쪽(진열대 쪽)으로 쓸린다.
3. **자리**: 참 자세는 (1.0475, 0.3084, −3.049)였다. 관제가 받은 위치(RobotState)는 (1.0376, 0.3024)라 참과 1.16 cm 다르다. 로봇이 아는 자리는 참보다 0.6 cm 남쪽, 1 cm 서쪽이다.
4. **계획 선**: pode3에는 `/plan`이 없다(NavFn이 아니라 FollowPath라 계획기를 부르지 않는다). 그래서 관제가 보낸 `MoveCmd` 경로를 썼다. 그 선은 남쪽 서쪽 진열대에서 0.086 m 떨어져 있다(몸 반폭 0.056을 빼면 경로를 정확히 따랐을 때 옆 틈 3.0 cm). 참 중심은 그 선에서 2.95 cm 북쪽(진열대 쪽)에 있었다. 명령 끝 자세 (0.999, 0.278, π)에 그대로 놓으면 틈은 3.0 cm다. 그 자리에서 한 바퀴 돌면 최소 1.5 mm다(뒤 모서리 반지름 0.0845 m). 실제로 멈춘 참 자리 (1.0475, 0.3084)에서 한 바퀴 돌면 0(닿음)이다. 이 세 값은 도구 밖의 일회성 계산이다(같은 `gz.body` · `gz.poly_gap`).
5. **costmap 칸 값**: bag에 pode3의 local · global costmap이 없어 볼 수 없다.
6. **그 뒤**: 틈이 2 cm 아래였던 구간은 231.52 ~ 242.96 s다. 회전이 끝난 뒤 233.9 ~ 242.5 s는 IDLE로 서서 1.02 cm였다. 243 s에 E-1로 돌아가며 다시 돌아 같은 모서리 근처에서 3.5 mm(244.55 s, `청소:E-1` 갈래)를 지났다. 3_on에는 2.4 mm 말고도 3.5 mm · 3.8 mm 순간이 하나 더 있다.

### 3_on 해석 [추측]

- 마지막 제자리 회전은 RPP가 "목표 xy 허용치 안에 들면 끝 방향으로 돈다"는 동작으로 보인다. 근거는 셋이다.
  - 회전 전 관제가 받은 자리 (1.036, 0.302)와 목표 (0.999, 0.278) 사이가 4.4 cm로, `general_goal_checker` xy 허용치 0.05 m 안이다.
  - 회전 방향이 끝 방향 π로 가는 쪽이다(−2.79 → −3.09 rad).
  - 회전이 끝난 다음 표본에서 성공 결과가 왔다.
  - 다만 이 MoveCmd가 `general_goal_checker`를 썼는지는 launch 매개변수를 보지 않아 확정하지 않았다(`follow_ros.py`의 기본 선택 규칙으로는 그렇다).
- 틈이 줄어든 까닭은 두 겹으로 보인다. 첫째, 비키기 자리(경로 끝)가 진열대 모서리에서 옆 틈 3.0 cm, 회전 여유 1.5 mm밖에 없다. 둘째, 로봇이 경로에서 3 cm 진열대 쪽으로 붙은 채 목표 5 cm 앞에서 멈추고 그 자리에서 돌았다.
- 좁은 틈 costmap(local 1.25 cm, 부풂 절반)이 RPP 충돌 검사를 덜 막아 이 회전을 허용했는지는 local costmap이 bag에 없어 확인할 수 없다.

### 1_on · 2_on [확정]

- 두 판 모두 운반 로봇이 급행 줄(y 0.882)을 서쪽으로 0.12 m/s로 달릴 때, 몸 왼쪽이 진열대 A 북쪽 면에 2.7 cm까지 다가갔다. 명령 경로(fleet_record MoveOrderCmd)는 진열대 A에서 0.088 m이고, 참 중심은 그 선에서 0.5 cm 벗어났다.
- `/podeN/plan`의 마지막 메시지는 81.09 s(1_on) · 162.94 s(2_on)로 이 명령보다 앞이다. NavFn(`nav_goal` 구간)만 내는 토픽이라 지금 구간의 선이 아니다. 표에 "이 명령 전"으로 적었다.
- global costmap 칸 값 100은 진열대 점과 로봇 중심 모두에서 나왔다. 로봇 중심(급행 띠 안)도 100이라 keepout 마스크(급행 · 도크 구역)가 칠한 값으로 보인다. 틈을 설명하는 값이 아니다 [추측].

## 4. 옛 costmap(2.5 cm) 판의 같은 자리

[확정] 12-02 재측정 표(`results/2026-12-02/cleaner_h4/remeasure/gz/table_h4.md`)의 판 원자료는 이 PC에 없다. `run_meta_2_on.txt`의 경로가 `/home/ane/…`(학원 PC)이고, `~/gz_runs`에는 그 판 폴더가 없다. 이름에 h4가 든 폴더는 `ngc1211`과 `ngc1211_judgetest`뿐이다.

대신 이 PC의 `~/gz_runs`에서 다음 조건을 모두 갖춘 판을 골랐다.

- 청소 로봇 pode3
- H4 켬(fleet_record 머리의 `clean_band_from_plan: True`)
- 세 로봇 참 자세가 모두 있음
- 출고 8건
- `clean_tuck` 명령이 있음

| 묶음 | 날짜 · 코드 | 판 | 같은 H4 장면과 다른 점 |
|---|---|---|---|
| `cleaner_yield_gz_s1/fleet8_baseline_1..5` | 12-07, 264ce703 | 5 | `cleaner_follow_wall:=true`, nav_overrides `cleaner_stall_match.yaml`, `clean_static_obstacle` 켬 |
| `cleaner_yield_gz/fleet8_baseline_1..3` | 12-06, 645f171c | 3 | 같음 |
| `yieldgz_v6ref/fleet8_v6ref_1..3` | 12-05, 449a7d46 | 3 | nav_overrides `cleaner_stall_match.yaml` |

- 세 코드 모두 local · global costmap 해상도 0.025다(`git show 264ce703:pode/pode_nav_config/params/nav2_params.yaml` 320 · 360행, 옛 main 2c2475de도 같음). 곧 옛 costmap이다.
- 다만 이 판들은 회귀 H4 장면(`run_h4.sh`, follow_wall false)과 설정이 같지 않다. 비교는 참고값이다.
- 12-01 `cleaner_fix_1201*` 판은 pode3 참 자세만 있고 `clean_tuck`이 없어 뺐다.

### 같은 자리 · 같은 역할 (`shelf_gap_moment_table.md` 아래 표에서 뽑음, m)

| 갈래 | 새 판 1_on · 2_on · 3_on | 옛 판 11판 |
|---|---|---|
| 남쪽 서쪽 진열대 남동 모서리, 청소 `clean_tuck`(결과 전) | - · - · **0.0024** | 3판에만 나옴: 0.0215(`_s1/baseline_2`), 0.0144(`cleaner_yield_gz/baseline_3`), 0.0951 · 0.0929(로봇이 멀리 지남) |
| 같은 모서리, 청소 `clean_tuck` 결과 뒤(서 있음) | - · - · 0.0054 | 0.0947 · 0.0923 |
| 같은 모서리, 청소 `E-1`(집으로) | 0.0549 · 0.0508 · **0.0035** | 0.0484 ~ 0.0644 |
| 같은 모서리, 청소 `clean_yield` | - · 0.0599 · 0.052 | 0.0481 ~ 0.0538, 단 `_s1/baseline_2` **0.0** · `cleaner_yield_gz/baseline_3` **0.0007** |
| 남쪽 서쪽 진열대 남쪽 · 동쪽 면, 청소 `clean_yield` | - | `_s1/baseline_2`와 `cleaner_yield_gz/baseline_3`에서 **0.0**(닿음) |
| 진열대 A 북쪽 면, 운반 `follow_path`(급행) | 0.0266 · 0.0268 · 0.0273 | 0.0246 ~ 0.0309 |

[확정]
- 옛 판에서도 청소 로봇이 같은 모서리 근처에서 `clean_tuck` 중 1.4 ~ 2.2 cm까지 다가간 판이 있다. 3_on의 2.4 mm보다는 넓다.
- 12-07 `cleaner_yield_gz_s1/fleet8_baseline_2`와 12-06 `cleaner_yield_gz/fleet8_baseline_3`(1.4 · 2.2 cm `clean_tuck` 판과 같은 두 판)은 청소 로봇이 `clean_yield`(가운데 통로로 비키기, 끝 (1.137, 0.488)) 중에 남쪽 서쪽 진열대 남쪽 · 동쪽 면과 **틈 0(발자국이 닿음)**이었다(227.3 ~ 228.5 s, 제자리 회전 · 돌며 주행). 같은 정의로 잰 옛 costmap 판이다.
- 운반 로봇의 급행 줄 틈(진열대 A 북쪽 면 2.5 ~ 3.1 cm)은 새 판과 옛 판이 같은 범위다.

[추측] 진열대 모서리 근처의 청소 로봇 회전은 옛 costmap에서도 닿을 만큼 좁았다. 그래서 2.4 mm를 좁은 틈 costmap 탓만으로 볼 근거는 이 자료로는 부족하다. 다만 옛 판들은 설정이 달라(follow_wall true, stall_match 덮어쓰기) 회귀 H4 장면과 같은 조건은 아니다. 창 3의 옛 costmap(main) H4 확인 판이 나오면 같은 도구로 같은 갈래를 견줄 수 있다.

## 재시험 판에 돌리기

```
python3 results/2026-12-11/narrow_gap_costmap/scripts/h4/shelf_gap_moment.py <판 폴더>... --md <표.md> --json <결과.json>
```

- 첫 표의 "최소 틈 m"이 `analyze_h4`의 진열대 최소 틈과 같은 값이다. 병합 판단 기준(재시험 세 판 모두 진열대 최소 틈 1.4 cm 이상)은 이 칸으로 본다.
- 둘째 표는 판마다 최소 순간의 갈래(진열대 · 면 | 역할:하던 일)와 같은 자리 · 같은 역할의 다른 갈래를 모든 판에 걸쳐 적는다.
- pode1 참 자세가 없는 판은 표본이 가장 많은 로봇을 시계로 쓰고 판 이름 옆에 "(시계 …)"를 적는다. 이때는 원본과 다른 셈이다.

## 못 한 것

- local costmap이 어느 bag에도 없어 그 순간의 local costmap 칸 값(좁은 틈 costmap이 회전을 허용했는지)은 보지 못했다. 재시험에서 보려면 bag에 `/<로봇>/local_costmap/costmap`을 더해야 한다(실행기 변경이라 이 작업에서는 하지 않음). 도구는 그 토픽이 있으면 칸 값을 읽는다.
- 12-02 재측정 판 원자료(학원 PC)는 없어 그 판들로는 견주지 못했다.
