# H4 진열대 최소 틈의 순간 (2026-12-11, 좁은 틈 costmap 회귀)

새벽 H4 셋째 판(`ngc1211/h4/3_on`)에서 진열대 최소 틈이 2.4 mm(pode3, 시뮬 232.6 s)까지 줄었다. 이 문서는 그 순간을 기록으로 확인하고, 같은 셈을 재시험 판과 옛 costmap 판에 돌린 결과를 적는다.

- 도구: [`../../scripts/h4/shelf_gap_moment.py`](../../scripts/h4/shelf_gap_moment.py)(시험 `test_shelf_gap_moment.py`).
- 이 문서의 표 원본: [`shelf_gap_moment_table.md`](shelf_gap_moment_table.md), 판별 전체 값: [`shelf_gap_moment.json`](shelf_gap_moment.json). 새벽 3판, 옛 main 확인 판, 옛 costmap 청소 판 11판을 담는다.
- 재시험 3판 · 확인 판 · 새벽 3판의 표: [`../h4_retest/shelf_gap_moment_table.md`](../h4_retest/shelf_gap_moment_table.md) · json.
- 원자료: WSL `~/gz_runs`. 새벽 `ngc1211/h4/*`, 재시험 `ngc1211_h4re/h4/*`, 옛 main 확인 판 `ngc1211_h4check/h4/1_on`, 옛 판은 4절.
- 12-11 저녁 고침: Codex 검토(`~/codex-review.md` "[2026-12-11 19:38] h4 shelf gap moment tool 07af3a70f")의 일곱 지적을 고친 뒤 표를 다시 냈다. 무엇이 바뀌었는지는 끝의 "고친 것과 바뀐 답"에 있다.

## 돌린 명령

WSL에서 `w6_env.sh`와 `~/gg_build/ngc1211/new/src/install/local_setup.bash`를 source하고, `PYTHONPATH`에 저장소 `pc/fleet_core`를 넣었다. Gazebo가 도는 중이라 판 하나씩, `nice -n 19`로 한 번에 한 프로세스만 돌렸다.

```
for r in <판 18개>; do
  nice -n 19 python3 results/2026-12-11/narrow_gap_costmap/scripts/h4/shelf_gap_moment.py ~/gz_runs/$r --json each/NN.json
done
# 판별 json을 합쳐 표만 냄(bag을 읽지 않음)
python3 .../shelf_gap_moment.py each/{01,02,03,07,08..18}.json --md gazebo/h4/shelf_gap_moment_table.md --json gazebo/h4/shelf_gap_moment.json
python3 .../shelf_gap_moment.py each/{04,05,06,07,01,02,03}.json --md gazebo/h4_retest/shelf_gap_moment_table.md --json gazebo/h4_retest/shelf_gap_moment.json
```

- 판 이름은 겹치지 않을 때까지 위 폴더를 붙였다. 예: `ngc1211/h4/1_on`과 `ngc1211_h4check/h4/1_on`. 한 표 안에서 겹치지 않는 판은 짧은 이름 그대로다(이 표의 `2_on` · `3_on`은 새벽 판).

## 틈의 정의와 원본과 맞춰 본 값

틈은 원본 `analyze_gz.gaps`(`results/2026-12-02/cleaner_v7_stuck/gz/analyze_gz.py`)와 같은 셈이다.

- bag의 `/<로봇>/sim/truth`(참 자세)에 Nav2 발자국을 놓고, fleet map arena_v7의 `shelves` 사각형까지 거리를 잰다.
- 로봇 중심이 그 사각형 0.15 m 안일 때만, pode1 표본 하나 걸러 잰다.
- pode1 참 자세가 없는 판은 원본처럼 재지 않고(None), 표에 그렇게 적는다.

[확정] 판 전체 최소는 `analyze_h4`의 `truth_gaps.shelf`와 같다.
- 새벽 판: 0.0266 · 0.0268 · 0.0024 m(109.19 · 185.51 · 232.6 s). `gz.gaps`를 같은 bag에 따로 돌린 값과 같다.
- 재시험 3판: 0.0263 · 0.0237 · 0.0215 m(결과 README의 재시험 판정 값과 같다).

## bag에 있는 토픽

- 새벽 판(`ngc1211/h4/*`): `local_costmap`이 세 로봇 모두 없다. pode3에는 `plan` · `global_costmap`도 없다.
- 재시험 · 확인 판: 세 로봇 모두 `local_costmap/costmap`(odom 틀)이 있다. pode3에도 `plan` · `global_costmap`(map 틀)이 있다.
- 모든 판: `/clock`이 없다. controller 선택이나 pode_fsm 내부 상태를 따로 내는 토픽도 없다. 상태는 `/podeN/state`와 fleet_record의 `on_robot_state`뿐이다.

시각을 맞춘 방법:
- fleet_record · 참 자세 · plan · costmap · tf는 시뮬 시각(메시지 header)이다.
- `cmd_vel`에는 header가 없다. 그래서 bag 벽시계를 참 자세 메시지의 (벽시계, header) 짝 사이로 선형으로 옮겼다. 짝 사이가 0.5 s 넘게 비거나 짝 범위 밖이면 버린다.
- 그래서 `cmd_vel` 시각에는 참 자세 메시지 간격(약 0.04 s)만큼의 불확실성이 있다.

## 1 ~ 3. 판마다 최소 틈 순간

| 판 | 최소 틈 · 시각 | 로봇 | 진열대 · 면 | 하던 일(fleet_record) | 움직임(참 자세) | 계획 선 → 진열대 m | costmap 칸 값(진열대 점 · 로봇 중심) |
|---|---|---|---|---|---|---|---|
| 새벽 1_on | 0.0266 · 109.19 | pode1(운반) | 진열대 A 북쪽 면 | order pode1-35 갱신 1, 구간 1 `follow_path` → O_X | 0.12 m/s 앞으로 | 구간 경로 0.088 | global 100 · 100, local 없음 |
| 새벽 2_on | 0.0268 · 185.51 | pode2(운반) | 진열대 A 북쪽 면 | order pode2-78, 구간 1 `follow_path` → O_X | 0.12 m/s 앞으로 | 0.088 | global 100 · 100, local 없음 |
| **새벽 3_on** | **0.0024 · 232.6** | **pode3(청소)** | **남쪽 서쪽 진열대 남동 모서리** | **MoveCmd `clean_tuck` #100(229.4 s, 비키기), FollowPath** | **제자리 회전**(v 0, w −0.77) | MoveCmd 경로 0.086 | bag에 없음 |
| 재시험 1_on | 0.0263 · 242.24 | pode2(운반) | 진열대 A 북쪽 면 | order pode2-98, 구간 1 → O_X | 0.12 m/s 앞으로 | 0.088 | local 0 · 0, global 100 · 100 |
| 재시험 2_on | 0.0237 · 242.89 | pode1(운반) | 진열대 A 북쪽 면 | order pode1-94, 구간 1 → O_X | 0.12 m/s 앞으로 | 0.088 | local 0 · 0, global 100 · 100 |
| 재시험 3_on | 0.0215 · 262.84 | pode2(운반) | 진열대 A 북쪽 면 | order pode2-101, 구간 1 → O_X | 0.05 m/s 앞으로(줄이는 중) | 0.088 | local 0 · 0, global 100 · 100 |
| 확인 판(옛 main) | 0.0198 · 245.56 | pode3(청소) | 남쪽 동쪽 진열대 남서 모서리 | MoveCmd `clean_line_12`(244.7 s), FollowPath | 제자리 회전(w +1.0) | MoveCmd 경로 0.110 | local(2.5 cm) 0 · 0, global 100 · 52 |

### 새벽 3_on의 그 순간 [확정, 기록으로 본 것]

고친 뒤에도 답은 바뀌지 않았다.

1. **하던 일**: 청소 FollowWall도, 청소 줄의 모서리 회전도 아니다. 운반 로봇 pode1에게 길을 비키는 `clean_tuck`이다.
   - 226.4 s: `CLEAN_YIELD` "stops for pode1"이 나오고 앞 명령(E-1로 돌아가기)을 취소했다.
   - 229.4 s: `CLEAN_YIELD` "tucks in for pode1 at (0.999, 0.278)"과 `CLEAN_SENT` "yield to clean_tuck"이 나왔다. 이어 MoveCmd `clean_tuck` #100을 보냈다. 경로는 (1.129, 0.304) → (1.049, 0.278) → (0.999, 0.278)이고 끝 방향은 π다.
   - 232.7 s에 성공 결과가 왔다. 상태는 232.6 s까지 MOVING, 232.7 s부터 IDLE이다. 출처는 `fleet_record.jsonl`이다.
   - 경로가 있는 MoveCmd는 pode_fsm이 Nav2 FollowPath(RPP)로 보낸다(`pode_fsm/follow_ros.py:45-66`, `pode_nav_config/params/nav2_params.yaml:114-115`).
   - H4 장면은 `cleaner_follow_wall:=false`이고, 기록에 FollowWall 명령(`clean_edge_*`)이 없다.
2. **움직임**: `/pode3/cmd_vel`(시각은 위 방법으로 옮김)을 보면 231.61 ~ 231.76 s에 앞으로 0.056 ~ 0.075 m/s, w +0.48로 갔다. 231.81 s부터 v가 0이 됐다. w는 줄다가 음으로 바뀌어 232.55 s에 −0.96이 됐다. 232.60 s에 0이다. 참 자세로 잰 232.6 s 앞뒤 0.25 s도 v 0.000, w −0.767 rad/s다. **서서 시계 방향으로 도는 중에 몸 앞 오른쪽 모서리**(로봇 좌표 (0.028, −0.056))가 진열대 남동 모서리 (1.014, 0.364)에 2.4 mm까지 다가갔다.
3. **자리**: 참 자세는 (1.0475, 0.3084, −3.049)였다. 관제가 받은 위치는 (1.0376, 0.3024)라 참과 1.16 cm 다르다.
4. **계획 선**: 새벽 판 bag에는 `/pode3/plan`이 없다. 대신 관제가 보낸 MoveCmd 경로를 썼다. 그 선은 진열대에서 0.086 m다(몸 반폭 0.056을 빼면 옆 틈 3.0 cm). 참 중심은 그 선에서 2.95 cm 진열대 쪽에 있었다.
5. **costmap 칸 값**: 새벽 판 bag에 pode3의 costmap 토픽이 없어 볼 수 없다.
6. **그 뒤**: 틈이 2 cm 아래로 이어진 구간은 231.52 ~ 242.96 s다. 고친 셈은 2 cm 넘는 표본이 끼면 구간을 끊는데, 그래도 같은 구간이 나왔다. 회전이 끝난 뒤에는 IDLE로 서서 1.02 cm였다. 243 s에 E-1로 돌아가며 같은 모서리 근처를 3.5 mm(244.55 s, `청소:E-1` 갈래)와 남쪽 면 3.8 mm(244.48 s)로 지났다.

### 새벽 3_on 해석 [추측]

- 마지막 제자리 회전은 RPP가 "목표 xy 허용치 안에 들면 끝 방향으로 돈다"는 동작으로 보인다.
  - 회전 전 관제가 받은 자리와 목표 사이가 4.4 cm로, `general_goal_checker` xy 허용치 0.05 m 안이다.
  - 회전 방향이 끝 방향 π로 가는 쪽이다.
  - 회전이 끝난 다음 표본에서 성공 결과가 왔다.
  - 이 MoveCmd가 `general_goal_checker`를 썼는지는 launch 값을 보지 않아 확정하지 않았다.
- 일회성 계산(같은 `gz.body` · `gz.poly_gap`)으로 본 회전 여유:
  - 명령 끝 자세에 그대로 서면 틈은 3.0 cm, 그 자리에서 한 바퀴 돌면 1.5 mm다.
  - 실제로 멈춘 참 자리에서 한 바퀴 돌면 0이다.
  - 그래서 비키기 자리 자체가 진열대 모서리에 가깝고, 로봇이 경로에서 진열대 쪽으로 3 cm 붙어 목표 앞에서 돌아 틈이 더 줄었다고 본다.
- 좁은 틈 costmap이 이 회전을 허용했는지는 새벽 판에 local costmap이 없어 확인할 수 없다.

### 운반 로봇 순간(새벽 1 · 2, 재시험 1 ~ 3) [확정]

- 모두 운반 로봇이 급행 줄(y 0.882)을 서쪽으로 달릴 때, 몸 왼쪽이 진열대 A 북쪽 면에 2.15 ~ 2.68 cm까지 다가간 순간이다.
- 구간 경로(fleet_record MoveOrderCmd)는 진열대 A에서 0.088 m다.
- 새벽 1_on은 고친 뒤 "구간 1 → O_X"로 바뀌었다(전에는 "구간 2 → O").
  - 107.5 s 갱신 1은 구간 2(→ O)만 덧붙였다.
  - 로봇이 구간 1을 끝냈다고 알린 것은 109.6 s(`on_move_feedback` 마지막 끝난 seq 1, `SEGMENT_DONE`)다.
  - 그래서 109.19 s에는 아직 구간 1이다.
- `/podeN/plan`의 마지막 메시지는 지금 구간이 보내지기 전 것이다. NavFn(`nav_goal` 구간)만 내는 토픽이라 지금 구간의 선이 아니다. 표에 "이 명령 전"으로 적었다.
- costmap 칸 값:
  - global 100은 로봇 중심(급행 띠 안)에서도 100이다. keepout 마스크(급행 · 도크 구역) 값으로 보인다[추측].
  - local 값은 재시험 판에서 진열대 점 · 로봇 중심 모두 0이다.
  - local 격자는 t보다 0.24 ~ 0.34 s 앞 것이다(확인 판 0.44 s). 조회에 쓴 odom→base_footprint는 t보다 0.004 ~ 0.016 s 앞 것이고, 그 tf 시각의 참 자세와 짝지어 옮겼다. global 격자는 t보다 0.02 ~ 1.67 s 앞 것이다. 판마다 값은 두 표의 costmap 칸에 있다.
- 재시험 1_on에서 local costmap을 따로 열어 본 결과:
  - 로봇의 odom 자리는 local 창 한가운데였다(창 폭 비율 0.50 · 0.52). 그래서 칸 조회 변환은 맞다.
  - 그때 local costmap에는 로봇에서 0.34 m 안에 0보다 큰 칸이 하나도 없었다. 가장 가까운 칸은 0.348 m에 71, lethal은 0.455 m다. 진열대 A(8 cm 옆)와 북쪽 벽이 local에 없었다는 뜻이다.
  - 스캔 거르개가 켜져 있었다 [확정].
    - 시뮬에서 켬은 `sim/fleet_gz_sim/launch/gz.launch.py`의 `scan_filter`(기본 true, :73)와 `scan_filter_aisles`(비면 cleaners가 있을 때 true, :119 · :126)가 정한다.
    - 그 결과 띠(`fleet_setup.narrow_strips`)가 `nav2.launch.py`의 `narrow_strips` 인자로 넘어간다(gz.launch.py :407-409 · :450).
    - H4 실행기(`scripts/h4/run_h4.sh:71-73`)는 두 인자를 주지 않고 `cleaners:=pode3`를 준다. 그래서 `scan_filter` true, `scan_filter_aisles` true다.
    - 새벽 3_on, 재시험 1_on, 확인 판의 `launch.log`에 세 로봇의 `scan_filter` 노드 기록이 있다.
    - 지금 main의 `narrow_strips(v7, 0.05, aisles=True)`는 띠 17개다. 그 가운데 (0.5, 0.794) ~ (1.574, 1.03)이 진열대 A 북쪽 면 점과 급행 줄의 로봇 중심을 덮는다. 남쪽 진열대 모서리들도 띠 안이다.
  - [추측] 그래서 진열대 A 면의 라이다 점이 local costmap에서 지워져 칸 값이 0이었다고 본다. 거르개가 그 순간의 스캔을 실제로 걸렀는지는 따로 보지 않았다. `launch.log`에는 "latest TF is 0.12 s from the scan; not filtering" 경고도 있다.

### 옛 main 확인 판 [확정]

- 최소 1.98 cm다(245.56 s).
- 청소 로봇이 `clean_line_12`(남쪽 통로 줄) 중 남쪽 동쪽 진열대 남서 모서리 옆에서 제자리 회전(w +1.0)할 때였다.
- 그 순간 local costmap(2.5 cm) 칸 값은 진열대 점 · 로봇 중심 모두 0이고, global은 100 · 52다.

## 4. 옛 costmap(2.5 cm) 판의 같은 자리

[확정] 12-02 재측정 표의 판 원자료는 이 PC에 없다. run_meta의 경로가 `/home/ane/…`(학원 PC)다.

대신 두 종류를 봤다.

1. 창 3이 돌린 옛 main H4 확인 판 1판(`ngc1211_h4check/h4/1_on`). 회귀 H4 장면과 같은 실행기이고, 빌드는 `~/gg_build/ngc1211/base`다.
2. 이 PC의 옛 costmap 청소 판 11판. 조건은 H4 켬, 세 로봇 참 자세, 출고 8건, `clean_tuck` 명령이다.
   - `cleaner_yield_gz_s1/fleet8_baseline_1..5`(12-07, 264ce703)
   - `cleaner_yield_gz/fleet8_baseline_1..3`(12-06, 645f171c)
   - `yieldgz_v6ref/fleet8_v6ref_1..3`(12-05)
   - local costmap 0.025다(`git show 264ce703:pode/pode_nav_config/params/nav2_params.yaml`).
   - 다만 follow_wall true, nav_overrides `cleaner_stall_match.yaml` 등 회귀 H4와 설정이 다르다. 참고값이다.

### 같은 자리 · 같은 역할 (m, `shelf_gap_moment_table.md` 둘째 표에서)

| 갈래 | 새벽 1 · 2 · 3 | 재시험 1 · 2 · 3 | 확인 판 | 옛 청소 판 11판 |
|---|---|---|---|---|
| 남쪽 서쪽 진열대 남동 모서리, 청소 `clean_tuck`(결과 전) | - · - · **0.0024** | - · - · - | - | 다섯 판에 나옴: 0.0144(`cleaner_yield_gz/fleet8_baseline_3`), 0.0215(`_s1/fleet8_baseline_2`), 0.0929(`v6ref_1`), 0.0951(`_s1/fleet8_baseline_4`), 0.1116(`v6ref_3`) |
| 같은 모서리, 청소 `E-1`(집으로) | 0.0549 · 0.0508 · **0.0035** | 0.0691 · 0.0531 · 0.0484 | 0.0600 | 0.0484 ~ 0.0644 |
| 같은 모서리, 청소 `clean_yield` | - · 0.0599 · 0.052 | 0.0613 · - · 0.0493 | - | 0.0481 ~ 0.0538, 단 `_s1/fleet8_baseline_2` **0.0005** · `cleaner_yield_gz/fleet8_baseline_3` **0.0007** |
| 남쪽 서쪽 진열대 남쪽 · 동쪽 면, 청소 `clean_yield` | - | - | - | `_s1/fleet8_baseline_2` 남쪽 면 **0.0**, `cleaner_yield_gz/fleet8_baseline_3` 남쪽 면 **0.0** · 동쪽 면 **0.0**(닿음) |
| 남쪽 동쪽 진열대 남서 모서리, 청소 `clean_line` | 0.0294 · 0.0407 · 0.0457 | 0.0408 · 0.0255 · 0.0492 | **0.0198** | 0.0262 ~ 0.0522 |
| 진열대 A 북쪽 면, 운반 `follow_path`(급행) | 0.0266 · 0.0268 · 0.0273 | 0.0263 · 0.0237 · 0.0215 | 0.0266 | 0.0246 ~ 0.0309 |

[확정]
- 2.4 mm가 나온 갈래(그 모서리의 `clean_tuck`)는 재시험 3판과 확인 판에서 한 번도 일어나지 않았다. 재시험은 그 움직임을 다시 재지 못했다.
- 옛 청소 판에서는 같은 갈래가 다섯 판에 나왔고, 가장 좁은 것이 1.44 cm다.
- 같은 두 옛 판(`_s1/fleet8_baseline_2`, `cleaner_yield_gz/fleet8_baseline_3`)은 `clean_yield`(가운데 통로로 비키기) 중 남쪽 서쪽 진열대와 틈 0(발자국이 닿음)이었다(226.5 ~ 229.2 s, 제자리 회전 · 돌며 주행).
- 운반 로봇의 급행 줄 틈은 새벽 · 재시험 · 확인 판 · 옛 판이 같은 범위다(2.15 ~ 3.09 cm).
- 옛 main 확인 판의 최소(1.98 cm)도 청소 로봇이 진열대 모서리 옆에서 제자리 회전할 때다.

[추측] 진열대 모서리 근처의 청소 로봇 제자리 회전은 옛 costmap에서도 좁았다(옛 main 1.98 cm, 옛 청소 판에서는 닿음). 그래서 2.4 mm를 좁은 틈 costmap 탓으로만 볼 근거는 이 자료로는 부족하다. 그 모서리의 `clean_tuck`이 좁은 틈 costmap에서 되풀이되는지는 재시험에서 그 움직임이 나오지 않아 모른다.

## 재시험 판에 돌리기

```
python3 results/2026-12-11/narrow_gap_costmap/scripts/h4/shelf_gap_moment.py <판 폴더> --json <판.json>   # 판 하나씩
python3 results/2026-12-11/narrow_gap_costmap/scripts/h4/shelf_gap_moment.py <판.json>... --md <표.md> --json <합친.json>
```

- 첫 표의 "최소 틈 m"이 `analyze_h4`의 진열대 최소 틈과 같은 값이다.
- 둘째 표는 판마다 최소 순간의 갈래와, 같은 자리 · 같은 역할의 다른 갈래를 모든 판에 걸쳐 적는다.

## 고친 것과 바뀐 답 (Codex 일곱 지적)

| 지적 | 고침 | 이 표에서 바뀐 것 |
|---|---|---|
| 1. pode1 참 자세가 없으면 원본과 다른 값 | 원본처럼 재지 않고(None) 표에 "pode1 참 자세 없음"으로 적음 | 없음(18판 모두 pode1 참 자세가 있음) |
| 2. bag 벽시계를 시뮬 시각에 1:1로 더함 | plan · costmap · tf는 header 시각, cmd_vel만 참 자세 짝 사이 선형(짝 밖 · 0.5 s 넘는 빈 곳은 버림). bag에 `/clock` 없음 | 새벽 3_on의 움직임 답(서서 시계 방향 회전)은 그대로 |
| 3. MoveOrderCmd 갱신 뒤 구간을 잘못 붙임 | 갱신은 같은 order에 구간을 덧붙이고, 진행은 마지막 끝난 seq로 고름(`pc/fleet_core` `move_orders.py` `_send_update`). 재검토 뒤: 로봇이 `ORDER_UPDATE_REJECTED`로 거절하면 이전 goal과 구간으로 되돌리고 그 피드백을 받음(`order_answers.py` `_update_failed`) | 새벽 1_on: "구간 2 → O"에서 "구간 1 → O_X"로. 나머지 운반 순간은 구간이 같음. 18판 fleet_record에 거절 표지는 0건(갱신은 판마다 28 ~ 29건)이라 거절 고침으로 바뀐 값은 없음 |
| 4. local costmap(odom)을 지도 좌표로 조회 | t 직전 odom→base_footprint(bag tf)와 그 tf 시각으로 보간한 참 자세를 짝으로 지도 점을 odom에 옮겨 조회(재검토 뒤: 전에는 t의 참 자세를 섞음). tf가 없거나 0.2 s 넘게 묵었거나 tf 시각의 참 자세가 없으면 값을 내지 않고 까닭을 적음. 표에 격자 · tf 시각과 t의 차를 적음 | 새벽 판에는 local이 없음. 재시험 · 확인 판의 local 값은 이 고침 뒤 처음 낸 값 |
| 5. 변이 엇갈릴 때 가장 가까운 점이 틀림 | 틈 0이면 교점을 씀 | 닿은 옛 두 판에서 남쪽 서쪽 진열대 남동 모서리 `clean_yield` 갈래가 0.0에서 0.0005 · 0.0007로 바뀌고, 0.0은 남쪽 · 동쪽 면 갈래에 남음 |
| 6. 2 cm 아래 구간이 2 cm 넘는 표본을 건너뜀 | 그 짝의 모든 표본을 보고 2 cm 넘는 표본에서 끊음 | 새벽 3_on 231.52 ~ 242.96 s 그대로 |
| 7. 문서의 "3판에만" | 위 4절 표에 다섯 판 값(0.1116 포함)을 적음 | - |

## 못 한 것

- 새벽 3_on 순간의 local costmap 칸 값은 그 판 bag에 토픽이 없어 볼 수 없다.
- 재시험에서는 그 모서리의 `clean_tuck` 회전이 나오지 않아, 좁은 틈 costmap에서 그 움직임의 틈은 아직 재지 못했다.
- `general_goal_checker` 사용 여부는 launch 값을 보지 않아 추측으로 남겼다. 스캔 거르개가 그 순간의 스캔을 실제로 걸렀는지도 보지 않았다.
- 12-02 재측정 판 원자료(학원 PC)는 없어 그 판들로는 견주지 못했다.
