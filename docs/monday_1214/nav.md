# 월요일(12-14) 학원 실물: 주행 절

> **기준 트리: `release/demo-1214`(= `feat/demo-nav-1214` 포함).** 이 문서를 쓴 12-12에는 두 브랜치가 아직 없다.
> 아래 `NAV_CTL` · `NAV_PLANNER` · `LOCAL_INFLATION` 명령은 그 브랜치에서 만들 이름을 그대로 적은 것이다.
> **그 브랜치가 확정되면 명령을 한 번 맞춰 볼 것**(맞춰 볼 곳은 끝의 "확인 필요" 목록).
> **12-12 05:0x 갱신(창 3):** `feat/demo-nav-1214`이 **eeac89244**로 확정됐다(push). 9절 1 ~ 6번은 그 브랜치에서 맞춰 봤고 결과를 9절에 적었다. `release/demo-1214`에 그대로 들어갔는지는 창 2가 본다.

- 쓴 곳: 집 PC, 로봇 · 배포 · Gazebo 없이 저장소만 읽고 썼다. 바탕 `origin/main` a3b81e005.
- 번호는 사용자 원문 번호 그대로다. 3 · 4 · 6 · 7은 다른 절 몫이다.
- 순서: 1 → 2 → (다른 절) → 5 → 8. 5 · 8은 시간이 남을 때만 한다(5는 사용자 12-11 21:50 결정 "A3g 다음, 시간 되면").
- 로봇: pode2 하나, 몸은 P-1 (0.12, 0.10)에 북쪽으로. 장애물: 사용자가 놓는 3개, 이 절 내내 같은 자리.
- 배포는 늘 **[사용자 확인]**이다. 이 문서의 어느 명령도 사용자 말 없이 배포하지 않는다.

## 0. 공통

### 0.1 변수 · 함수

학원 PC 새 터미널마다 실행서 `origin/docs/real-runbook-2026-12-10`의 1.1 · 1.2절(변수 · 함수)을 붙여 넣는다. 12-10 A3g 판 도구 `results/2026-12-10/mppi_a3_real/scripts/wrappers/env_rb.sh`(브랜치 `exp/mppi-a3-real-2026-12-10`)가 같은 변수 · 함수를 담고 있어 이것 하나로 대신할 수 있다(`OUT`이 `~/real_<월일>`이 된다).

```bash
source /home/ane/ros2camp/wt/mppi-a3-real-1210/results/2026-12-10/mppi_a3_real/scripts/wrappers/env_rb.sh
ss -lun | grep ':11811 ' || bash $WT/rw-main/tools/real_pode/discovery_server.sh   # 없을 때만(실행서 1.3절)
```

- `env_rb.sh`는 `$WT/rw-main/tools/real_pode/pc_env.sh`와 `$RB`(= `$WT/rw-runbook-1210`)의 `stack_check.sh` · `start_judge.py` · `kit_check.sh`를 쓴다. 두 worktree가 학원 PC에 있어야 한다.
- 시작 자리: 실행서 표대로 **pode2 = P-1 = `0.12 0.10 1.5708`**. 주의: 지시문의 예 `start.sh pode2 0.38 0.10 1.5708`의 0.38은 P-2 좌표다. `run_a3.sh`도 P-1에서 띄우므로 이 문서는 0.12를 쓴다.

### 0.2 다리(12-10 A3g 판과 같은 자리)

`run_a3.sh`의 자리표(map, m): P-1 (0.12, 0.10, 90°), O_OUT (0.18, 0.62, 지난 자리 → 이 자리 방향), E-3 (0.64, 0.24, 90°), Q2 (1.66, 0.15, 0°).
한 바퀴(묶음) = O_OUT → E-3 (trip), E-3 → Q2 (cart), Q2 → E-3 (return, 판정 밖), E-3 → O_OUT (trip).

손으로 보내는 goal(1 · 5 · 8단계, 스크립트가 없는 칸). 방향은 `run_a3.sh`의 `quat()`과 같은 식으로 계산한 값이다.
`g`는 구간마다 `runs/legs_<TAG>.csv`에 `run_a3.sh`와 같은 머리로 한 줄씩 남긴다. 그래서 0.4절의 `cell_summary.py` · `clearance_speed.py`가 손 goal 칸도 그대로 읽는다(창 3 결정 12-12: 손 goal 칸의 구간 표 문제를 이렇게 푼다).
`cell_summary.py`는 bag의 `navigate_to_pose/_action/status`로 goal 창을 잡고 legs 줄과 개수로 짝짓는다. 그래서 손 goal 칸의 bag은 `BAG_COSTMAP=1 BAG_MPPI_A3=g`로 켜고(status 토픽은 `BAG_MPPI_A3`가 더한다), 한 bag 안의 goal은 모두 `g`로 보낸다(다른 창에서 goal을 보내면 개수가 어긋나 짝짓지 않는다).

```bash
A3D=$WT/mppi-a3-real-1210/results/2026-12-10/mppi_a3_real
legs_init() {  # legs_init <TAG>: $A3D/runs/legs_<TAG>.csv를 새로 만든다(있으면 멈춤)
  LEGS=$A3D/runs/legs_$1.csv; GT=$1; GI=0
  [ -e "$LEGS" ] && { echo "$LEGS가 이미 있다. TAG를 바꾼다"; LEGS=; return 1; }
  echo "tag,idx,cell,planner,ctl,kind,from,to,cli_s,status,compute_ms" > "$LEGS"; }
g() {  # g X Y QZ QW KIND FROM TO   (칸 CELL · 계획기 PLN · controller CTL은 미리 정한다)
  local t0 t1 res st
  t0=$(date +%s.%N)
  res=$(timeout --foreground -s INT -k 10 120 ros2 action send_goal /pode2/navigate_to_pose nav2_msgs/action/NavigateToPose \
    "{pose: {header: {frame_id: map}, pose: {position: {x: $1, y: $2}, orientation: {z: $3, w: $4}}}}" 2>&1)
  t1=$(date +%s.%N)
  st=$(sed -n 's/.*Goal finished with status: \([A-Z_]*\).*/\1/p' <<< "$res" | tail -1); st=${st:-NO_RESULT}
  [ -n "${LEGS:-}" ] && echo "$GT,$GI,$CELL,$PLN,$CTL,$5,$6,$7,$(printf '%.1f' "$(echo "$t1 - $t0" | bc)"),$st,hand" >> "$LEGS"
  GI=$((GI + 1)); echo "$6 -> $7: $st"; [ "$st" = SUCCEEDED ]; }
# 자리 잡기 · 돌아가기는 칸 이름을 place로 둔다(cell_summary.py --cell 거름에서 빠진다)
c0=$CELL; CELL=place; g 0.18 0.62 0.665348 0.746533 place P-1 O_OUT; CELL=$c0   # 방향 83.4°
g 0.64 0.24 0.707107 0.707107 trip O_OUT E-3 &&
g 1.66 0.15 0.0 1.0 cart E-3 Q2 &&
g 0.64 0.24 0.707107 0.707107 return Q2 E-3 &&
g 0.18 0.62 0.941000 0.338407 trip E-3 O_OUT   # 방향 140.4°
c0=$CELL; CELL=place; g 0.12 0.10 0.707107 0.707107 place O_OUT P-1; CELL=$c0   # 끝나고 P-1로
```

- 각 줄 결과가 `SUCCEEDED`인지 본다. `&&`로 이어서 한 구간이라도 아니면 다음 줄을 보내지 않는다.

### 0.3 bag 토픽

필요한 토픽: local costmap · scan · cmd_vel · odom · tf.

- **main `tools/real_pode/bag_record.sh`에는 costmap이 없다.** 담는 토픽은 `/<ns>/` 아래 scan, odom, cmd_vel, amcl_pose, particle_cloud, plan, plan_kept, tf, tf_static, state뿐이고, 토픽을 더하는 인자도 없다(a3b81e005 확인).
- `exp/mppi-a3-real-2026-12-10`의 `bag_record.sh`에는 환경 변수 셋이 있다: `BAG_COSTMAP=1`(전역 · 지역 `costmap` · `costmap_updates`), `BAG_MPPI_A3=f|e|g`(블록 `compute_ms` · `delay_comp_pred`, `controller_selector`, `navigate_to_pose/_action/status`, `plan_keep/decision`), `BAG_IMU=1`(`imu_raw`). 12-10 `robot/bag_1210_navfn_a3g_abba.log`에는 `/pode2/local_costmap/costmap` · `/pode2/local_costmap/costmap_updates` · scan · tf · tf_static · cmd_vel · odom 구독 줄이 모두 있다.
- 그래서 이 절의 bag은 **`BAG_COSTMAP=1`을 붙여 켠다**:

```bash
ssh $P2 'cd ~/nav2fleet_real && BAG_COSTMAP=1 ./bag_record.sh start pode2 <TAG>'   # start.sh보다 먼저
ssh $P2 'cd ~/nav2fleet_real && ./bag_record.sh stop'                              # 판 끝(stop.sh 뒤)
```

- 확인 필요: `release/demo-1214`의 `bag_record.sh`가 `BAG_COSTMAP`을 받는지. main 판은 그 변수를 읽지 않으므로 오류 없이 무시하고 costmap 없이 녹화한다. 켠 뒤 `logs/bag_<TAG>.log`에 `Subscribed to topic '/pode2/local_costmap/costmap'` 줄이 있는지 본다.
- 떨어지면: PC에서 따로 `ros2 bag record -s mcap -o ~/real_1214/costmap_<TAG> /pode2/local_costmap/costmap /pode2/local_costmap/costmap_updates`를 함께 돌린다(Wi-Fi로 받는 값이라 빠짐이 있을 수 있음, 해 본 적 없음).

### 0.4 매 단계 기록할 것(2 · 5 · 8단계)

| 값 | 어떻게 | 도구 |
|---|---|---|
| 장애물 10 ~ 15 cm 옆 속도 | 라이다 최솟값 0.10 ~ 0.15 m 구간의 명령 vx 평균(vx > 0.01만), 구간 끝 자리 0.3 m 안 표본 뺌 | `clearance_speed.py --end-skip 0.3`(브랜치 `exp/mppi-a3h-2026-12-11`, `results/2026-12-11/mppi_a3h/scripts/`) |
| 가던 중 제자리 회전 횟수 | 구간 안 제자리 회전 조각 수에서 출발 회전(첫 전진 명령 전)과 도착 회전(마지막 전진 명령 뒤)을 뺀다 | `turn_stop_count.py`(브랜치 `tools/turn-stop-count-2026-12-12`, 12-12 창 3이 만듦). 조각은 `cell_summary.py`의 `is_rot`(명령 v = 0, w ≠ 0) · `rot_pieces`를 그대로 쓰고, 길이 0.3 s 이상만 센다(정의 `results/2026-12-12/turn_stop_count/definition.md`) |
| 0.5 s 넘는 멈춤 횟수 | 구간 안, 출발 뒤 · 도착 전에 odom이 0.5 s 넘게 서 있던 횟수 | 같은 도구. "서 있음"은 odom |vx| < 0.01 m/s이고 |wz| < 0.05 rad/s, 첫 · 마지막 전진 명령 사이에서 0.5 s를 넘게 이어진 줄의 수다(같은 정의 문서). `cell_summary.py`는 10 s 멈춤만 낸다 |
| 배터리 잔량 | 판 앞 · 판 뒤. 판 앞은 `run_a3g.sh`가 찍고, `run_a3.sh`는 띄운 뒤 `/pode2/battery/percent`를 찍는다 | 아래 `bat` 한 줄 |

```bash
# 배터리(run_a3g.sh의 bat()과 같은 명령, 스택 없이 ssh로 읽음)
bat() { ssh $P2 'cd ~/pinky_pro/build/pinky_bringup/build/lib && python3 -c "from pinky_bringup.pinky_battery import Battery; b = Battery(); print(f\"{b.battery_percentage():.1f} % {b.get_voltage():.3f} V\"); b.close()"'; }
bat
```

bag에서 값 뽑기(학원 PC, bag이 있는 곳에서. `A3D=$WT/mppi-a3-real-1210/results/2026-12-10/mppi_a3_real`):

```bash
source /opt/ros/jazzy/setup.bash; cd $A3D
python3 scripts/export_motion_csv.py robot/<TAG> motion/<TAG>                     # cmd_vel · odom · amcl · scan_min · selector CSV
python3 scripts/cell_summary.py --legs runs/legs_<TAG>.csv --bag robot/<TAG> --cell mppi_navfn --csv summary/<TAG>_mppi.csv
python3 scripts/cell_summary.py --legs runs/legs_<TAG>.csv --bag robot/<TAG> --cell rpp_navfn  --csv summary/<TAG>_rpp.csv
python3 <A3h worktree>/results/2026-12-11/mppi_a3h/scripts/clearance_speed.py --end-skip 0.3 \
  --real motion/<TAG> summary/<TAG>_mppi.csv motion/<TAG> summary/<TAG>_rpp.csv
# 가던 중 제자리 회전 · 0.5 s 멈춤(<회전 도구 worktree> = tools/turn-stop-count-2026-12-12, 요약 CSV마다 한 번)
python3 <회전 도구 worktree>/results/2026-12-10/mppi_a3_real/scripts/turn_stop_count.py \
  --summary summary/<TAG>_mppi.csv --motion motion/<TAG> --csv summary/<TAG>_mppi_turns.csv
```

- `turn_stop_count.py`는 같은 폴더의 `cell_summary.py`를 import한다. 그래서 회전 도구 worktree 안의 사본으로 돌린다(12-10 자료로 확인한 결과는 그 브랜치 `results/2026-12-12/turn_stop_count/results_1210.md`).

- 손 goal 칸의 `--cell` 이름: 1단계 `rpp_navfn`, 5단계 `rpp_navfn` · `rpp_smac2d`, 8.1 `a3g_navfn` · `a3h1_navfn`, 8.2 `a3h2_navfn`(아래 각 절에서 `CELL`로 정한다).
- `clearance_speed.py`는 표의 둘째 칸(0.10 ~ 0.15)이 이 값이다. "전 방향 · 명령 vx" 표를 쓴다(12-10 · 12-11 비교값과 같은 정의).
- 확인 필요: 학원 PC에 `exp/mppi-a3h-2026-12-11` worktree가 있는지와 그 경로(위 `<A3h worktree>`). 없으면 `git -C $PD worktree add --detach $WT/a3h-1211 origin/exp/mppi-a3h-2026-12-11`.
- 비교값(12-10, goal 앞 0.3 m 뺌, 10 ~ 15 cm): A3g 0.081 m/s (503) · RPP 0.118 (170)(`docs/mppi_a3h_criteria_2026-12-11.md` 2.1절 (다)).

### 0.5 고르는 법(`feat/demo-nav-1214`에서 만드는 중)

`tools/real_pode/start.sh` 앞에 환경 변수 한 줄로 고른다.

| 변수 | 값 |
|---|---|
| `NAV_CTL` | 비움(지금과 같음, RPP) · `rpp` · `a3g` · `a3h1` |
| `NAV_PLANNER` | 비움 · `navfn` · `smac2d` |
| `LOCAL_INFLATION` | 비움 · `<cost_scaling_factor>,<inflation_radius>`(A3h2는 `100,0.0875`) |

예: `NAV_CTL=a3g NAV_PLANNER=navfn ./start.sh pode2 0.12 0.10 1.5708`.

---

## 1. RPP 한 바퀴 (배포 확인)

목적: pode2에 올린 `release/demo-1214` 키트가 지금과 같은 RPP + NavFn으로 뜨고 도는지 본다.

준비:
1. **[사용자 확인]** pode2에 `release/demo-1214` 배포(실행서 2절 절차 그대로, `<SRC>` = 그 브랜치 worktree, `<SHA>` = 그 HEAD 앞 8자). 12-10 끝에 pode2에는 A3g 키트 b4b50866이 올라가 있었다(A3 README "지금 상태").
2. 상태 보기: `ssh $P2 'cat ~/nav2fleet_ws/src/SOURCE_COMMIT; vcgencmd measure_temp; vcgencmd get_throttled'`, `pode_ps $P2`(끝 코드 0), `$RB/tools/real_pode/kit_check.sh $P2 <SRC>`.

명령:

```bash
T=1214_rpp_lap
jlog "== START $T $(date +%H:%M:%S) RPP 한 바퀴(배포 확인), pode2 몸 P-1, 로봇 소스 $(ssh $P2 'cat ~/nav2fleet_ws/src/SOURCE_COMMIT')"
legs_init $T; CELL=rpp_navfn PLN=navfn CTL=FollowPathGoal
ssh $P2 'cd ~/nav2fleet_real && BAG_COSTMAP=1 BAG_MPPI_A3=g ./bag_record.sh start pode2 1214_rpp_lap'
out=$(timeout -k 5 60 ssh -o ConnectTimeout=5 $P2 "cd ~/nav2fleet_real && ./start.sh pode2 0.12 0.10 1.5708 0.12"); echo "$out"
LOG[pode2]=$(sed -n 's/.*, log \(\/.*\)$/\1/p' <<< "$out" | tail -1)
pode_wait_idle pode2 180; w=$?; pode_judge pode2 $T P-1; j=$?; jlog "== CELL $T pode2 IDLE=$w JUDGE=$j"
[ $w = 0 ] && [ $j = 0 ] || { echo "멈춤: IDLE $w · 판정 $j. goal을 보내지 않는다"; pode_down $P2; }   # 멈췄으면 아래 줄은 치지 않는다
for q in "controller_server controller_plugins" "planner_server GridBased.plugin" "local_costmap/local_costmap inflation_layer.inflation_radius"; do
  set -- $q; echo "$2 = $(timeout 15 ros2 param get /pode2/$1 $2 2>&1 | tr -s '\n' ' ')"; done
# 0.2절 g 여섯 줄(P-1 → O_OUT → E-3 → Q2 → E-3 → O_OUT → P-1)
pode_down $P2   # stop.sh · bag_record.sh stop · 확인
```

통과 기준:
- `kit_check.sh` `같음: 로봇 소스 = <SHA>`, `CELL ... IDLE=0 JUDGE=0`(G12 · G11 합격, 실행서 3.1절).
- `planner_server GridBased.plugin` = `nav2_navfn_planner::NavfnPlanner`, local `inflation_radius` = `0.15`(지금 값, A3h 기준 1절). controller 목록에 `FollowPathGoal`.
- 다섯 구간 모두 `SUCCEEDED`, 접촉 0(사용자 눈), 10 s 넘게 서 있지 않음.
- bag 로그에 local costmap 구독 줄(0.3절).

떨어지면: 판을 멈추고 사용자에게 알린다. 키트 문제면 **[사용자 확인]** 뒤 pode2를 지금 main으로 되돌리고(실행서 7.5.5와 같은 꼴, SHA만 바꿈), 시연은 그 키트의 RPP + NavFn으로 간다.

---

## 2. A3g 재확인

규칙: `exp/mppi-a3-real-2026-12-10`의 `results/2026-12-10/mppi_a3_real/README_real_1210.md` "남은 일" 1번 그대로(지시문의 `README.md`는 그 폴더에 없고 이 파일이다).
P-1, ABBA, 2바퀴 이상(도구는 칸마다 3묶음), 같은 장애물 3개, 판정 기준 그대로(`criteria.md` "판정" 1 ~ 5, 장면 trip · cart마다). 배터리는 충전한 상태로 시작한다.

### 2.1 명령(12-10 도구 그대로)

```bash
# 판 전: 장애물 3개 같은 자리, pode2 몸 P-1 북쪽, 충전기 뺌, 디스커버리 서버 떠 있음
DRY=1 TAG=dry MPPI_A3=g CELLS=navfn ORDER=abba $WT/mppi-a3-real-1210/results/2026-12-10/mppi_a3_real/scripts/run_a3.sh | less   # 명령 순서만
$WT/mppi-a3-real-1210/results/2026-12-10/mppi_a3_real/scripts/wrappers/run_a3g.sh
```

`run_a3g.sh`가 하는 일(파일에서 읽은 그대로):
- `WAIT_GO=0 BAG_COSTMAP=1 BLOCKS=3 RVIZ=0 ORDER=abba TEMP_MAX=78`, TAG `<월일>_navfn_a3g_abba`(월요일이면 `1214_navfn_a3g_abba`, `RUN_TAG=`로 바꿈). 같은 TAG가 `runs/`에 있으면 `run_a3.sh`가 멈춘다.
- 시작 전 pode2 온도가 65 °C 이하가 될 때까지 30 s마다 기다리고, 배터리가 `BATT_MIN`(기본 50) %를 넘어야 시작한다.
- `run_a3.sh`가 bag(`BAG_COSTMAP=1 BAG_MPPI_A3=g BAG_IMU=1`) · CPU 기록을 켜고, NavFn으로 한 번 띄워 A3g · RPP · RPP · A3g · A3g · RPP 차례로 묶음을 돈다(controller는 멈춘 동안 `/pode2/controller_selector`로 고름). 끝나면 시작 판정(`start_judge.py --slot P-1`)을 `judge.log`에 남긴다.
- 기록: `results/2026-12-10/mppi_a3_real/runs/`(`legs_<TAG>.csv` · `params_<TAG>.csv` · `run_<TAG>.log`), 가져온 bag · CPU · launch 로그는 `robot/`.

**확인 필요(release 키트에서 이 도구가 그대로 도는지):** `run_a3.sh`는 로봇에서 `MPPI_A3=g ./start.sh ...`로 띄우고(`LAUNCH_ENV[navfn]`), 블록 이름 `FollowPathMPPI_G_settle_A3_e_f_g` · 회전 가속 3.2 · shim 문턱 0.5를 파라미터로 확인한다. `release/demo-1214`의 `start.sh`가 `MPPI_A3=g`를 계속 받는지, 아니면 `NAV_CTL=a3g`만 받는지, 블록 이름이 같은지 맞춰 봐야 한다.
- 창 3이 12-12에 `feat/demo-nav-1214`에 `MPPI_A3=g`를 `NAV_CTL=a3g`와 같은 뜻으로 받게 해 달라고 넣었다(확정 뒤 맞춰 본다). 받으면 12-10 도구를 고치지 않고 그대로 돈다.
- 떨어지면(받지 않으면) 창 3 결정(12-12)은 (가)다. 배포를 한 번 더 하지 않아도 되기 때문이다. (나)는 (가)가 막힐 때만 쓴다. (가) `run_a3.sh` 82줄 `LAUNCH_ENV[navfn]`을 `NAV_CTL=a3g NAV_PLANNER=navfn`으로 바꾼 사본으로 돈다, (나) **[사용자 확인]** pode2에 A3g 키트를 다시 배포하고(`deploy_a3g.sh`는 `$WT/mppi-a3-real-1210`의 HEAD를 보낸다. 12-10에 올린 것은 b4b50866) 12-10 도구 그대로 돈 뒤 release로 되돌린다.

### 2.2 통과 기준(바꾸지 않음)

`criteria.md` 판정, 장면(trip · cart)마다, 같은 판 RPP 묶음과 견줌:
1. 성공 전부. 2. 접촉 0(사용자 눈, 다리 번호와 함께). 3. 10 s 멈춤 0. 4. turn_s 평균 ≤ RPP 평균 + 1.0 s. 5. 지나침 평균 ≤ 15°.
- 묶음: README "남은 일" 1번과 "한계"대로 **칸마다 3묶음 이상**을 채운다(criteria.md의 "2바퀴 이상"보다 이것이 엄하다). 판이 끊겨 3묶음이 안 되면 통과로 치지 않고, 다시 돌지는 사용자가 정한다.
- 판정 도구: 0.4절 `cell_summary.py`(장면별 turn_s · 10 s 멈춤 · 지나침).

통과면: 규칙대로 시연 controller를 A3g로 바꾼다(`NAV_CTL=a3g`). 바꾸는 말은 사용자가 한다.
떨어지면(미달): MPPI는 시연 후보에서 닫고 시연은 RPP + NavFn 그대로(`NAV_CTL` 비움). 8단계(A3h1)도 하지 않는다(A3h 기준 6절 2번: "A3g가 통과하고 시간이 남으면").

### 2.3 기록만(판정 밖)

0.4절 넷: 10 ~ 15 cm 옆 속도(A3g · RPP 따로), 가던 중 제자리 회전 횟수, 0.5 s 넘는 멈춤 횟수, 배터리 잔량(판 앞 · 판 뒤). 온도(칸 앞, 끝)와 `vcgencmd get_throttled`도 적는다.

---

## 3. (다른 절)

## 4. (다른 절)

---

## 5. Smac 2D 한 칸

목적: 전역 계획기만 바꿔(controller는 RPP 그대로) NavFn과 같은 다리에서 가던 중 제자리 회전 횟수를 견준다. 근거: `exp/smac2d-2026-12-10` `results/2026-12-10/smac2d/README.md`(Gazebo (나) 전체 판정 "Smac 2D 후보", 제자리 회전 합 593° ≤ 616°, 차이 3.7 %는 판 사이 흩어짐과 비슷한 크기).

계획기는 launch 안에서 바꿀 수 없으므로 두 번 띄운다. **띄우기 전마다 pode2 몸을 손으로 P-1에 북쪽으로 옮긴다**(2단계 `run_a3.sh`와 손 바퀴는 O_OUT에서 끝나는데 `start.sh`는 P-1 좌표를 준다). 차례: NavFn → Smac 2D(시간이 되면 NavFn을 한 번 더, ABA).

```bash
# 두 함수를 같은 터미널(0.2절 g를 정의한 터미널)에 붙여 넣는다. 루프로 돌리지 않는다(read가 g 줄을 먹기 때문)
s5_start() {  # $1 = navfn 또는 smac2d
  L=$1; T=1214_rpp_$L
  jlog "== START $T $(date +%H:%M:%S) Smac 2D 칸($L), RPP, pode2 몸 P-1, 장애물 3개 그대로"
  legs_init $T || return 1; CELL=rpp_$L PLN=$L CTL=FollowPathGoal
  ssh $P2 "cd ~/nav2fleet_real && BAG_COSTMAP=1 BAG_MPPI_A3=g ./bag_record.sh start pode2 $T"
  out=$(timeout -k 5 60 ssh -o ConnectTimeout=5 $P2 "cd ~/nav2fleet_real && NAV_PLANNER=$L ./start.sh pode2 0.12 0.10 1.5708 0.12"); echo "$out"
  LOG[pode2]=$(sed -n 's/.*, log \(\/.*\)$/\1/p' <<< "$out" | tail -1)
  pode_wait_idle pode2 180; w=$?; pode_judge pode2 $T P-1; j=$?; jlog "== CELL $T pode2 IDLE=$w JUDGE=$j"
  [ $w = 0 ] && [ $j = 0 ] || { echo "멈춤: $L 칸 IDLE $w · 판정 $j. goal을 보내지 않고 다음 칸도 하지 않는다"; pode_down $P2; return 1; }
  timeout 15 ros2 param get /pode2/planner_server GridBased.plugin
  echo "이제 0.2절 g 여섯 줄(자리 잡기 + 한 바퀴 + P-1로, 두 바퀴면 가운데 넷을 한 번 더)을 이 터미널에 치고, 끝나면 s5_end"
}
s5_end() { pode_down $P2; }
# 차례: s5_start navfn → g 여섯 줄 → s5_end → (몸을 P-1로 옮김) → s5_start smac2d → g 여섯 줄 → s5_end
# s5_start가 1을 내면(멈춤) 다음 칸으로 가지 않는다
```

- 손 goal도 `g`가 `runs/legs_<TAG>.csv`를 남기고 bag에 status가 있으므로(0.2절), 0.4절 도구를 `--legs runs/legs_1214_rpp_<L>.csv --cell rpp_<L>`로 그대로 돌린다. `run_a3.sh`는 `CELLS`가 navfn · lattice만 받아 이 칸에 쓰지 않는다.

통과 기준(두 칸 모두):
- `GridBased.plugin`이 NavFn 칸은 `nav2_navfn_planner::NavfnPlanner`, Smac 2D 칸은 Smac 2D 플러그인(확인 필요: 정확한 이름은 `feat/demo-nav-1214`의 params에서 맞춰 본다).
- `CELL ... IDLE=0 JUDGE=0`, 모든 구간 `SUCCEEDED`, 접촉 0(사용자 눈), 10 s 멈춤 0.
- 비교: 다리마다 가던 중 제자리 회전 횟수(0.4절 정의). Smac 2D 합 ≤ NavFn 합이면 "실물에서도 Smac 2D 쪽 지지"로 적는다. 바꿀지는 사용자가 정한다(한 칸 표본이라 판정이 아니라 기록이다).

떨어지면: Smac 2D 칸에서 실패 · 접촉 · 10 s 멈춤이 하나라도 나면 그 칸을 멈추고 NavFn 그대로 간다(`NAV_PLANNER` 비움). Gazebo에서도 통로 카트 장면 Smac 2D 한 판에 RPP "앞에 충돌" 멈춤 2번이 있었다(README "(나) 결과").

기록만: 0.4절 넷, 그리고 구간 시간.

---

## 6. (다른 절)

## 7. (다른 절)

---

## 8. A3h1 기록 칸

목적: 기록만. **시연 controller는 바꾸지 않는다.** 12-11 Gazebo 판정에서 A3h1(A3g + `CostCritic.cost_weight` 1.0 → 0.5)은 6번 안전 조건(v4s_wide 0.031 < 0.033)과 7번 바꿀 이유(1.04배)를 못 채워 "미달"이었다(`results/2026-12-11/mppi_a3h/README.md` "판 결과"). 실물에서 장애물 옆 속도가 어떻게 나오는지만 남긴다.
조건: 2단계 A3g가 통과했고 시간이 남을 때. **주의:** A3h 기준 6절 2번은 "4.4절에서 고른 후보 하나(없으면 하지 않음)"라고 적었고, 12-11 판에서 A3h1 · A3h2 모두 미달이라 고른 후보가 없다. 그 규칙대로면 하지 않는 칸이다. **창 3 결정(12-12, 사용자가 "자율로 정하고 중요한 것은 보고에 남기라"고 한 뒤)**: 돈다. 6절 2번은 시연 후보를 고르는 규칙이고, 사용자 12-12 02:40 지시는 이 칸을 "기록 칸, 시연 controller는 바꾸지 않음"으로 따로 정했기 때문이다. 판정에 쓰지 않고 기록만 남긴다. 2단계 A3g가 미달이면 하지 않는다는 조건은 그대로 둔다.

띄우기 전 pode2 몸을 손으로 P-1에 북쪽으로 옮긴다(8.2도 같다).

### 8.1 A3h1(같은 launch에서 A3g와 번갈아)

```bash
T=1214_a3g_a3h1
jlog "== START $T $(date +%H:%M:%S) A3h1 기록 칸: A3g · A3h1 번갈아(ABBA), pode2 몸 P-1, 장애물 3개 그대로, 배터리 $(bat)"
legs_init $T; PLN=navfn
ssh $P2 "cd ~/nav2fleet_real && BAG_COSTMAP=1 BAG_MPPI_A3=g ./bag_record.sh start pode2 $T"
out=$(timeout -k 5 60 ssh -o ConnectTimeout=5 $P2 "cd ~/nav2fleet_real && NAV_CTL=a3h1 NAV_PLANNER=navfn ./start.sh pode2 0.12 0.10 1.5708 0.12"); echo "$out"
LOG[pode2]=$(sed -n 's/.*, log \(\/.*\)$/\1/p' <<< "$out" | tail -1)
pode_wait_idle pode2 180; w=$?; pode_judge pode2 $T P-1; j=$?; jlog "== CELL $T pode2 IDLE=$w JUDGE=$j"
[ $w = 0 ] && [ $j = 0 ] || { echo "멈춤: IDLE $w · 판정 $j. goal을 보내지 않는다"; pode_down $P2; }   # 멈췄으면 아래 줄은 치지 않는다
timeout 15 ros2 param get /pode2/controller_server controller_plugins   # A3g · A3h1 블록이 둘 다 있어야 한다
sel() { timeout 20 ros2 topic pub --once -w 1 --keep-alive 3 --qos-durability transient_local --qos-reliability reliable \
  /pode2/controller_selector std_msgs/msg/String "{data: $1}"; sleep 2; CTL=$1 CELL=$2; }   # sel <블록> <칸>. run_a3.sh select_ctl과 같은 QoS, 멈춘 동안만
sel FollowPathGoal place; g 0.18 0.62 0.665348 0.746533 place P-1 O_OUT   # 자리 잡기(RPP, 세지 않음)
# 묶음마다: sel <블록> <칸> → 0.2절 g 가운데 네 줄(O_OUT → E-3 → Q2 → E-3 → O_OUT). 차례 A3g · A3h1 · A3h1 · A3g
#   A3g:  sel FollowPathMPPI_G_settle_A3_e_f_g a3g_navfn     A3h1: sel <8.1 아래 블록 이름> a3h1_navfn
sel FollowPathGoal place; g 0.12 0.10 0.707107 0.707107 place O_OUT P-1   # 끝나고 P-1로
pode_down $P2
```

- 블록 이름: A3g = `FollowPathMPPI_G_settle_A3_e_f_g`(실물 키트에서 확인됨), A3h1 = 시뮬 이름 `FollowPathMPPI_G_settle_A3_e_f_g_h1`(A3h 기준 1절). **확인 필요**: 실물 키트에는 A3h1 블록이 아직 없다(`exp/mppi-a3h-2026-12-11`의 `pode/pode_nav_config/params/`에 h1 없음). `feat/demo-nav-1214`가 넣는 블록 이름과, `NAV_CTL=a3h1`이 A3g 블록도 함께 띄우는지(같은 launch에서 번갈아 돌려면 둘 다 있어야 함) 맞춰 본다. `run_a3.sh`는 MPPI 블록 하나와 RPP만 번갈아 돌 수 있어(`MPPI_CTLS` 하나) 이 칸에는 그대로 못 쓴다.

통과 기준(기록 칸이라 판정 대신 멈춤 조건): 모든 구간 `SUCCEEDED`, 접촉 0(사용자 눈), 10 s 멈춤 0. 하나라도 어기면 그 자리에서 멈추고 A3h1은 실물 후보에서도 닫는다. 기록: 0.4절 넷을 A3g · A3h1 따로.

떨어지면: `NAV_CTL=a3h1`이 뜨지 않거나 블록이 하나뿐이면 이 칸은 건너뛴다(시연과 무관).

### 8.2 A3h2(시간이 더 남으면, 8.1 바로 뒤)

A3h2 = controller는 A3g 그대로, local costmap 팽창만 `cost_scaling_factor` 100 · `inflation_radius` 0.0875(A3h 기준 3절, 12-11 21:50 사용자가 값 받아들임). 12-11 Gazebo에서 4번(회전 시간 ≤ RPP + 1.0 s, v4s_two · hall · side)을 못 채워 "미달"이었다. local costmap은 로봇마다 하나라 그 launch의 모든 controller가 이 값을 본다(A3h 기준 3.4절: RPP 충돌 검사 · pode_fsm BLOCKED · DelayCompShim · 관제 보고 판단은 바뀌지 않고, MPPI CostCritic 비용과 RViz 색만 바뀜). 그래서 다시 띄워 연달아 돈다.

```bash
T=1214_a3h2
legs_init $T; CELL=a3h2_navfn PLN=navfn CTL=FollowPathMPPI_G_settle_A3_e_f_g
ssh $P2 "cd ~/nav2fleet_real && BAG_COSTMAP=1 BAG_MPPI_A3=g ./bag_record.sh start pode2 $T"
out=$(timeout -k 5 60 ssh -o ConnectTimeout=5 $P2 "cd ~/nav2fleet_real && NAV_CTL=a3g NAV_PLANNER=navfn LOCAL_INFLATION=100,0.0875 ./start.sh pode2 0.12 0.10 1.5708 0.12"); echo "$out"
LOG[pode2]=$(sed -n 's/.*, log \(\/.*\)$/\1/p' <<< "$out" | tail -1)
pode_wait_idle pode2 180; w=$?; pode_judge pode2 $T P-1; j=$?; jlog "== CELL $T pode2 IDLE=$w JUDGE=$j"
[ $w = 0 ] && [ $j = 0 ] || { echo "멈춤: IDLE $w · 판정 $j. goal을 보내지 않는다"; pode_down $P2; }   # 멈췄으면 아래 줄은 치지 않는다
for p in inflation_layer.cost_scaling_factor inflation_layer.inflation_radius; do timeout 15 ros2 param get /pode2/local_costmap/local_costmap $p; done   # 100.0 · 0.0875
# 0.2절 g로 자리 잡기(P-1 → O_OUT, CELL=place) 뒤 A3g 두 바퀴(가운데 네 줄 두 번), 끝나고 P-1로
pode_down $P2
```

통과 기준 · 떨어지면: 8.1과 같다. 파라미터가 100.0 · 0.0875가 아니면 돌지 않는다.

---

## 9. 확인 필요 (`feat/demo-nav-1214` · `release/demo-1214` 확정 뒤 맞춰 볼 곳)

**12-12 05:0x `feat/demo-nav-1214` eeac89244에서 맞춰 본 결과(창 3, 저장소 · WSL 사본으로만, 로봇에서는 안 봄):**
- 1번 맞음: `NAV_CTL=rpp|a3g|a3h1` · `NAV_PLANNER=navfn|smac2d` · `LOCAL_INFLATION=<기울기>,<반지름>`. 잘못된 값은 `make_params.py`가 거절하고 `start.sh`가 exit 2로 끝난다(예: `LOCAL_INFLATION=100` → rc 2). `MPPI=1`+`NAV_CTL`(값과 상관없이), `NAV_CTL=a3g|a3h1`(또는 `MPPI_A3=g`)+`RL_POLICY`/`CLEANER`, `smac2d`+`CLEANER`, `NO_MOTION`과 함께도 거절한다. `NAV_CTL=rpp`는 지금과 같은 뜻이라 `RL_POLICY` · `CLEANER`와 함께 줘도 거절하지 않는다.
- 2번 맞음: `MPPI_A3=g`는 `NAV_CTL=a3g`와 같다(둘을 함께 주면 거절, 빈 `MPPI_A3`는 끔). 12-10 키트(e1b30b503)의 `MPPI_A3=g` 파라미터와 이 브랜치 `NAV_CTL=a3g` 파라미터가 파일 전체에서 같다(서브에이전트 확인). 그래서 2.1절 (가)는 필요 없고 `run_a3.sh`를 그대로 쓴다.
- 3번 맞음: 블록 이름 `FollowPathMPPI_G_settle_A3_e_f_g`, `pode/pode_nav_config/params/nav_ctl_blocks.yaml`에 `max_angular_accel: 3.2` · `angular_dist_threshold: 0.5`(b4b50866 mppi_a3.yaml 그대로 옮김).
- 4번 맞음: `NAV_CTL=a3h1`이면 `controller_plugins`에 `FollowPathMPPI_G_settle_A3_e_f_g`와 `FollowPathMPPI_G_settle_A3_e_f_g_h1`이 둘 다 들어가고 Nav2 goal은 A3g로 시작한다. h1은 A3g와 `CostCritic.cost_weight`(1.0 → 0.5)만 다르다.
- 5번 맞음: 키 이름은 `GridBased` 그대로이고 플러그인만 `nav2_smac_planner::SmacPlanner2D`로 바뀐다. **로봇에 `nav2_smac_planner`가 깔려 있는지는 아무도 확인하지 않았다**(5단계 전에 `ssh $P2 'ros2 pkg prefix nav2_smac_planner'`).
- 6번 맞음: `bag_record.sh`가 `BAG_COSTMAP=1`(전역 · 지역 costmap · costmap_updates), `BAG_MPPI_A3=f|e|g`, `BAG_IMU=1`을 받는다(12-10 판 그대로). 새로 `BAG_MAX_BYTES`(기본 90000000 → 녹화 명령에 `--max-bag-size 90000000`, 0이면 안 나눔)가 붙었다. 나뉜 bag은 **폴더째** 열어야 조각을 모두 읽는다(`.mcap` 파일 하나만 열면 그 조각만). `BAG_MPPI_A3=g`는 h1 블록의 `compute_ms` · `delay_comp_pred`를 녹화하지 않는다(8.1 기록 칸에서 h1 계산 시간은 bag에 없다).
- 그 밖: `deploy.sh`가 `pode_delay_comp`를 함께 보낸다(A3g의 DelayCompShim). `start.sh`는 잘못된 SPEED · RL 정책 이름에도 이제 exit 2를 낸다(main은 1).

1. `start.sh`의 세 변수 이름과 값(`NAV_CTL` · `NAV_PLANNER` · `LOCAL_INFLATION`), 잘못된 값을 거절하는지.
2. `start.sh`가 옛 `MPPI_A3=g`도 받는지(창 3이 `feat/demo-nav-1214`에 요청함) → 2단계 `run_a3g.sh`를 그대로 쓸 수 있는지. 못 받으면 2.1절 (가).
3. `NAV_CTL=a3g`의 블록 이름이 `FollowPathMPPI_G_settle_A3_e_f_g`이고 `run_a3.sh`의 파라미터 확인(회전 가속 3.2, shim 문턱 0.5)을 통과하는지.
4. `NAV_CTL=a3h1`의 블록 이름, 그리고 A3g 블록도 같은 launch에 뜨는지(8.1).
5. `NAV_PLANNER=smac2d`의 플러그인 이름과 `GridBased` 키 이름(5단계 확인 줄).
6. `bag_record.sh`가 `BAG_COSTMAP=1` · `BAG_MPPI_A3=g`를 받는지(0.3절). main 판은 받지 않는다. 창 3이 `feat/demo-nav-1214`에 12-10 판을 들여오도록 요청했다.
7. 가던 중 제자리 회전 횟수 · 0.5 s 넘는 멈춤 횟수: `tools/turn-stop-count-2026-12-12`의 `turn_stop_count.py`로 센다(0.4절). 학원 PC에 그 브랜치 worktree를 만든다: `git -C $PD worktree add --detach $WT/turncount-1212 origin/tools/turn-stop-count-2026-12-12`.
8. 학원 PC의 `exp/mppi-a3h-2026-12-11` worktree 경로(`clearance_speed.py`).
9. 손 goal 칸의 구간 표: 0.2절 `g`가 `legs_<TAG>.csv`를 남기도록 바꿨다(창 3 결정 12-12). 월요일 전에 학원 PC에서 `g` 한 번(로봇 없이 `ros2 action send_goal`이 실패해도 줄이 남는지)과 `cell_summary.py`가 그 줄을 읽는지 맞춰 본다.
10. 2단계를 release 키트로 돌 경우 pode2의 `SOURCE_COMMIT`(12-10 끝 b4b50866 → 1단계 배포 뒤 release SHA).

## 근거 (읽은 곳)

- `origin/main` a3b81e005: `tools/real_pode/start.sh`, `tools/real_pode/bag_record.sh`, `tools/real_pode/README.md`, `tools/real_pode/real_pode.launch.py`(배터리 토픽 `battery/percent`).
- `origin/exp/mppi-a3-real-2026-12-10`: `results/2026-12-10/mppi_a3_real/README_real_1210.md`, `criteria.md`, `scripts/run_a3.sh`, `scripts/wrappers/run_a3g.sh` · `env_rb.sh` · `deploy_a3g.sh`, `scripts/cell_summary.py`, `scripts/export_motion_csv.py`, `robot/bag_1210_navfn_a3g_abba.log`, `tools/real_pode/bag_record.sh`.
- `origin/exp/mppi-a3h-2026-12-11`: `docs/mppi_a3h_criteria_2026-12-11.md`(1 · 2 · 3.4 · 4 · 6절), `results/2026-12-11/mppi_a3h/README.md`("판 결과"), `results/2026-12-11/mppi_a3h/scripts/clearance_speed.py`.
- `origin/exp/smac2d-2026-12-10`: `results/2026-12-10/smac2d/README.md`.
- `origin/docs/real-runbook-2026-12-10`: `docs/real_runbook_2026-12-10.md`(1.1 · 1.2 · 1.3 · 1.4 · 2 · 7.5절).
