# Smac State Lattice Pi 4 측정 순서 (약 13분, 주행 없음, 2026-12-04 준비)

목표: Pi 4가 Smac Lattice 후보(S)를 1 Hz 재계획 안에서 충분히 빨리 계산하는지, 그동안 controller 계산 시간이 상한을 지키는지 잰다.
판정 기준은 `docs/smac_lattice_criteria_2026-12-04.md` 2 · 3절이고 측정 전에 고정했다. 이 문서는 순서다. **아직 로봇에서 돌리지 않았다.** 사용자 말이 있을 때 학원에서 한다.

## 0. 무엇을 쓰나

- `tools/real_pode/plan_bench.py`: map_server + planner_server + lifecycle_manager + 고정 TF만 띄우고 compute_path_to_pose를 쌍마다 부른다. 바퀴 · controller · scan을 쓰지 않는다. 로봇 도메인(6 · 12)은 거절한다.
- `tools/real_pode/smac_pi4_cases.yaml`: compute_bench가 잴 경우 둘(RPP `rpp`, MPPI L1 `mppi_l1`). 값은 `pode_compute_bench/config/cases.yaml`과 같다.
- `tools/real_pode/samples_p95.py`: compute_bench 결과 폴더를 판정한다. 종료 코드(`exit_code.txt`), 경우마다 호출 수 · 오류 수(`runs.csv`), p95 · 50 ms 초과 수(`samples.csv`), `--plans`를 주면 계획과 겹친 구간(`window.txt`)까지 본다(종료 코드 0 통과, 1 미달).
- 결과는 로봇 `~/nav2fleet_real/logs/smac_<날짜>/` 아래에 둔다.

## 1. 미리 (PC, 측정 날 전에)

1. 이 브랜치(또는 합친 main)를 배포한다: `tools/real_pode/deploy.sh pinky@<로봇 주소>`. 배포 묶음에 `pode/pode_nav_config`(동작 조각 · 설정)와 `tools/real_pode`(위 세 파일)가 들어 있다.
2. 로봇에서 `cd ~/nav2fleet_ws && colcon build --packages-select pode_nav_config`.
3. 로봇에 설치되어 있는지 본다(`source ~/nav2fleet_real/env.sh` 뒤). 하나라도 없으면 측정하지 않는다.
   - `ros2 pkg prefix nav2_smac_planner` (없으면 사용자나 팀이 `sudo apt install ros-jazzy-nav2-smac-planner`. 이 작업은 설치하지 않는다)
   - `ros2 pkg prefix pode_compute_bench` · `ros2 pkg prefix nav2_mppi_controller` (12-02 L1 측정 때 깔았다. 없으면 3절은 빼고 2절만 한다)
   - `ls $(ros2 pkg prefix pode_nav_config)/share/pode_nav_config/params/smac_lattice/diff_2p5cm_r0p10.json`

## 2. 측정 (로봇, 약 13분)

로봇 한 대(예: pode2)에서 한다. **주행 스택은 내린다**(`~/nav2fleet_real/stop.sh`): 계획 시간만 따로 재고, 3절은 같은 Pi에서 controller 계산을 따로 띄워 겹친다. 바퀴는 움직이지 않는다.

모든 명령은 같은 터미널에서 이 환경으로 친다(로봇 도메인과 섞이지 않게, compute_bench.sh와 같은 방식). plan_bench는 도메인 71, compute_bench는 도메인 72다. 둘 다 `base_footprint` TF를 내므로(plan_bench는 map 원점 항등, compute_bench는 (0.40, 0.58)) 같은 도메인에 두지 않는다.

```bash
cd ~/nav2fleet_real && source env.sh
unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT ROS_STATIC_PEERS ROS_LOCALHOST_ONLY
export ROS_DOMAIN_ID=71 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_fastrtps_cpp
D=logs/smac_$(date +%F_%H%M); mkdir -p $D
vcgencmd measure_temp; vcgencmd get_throttled | tee $D/throttled_start.txt
# compute_bench(도메인 72): 시작 · 끝 시각(window.txt)과 종료 코드(exit_code.txt)를 남긴다. 폴더가 이미 있으면 안 돈다
cb() {
  mkdir "$1" || return 1; local s; s=$(date +%s.%N)
  ROS_DOMAIN_ID=72 $(ros2 pkg prefix pode_compute_bench)/lib/pode_compute_bench/compute_bench \
    --nav2-params $(ros2 pkg prefix pode_nav_config)/share/pode_nav_config/params/nav2_params.yaml \
    --map maps/arena_v7_a.yaml --cases smac_pi4_cases.yaml --n 600 --warmup 100 --out "$1" \
    > "$1/bench.log" 2>&1
  echo $? > "$1/exit_code.txt"; echo "$s $(date +%s.%N)" > "$1/window.txt"
}
```

| 분 | 할 일 | 명령 |
|---|---|---|
| 0~1 | NavFn 대조(판정 아님) | `python3 plan_bench.py --planner navfn --n 20 --out $D/navfn_empty` |
| 1~3 | S, 빈 지도 · 카트 장면(P1 · P2 · P4) | `python3 plan_bench.py --planner smac_lattice --n 20 --out $D/smac_empty` 뒤 `python3 plan_bench.py --planner smac_lattice --scene f_cart --n 20 --out $D/smac_f_cart` |
| 3~5 | S, 1 Hz 계속(P3) | `python3 plan_bench.py --planner smac_lattice --rate 1 --duration 120 --replans 5 --out $D/smac_1hz` |
| 5~7 | controller 대조, 계획 없이(판정 아님) | `cb $D/cb_alone` |
| 7~12 | **계획 중 controller(3절)** | 아래 블록 |
| 12~13 | 끝 확인 | `vcgencmd measure_temp; vcgencmd get_throttled \| tee $D/throttled_end.txt` |

계획 중 controller(3절): planner가 첫 계획에 성공한 뒤(`ready` 파일)에만 compute_bench를 시작한다. plan_bench 300 s 안에 compute_bench(경우 두 개, 경우마다 약 35 s + 띄우기)가 끝난다. 다시 돌릴 때 이전 판의 폴더 · `ready`를 잘못 보지 않게, 판마다 시각을 붙인 새 폴더를 쓰고(`$R`), `ready`의 pid가 지금 띄운 plan_bench(`$BG`)이고 성공 시각이 띄운 시각(`$S`) 뒤인지 본다. 판정에는 이 블록이 마지막에 찍은 `R=` 값을 쓴다.

```bash
R=$(date +%H%M%S); B=$D/smac_bg_$R; S=$(date +%s.%N)
python3 plan_bench.py --planner smac_lattice --rate 1 --duration 300 --replans 5 \
  --out $B > $B.txt 2>&1 &
BG=$!
ready() { [ -f $B/ready ] && awk -v p=$BG -v s=$S '{exit !($1 == p && $2 >= s)}' $B/ready; }
until ready || ! kill -0 $BG 2>/dev/null; do sleep 1; done
if ready; then cb $D/cb_with_smac_$R; else echo "planner가 준비되지 않았다: $B.txt"; fi
wait $BG; echo "R=$R"
```

- compute_bench는 controller 플러그인을 직접 불러 잰다. 속도 명령을 내지 않는다.
- 시간이 남으면(판정 아님): 쉬지 않고 계획(`--rate 0 --duration 120`)하며 compute_bench 한 번 더, 둘째 후보 `--set cache_obstacle_heuristic=true`와 `--lattice diff_2p5cm_r0p20.json`의 `--n 20`.

## 3. 판정 (PC나 로봇에서, 결과 폴더로)

| 기준 | 보는 곳 | 통과 |
|---|---|---|
| P1 | `smac_empty/summary.json`, `smac_f_cart/summary.json`의 `ok`와 `plans`(시작 첫 계획 1 + 쌍 8 × 20 = 161), `startup_ms`, `startup_fails`(시작 첫 성공 전 실패, plans.csv에 `kind=startup_fail`로 남는다. 수를 적는다) | `plans`가 161이고 `ok`와 같으며 `startup_ms`가 비지 않음(plan_bench 종료 코드 0과 같다) |
| P2 | 같은 파일의 `plan_p95_ms` · `plan_max_ms`(시작 첫 계획 · 첫 호출 · 재계획 모두 포함. `startup_ms` · `first_max_ms` · `replan_max_ms`도 적는다) | 각각 200 ms 이하 · 450 ms 이하 |
| P3 | `smac_1hz/plans.csv`의 `cpu_ms_per_plan` | 200 ms 이하 |
| P4 | `summary.json`의 `planner_vm_hwm_kb` | 204800 kB 이하 |
| P5 | `throttled_start.txt`, `throttled_end.txt` | 비트 0~3 꺼짐(0x0 또는 0x10000~0xf0000만) |
| 3절 | `python3 samples_p95.py $D/cb_with_smac_$R --n 600 --max-p95 25 --slow-ms 50 --plans $D/smac_bg_$R/plans.csv` | 종료 코드 0: compute_bench 종료 코드 0, `rpp` · `mppi_l1` 모두 호출 600 · 오류 0 · p95 25 ms 이하 · 50 ms 초과 0, compute_bench 창 내내 계획이 겹침(창 시작 이전의 가장 가까운 계획 · 창 안 계획 · 창 끝 이후의 가장 가까운 계획이 모두 성공이고 그 연속 간격이 2.5 s 이하) |

- 3절이 유효 조건(종료 코드 · 호출 수 · 오류 · 겹침)으로 FAIL이면 controller 미달이 아니라 판이 무효다. 원인을 적고 다시 잰다.
- 대조(`navfn_empty`, `cb_alone`)는 표에 함께 적되 판정에 쓰지 않는다.
- 결과를 본 뒤 기준을 바꾸지 않는다.

## 4. 결과를 보고 정하는 것

- P1~P5 · 3절 모두 통과: Gazebo 1단계(기준 문서 4절, `results/2026-12-04/smac_lattice/gz/run_cells.sh stage1`)를 사용자에게 제안한다.
- P2 · P3 미달: 둘째 후보(`cache_obstacle_heuristic: true`, 그다음 `diff_2p5cm_r0p20.json`)를 PC에서 먼저 재고 Pi에서 같은 기준으로 한 번 더. 그래도 미달이면 S를 접고 NavFn을 둔다.
- 3절 RPP 미달: S를 실물에 쓰지 않는다. RPP 통과 · L1만 미달: "S와 MPPI L1을 같이 쓰지 않는다"로 적는다.
- P5 비트 0~3: 그 판은 판정하지 않고 전원 · 온도를 고쳐 다시 잰다.

## 5. 한계

- 주행 스택을 내리고 잰다. 실제 주행 때는 AMCL · costmap · pode_fsm이 같은 CPU를 쓰므로 계획 시간이 이보다 길 수 있다. 3절은 controller 계산과 계획만 겹친다.
- 장면 상자는 지도에 칠한 정적 장애물이다. 실물의 라이다 장애물 층(global costmap obstacle_layer)과 keepout 필터는 이 측정에 없다.
- 쌍의 goal 방향은 관제 지도 지점의 yaw(없으면 출발 → 도착 방향)다. 실제 관제가 보내는 goal 방향과 다를 수 있고, Jazzy Lattice는 goal 방향을 맞춰 계획하므로 길이 · 시간이 그 방향에 따라 바뀐다.
