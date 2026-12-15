#!/usr/bin/env bash
# 지그재그(슬라럼) Gazebo 판: A3g(시연 MPPI) + 통로 먼저(aisle_first) 켬, 장면 z_slalom × 5판. 기준 ../README.md
#   bash run.sh check   # 설치본 확인(Gazebo 없음)
#   bash run.sh run     # 무거운 잠금 아래서 판 → report.py → judge.py
#   bash run.sh report  # report.py · judge.py만 다시
# 환경 변수(괄호는 기본):
#   ZZ_INSTALL(~/ros2camp/build_zigzag/install)  ZZ_ROOT(~/gz_runs/zigzag_1215)
#   ZZ_REPEATS(5)  ZZ_WITH_RPP(0: A3g만. 1이면 RPP도 같은 판 수로 돈다, 참고용 · 판정 밖)
set -u
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
REPO=$(cd "$HERE/../../../.." && pwd)
ZZ_INSTALL=${ZZ_INSTALL:-$HOME/ros2camp/build_zigzag/install}
ZZ_ROOT=${ZZ_ROOT:-$HOME/gz_runs/zigzag_1215}
ZZ_REPEATS=${ZZ_REPEATS:-5}
ZZ_WITH_RPP=${ZZ_WITH_RPP:-0}
A3G=FollowPathMPPI_G_settle_A3_e_f_g
RPP=FollowPathGoal
CFG=$HERE/../zigzag.yaml
LOCK=$HOME/ros2camp/.heavy_run.lock
OUT=$ZZ_ROOT/aisle_on
ZZ_SETUP=$ZZ_INSTALL/local_setup.bash
env_on() { set +u; source "$ZZ_SETUP"; set -u; export ROS_DOMAIN_ID=61; }

controllers() { if [ "$ZZ_WITH_RPP" = 1 ]; then echo "$A3G $RPP"; else echo "$A3G"; fi; }

bench() {
  # 무거운 잠금은 밖의 flock이 쥔다. run_bench.sh 자체 잠금은 끈다. 시뮬 실시간(RTF 1)으로 돈다(MPPI 계산이 주행에 걸림)
  BENCH_LOCK= BENCH_DOMAIN=61 BENCH_REPEATS=$ZZ_REPEATS BENCH_CONFIG=$CFG BENCH_CONTROLLERS="$(controllers)" \
    BENCH_LAUNCH_ARGS="aisle_first:=true goal_controller:=$A3G mppi_auto:=false" \
    bash "$REPO/tools/nav_bench/run_bench.sh" "$OUT" z_slalom
}

case "${1:-}" in
  check)
    [ -f "$ZZ_SETUP" ] || { echo "no $ZZ_SETUP (build first, see ../README.md 2절)"; exit 1; }
    case "$ZZ_WITH_RPP" in 0|1) ;; *) echo "ZZ_WITH_RPP must be 0 or 1"; exit 1 ;; esac
    case "$ZZ_REPEATS" in ''|*[!0-9]*) echo "ZZ_REPEATS must be a number"; exit 1 ;; esac
    env_on
    for p in pode_aisle_first pode_nav_config fleet_gz_sim pode_delay_comp pode_timing_shim pode_plan_keep; do
      prefix=$(ros2 pkg prefix "$p") || exit 1
      case $prefix in "$ZZ_INSTALL"*) ;; *) echo "$p from $prefix, not $ZZ_INSTALL"; exit 1 ;; esac
    done
    # 설치본 launch가 이 트리 파일인지(심볼릭 링크 설치)
    for pair in pode_nav_config:pode/pode_nav_config/launch/nav2.launch.py \
                fleet_gz_sim:sim/fleet_gz_sim/launch/one_pode.launch.py; do
      got=$(readlink -f "$ZZ_INSTALL/${pair%%:*}/share/${pair%%:*}/launch/$(basename "${pair#*:}")")
      [ "$got" = "$REPO/${pair#*:}" ] || { echo "installed ${pair%%:*} launch is $got, not this tree"; exit 1; }
    done
    grep -q "^    $A3G:" "$ZZ_INSTALL/pode_nav_config/share/pode_nav_config/params/nav_ctl_blocks.yaml" || { echo "no $A3G block"; exit 1; }
    [ -z "${LIBGL_ALWAYS_SOFTWARE:-}" ] || { echo "LIBGL_ALWAYS_SOFTWARE is set (GPU render wanted)"; exit 1; }
    python3 - "$CFG" <<'EOF' || exit 1
import sys, yaml
cfg = yaml.safe_load(open(sys.argv[1]))
names = cfg["scenarios"]["z_slalom"]
assert set(names) <= set(cfg["movers"]), "scenario names a mover that is not defined"
for n in names:
    m = cfg["movers"][n]
    h = m["size"][2] if m["shape"] == "box" else m["size"][1]
    assert h >= 0.20, f"{n} lower than 0.20 m (lidar at about 0.125 m)"
print("config ok:", ", ".join(names))
EOF
    echo "check ok: $ZZ_INSTALL, commit $(git -C "$REPO" rev-parse --short HEAD), controllers $(controllers), repeats $ZZ_REPEATS"
    ;;
  run)
    bash "$0" check || exit 1
    mkdir -p "$ZZ_ROOT"
    echo "zigzag_gz commit $(git -C "$REPO" rev-parse --short HEAD) controllers '$(controllers)' repeats $ZZ_REPEATS $(date -Is)" >> "$ZZ_ROOT/commits.txt"
    env_on
    export -f bench controllers; export REPO OUT A3G RPP CFG ZZ_REPEATS ZZ_WITH_RPP
    flock "$LOCK" bash -c 'bench'; rc=$?
    echo "bench rc $rc $(date -Is)" >> "$ZZ_ROOT/commits.txt"
    bash "$0" report
    exit $rc
    ;;
  report)
    env_on
    python3 "$REPO/tools/nav_bench/report.py" --config "$CFG" --legs "$OUT/legs" \
      --out "$OUT/report" > "$OUT/report.out" 2>&1 || echo "report failed, see $OUT/report.out"
    python3 "$HERE/judge.py" "$ZZ_ROOT"
    ;;
  *) sed -n '2,8p' "$0"; exit 2 ;;
esac
