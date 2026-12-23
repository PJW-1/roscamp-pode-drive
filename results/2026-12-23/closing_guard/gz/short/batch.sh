#!/usr/bin/env bash
# 단계 3(README 2.3) 짧은 장면 묶음: 장면마다 Gazebo 하나(cg_once → cg_cross → cg_headon 차례), 그 안에서 bench_node가
# 끔 · 멈춤만 · 멈춤+비키기 세 controller를 번갈아 5판씩 돈다(실시간, 라이다 잡음 0.003). 끝에 judge.py가 판정을 찍는다.
# 사용(WSL): bash batch.sh <결과 폴더> [장면 ...]
# 환경 값
#   SRC           빌드 폴더(기본 ~/gg_build/closing_guard_1223/src, 감싸개 · closing_guard launch 인자가 든 병합 가지의 빌드)
#   CG_OVERRIDES  nav_overrides(기본 이 폴더 cg_arms.yaml). 감싸개가 없는 빌드로 도구 확인할 때는 cg_off_only.yaml
#   CG_CONTROLLERS  bench_node --controllers(비면 cg_scenarios.yaml의 세 칸). 도구 확인은 FollowPathMPPI_G_settle_A3_e_f_g
#   CG_REPEATS    장면마다 칸마다 판 수(비면 cg_scenarios.yaml의 5)
#   CG_DOMAIN     ROS_DOMAIN_ID(기본 63)
#   LOCK_WAIT_S   무거운 작업 잠금을 기다리는 상한 초(기본 86400)
# 무거운 작업 잠금 둘(~/ros2camp/.heavy_run.lock, .heavy_run.lock2, flock)을 묶음 내내 쥔다. 쥔 뒤에도 다른 Gazebo나
# ros2 launch가 보이면 시작하지 않는다(3으로 끝남). 메모리 확인은 run_bench.sh(장면 시작 때 가용 3072 MB 아래면 멈춤).
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
NB=$(cd "$HERE/../../../../../tools/nav_bench" && pwd)
OUT=${1:?usage: batch.sh <out dir> [scene ...]}; shift
SCENES=${*:-cg_once cg_cross cg_headon}
export SRC=${SRC:-$HOME/gg_build/closing_guard_1223/src}
[ ! -e "$OUT/legs" ] || [ -z "$(ls -A "$OUT/legs" 2>/dev/null)" ] || { echo "$OUT/legs already has legs"; exit 2; }
mkdir -p "$OUT" && OUT=$(cd "$OUT" && pwd)
exec 7>>"$HOME/ros2camp/.heavy_run.lock" 6>>"$HOME/ros2camp/.heavy_run.lock2"
echo "waiting for the heavy locks $(date +%T)"
flock -w "${LOCK_WAIT_S:-86400}" 7 && flock -w "${LOCK_WAIT_S:-86400}" 6 || { echo "no heavy lock, stop"; exit 3; }
echo "locks taken $(date +%T)"
if pgrep -f "gz sim|ros2 launch" > /dev/null; then echo "another Gazebo is running:"; pgrep -af "gz sim|ros2 launch" | cut -c1-160; exit 3; fi
source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh; source "$SRC/install/local_setup.bash" || exit 1
unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT FASTRTPS_DEFAULT_PROFILES_FILE RMW_IMPLEMENTATION
OVR=${CG_OVERRIDES:-$HERE/cg_arms.yaml}
echo "short batch scenes [$SCENES] src $SRC built $(cat "$SRC/install/.built_head" 2>/dev/null) script $(git -C "$HERE" rev-parse --short HEAD 2>/dev/null)" \
  "overrides $OVR controllers ${CG_CONTROLLERS:-config} start $(date -Is)" | tee -a "$OUT/meta.txt"
# run_bench.sh는 잠그지 않게(BENCH_LOCK 빈 값) 부른다: 위에서 flock으로 쥐었다. 셋째 줄 mppi_auto:=false는 쓰지 않는 FollowPathMPPI를 빼 CPU를 아낀다
BENCH_LOCK= BENCH_DOMAIN=${CG_DOMAIN:-63} BENCH_CONFIG=$HERE/cg_scenarios.yaml BENCH_OVERRIDES=$OVR \
  BENCH_LAUNCH_ARGS="mppi_auto:=false" BENCH_REPEATS=${CG_REPEATS:-} BENCH_CONTROLLERS=${CG_CONTROLLERS:-} \
  bash "$NB/run_bench.sh" "$OUT" $SCENES
rc=$?
echo "run_bench exit $rc $(date -Is)" | tee -a "$OUT/meta.txt"
python3 "$HERE/judge.py" "$OUT" --json "$OUT/verdict.json" > "$OUT/judge.txt" 2>&1
tail -n 30 "$OUT/judge.txt"
exit $rc
