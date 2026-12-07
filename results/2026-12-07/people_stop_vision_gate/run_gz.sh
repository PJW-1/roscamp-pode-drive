#!/usr/bin/env bash
# 비전 종류 게이트 Gazebo nav_bench 판(기준 criteria.md). 칸: 끔(p_long b_long) → 사람(p_long p_stand) → 상자(b_long), 각 5판.
# 주 세션이 기준을 확정 · 커밋한 뒤 돌린다. 이 스크립트는 Gazebo를 띄우므로 지시 없이 부르지 않는다.
# 사용: run_gz.sh <판 코드 커밋 8자리> [칸 이름 ...](기본 off person box)
# 대역 표시: bench_node --markers(BENCH_MARKERS=1)가 상자는 /sim/obstacle_markers CUBE, 원기둥은 /sim/person_markers
# CYLINDER로 낸다. 비전 대역은 장면(run_bench 한 번)마다 새로 띄우고 끝에 TERM으로 끈다(Gazebo마다 sim 시계가 0부터)
# 환경 변수: VG_STANDIN_CMD 비전 대역 명령(기본: ws_b3의 vision_stand_in, publish_detections:=true), VG_RAW 원자료 폴더
set -u
CODE=${1:?code commit}
WT=$(cd "$(dirname "$(readlink -f "$0")")/../../.." && pwd)
T=$WT/results/2026-12-07/people_stop_vision_gate
B=/home/ane/ros2camp/eve1207/ws_b3
RAW=${VG_RAW:-/home/ane/gz_runs/eve1207/b3}  # 다시 돌리는 판은 새 폴더(VG_RAW)에
CFG=$T/vision_gate_bench.yaml
DOMAIN=61
LOCK=/home/ane/ros2camp/academy_1207_pm/gz.lock
STANDIN=${VG_STANDIN_CMD:-$B/install/pode_avoidance/lib/pode_avoidance/vision_stand_in --ros-args -r __ns:=/pode1 -p use_sim_time:=true -p publish_detections:=true}
shift
CELLS=${*:-off person box}
done_rc() { echo "VG DONE rc=$1 $(date -Is)"; exit "$1"; }
echo "VG start $(date -Is)"
for cell in $CELLS; do [ ! -e "$RAW/$cell" ] || { echo "$RAW/$cell already exists"; done_rc 8; }; done
CODEPATHS="pode pc sim interfaces tools/nav_bench"
# shellcheck disable=SC2086
changed="$(git -C "$WT" diff --name-only "$CODE" HEAD -- $CODEPATHS)$(git -C "$WT" status --porcelain -- $CODEPATHS)"
[ -z "$changed" ] || { echo "code changed after $CODE:"; echo "$changed"; done_rc 8; }
echo "worktree HEAD $(git -C "$WT" rev-parse --short=8 HEAD), code $CODE"
set +u
. /opt/ros/jazzy/setup.bash
for f in $HOME/ros2_deps_ws/install/setup.bash $HOME/pinky_deps_ws/install/setup.bash; do [ -f "$f" ] && . "$f"; done
. "$B/install/setup.bash"
. /home/ane/ros2camp/eve1207/simenv.sh $DOMAIN || done_rc 2
set -u
mkdir -p "$RAW"
echo "== 단위 · 연결 시험"
for t in test_vision_gate test_people_rule test_people_stop test_people_wait_capped; do
  "$B/build/pode_people_stop/$t" > "$RAW/unit_$t.out" 2>&1 || { tail -3 "$RAW/unit_$t.out"; echo "$t failed"; done_rc 9; }
  tail -1 "$RAW/unit_$t.out"
done
(cd "$T" && python3 -m pytest -q -p no:cacheprovider test_wiring.py) > "$RAW/unit_wiring.out" 2>&1 \
  || { tail -5 "$RAW/unit_wiring.out"; echo "test_wiring failed"; done_rc 9; }
tail -1 "$RAW/unit_wiring.out"
echo "== precheck"
/home/ane/ros2camp/eve1207/precheck.sh $DOMAIN || { echo "precheck failed"; done_rc 9; }
cd "$WT" || done_rc 1
export BENCH_CONFIG=$CFG BENCH_CONTROLLERS=FollowPathGoal BENCH_DOMAIN=$DOMAIN BENCH_LOCK= \
  BENCH_PEOPLE_DIAG=1 BENCH_MARKERS=1 BENCH_REPEATS=5
ON="people_stop:=true people_stop_hold:=true people_stop_diag:=true people_stop_ahead:=true people_stop_wait_cap_s:=10"
standin=""
trap '[ -n "$standin" ] && kill -TERM $standin 2>/dev/null' EXIT
run_scene() {  # 칸, overrides(빈 값 = 없음), 장면. 장면마다 Gazebo 하나와 비전 대역 하나
  local name=$1 ovr=$2 scene=$3 rc
  mkdir -p "$RAW/$name"
  echo "== $name/$scene start $(date -Is) overrides=${ovr:-none}"
  exec 9>"$LOCK" && flock 9 || { echo "lock failed $LOCK"; return 6; }  #대역도 잠금 안에서만 띄운다(남의 판에 간섭 금지)
  # 장면마다 실물 로봇 토픽이 보이면 멈춘다
  /home/ane/ros2camp/eve1207/precheck.sh $DOMAIN > "$RAW/$name/precheck_$scene.txt" 2>&1 \
    || { echo "precheck failed before $name/$scene"; exec 9>&-; done_rc 9; }
  # shellcheck disable=SC2086
  $STANDIN > "$RAW/$name/standin_$scene.out" 2>&1 &
  standin=$!
  BENCH_LAUNCH_ARGS="$ON" BENCH_OVERRIDES="$ovr" bash tools/nav_bench/run_bench.sh "$RAW/$name" "$scene"
  rc=$?
  # 대역이 장면 도중 죽었으면 실패
  kill -0 "$standin" 2>/dev/null || { echo "stand-in died during $name/$scene"; rc=7; }
  kill -TERM "$standin" 2>/dev/null; wait "$standin" 2>/dev/null; standin=""
  exec 9>&-
  echo "== $name/$scene end $(date -Is) rc=$rc"
  return $rc
}
rc=0
for cell in $CELLS; do
  case $cell in
    off) run_scene off "" p_long || rc=1; run_scene off "" b_long || rc=1 ;;
    person) run_scene person "$T/gate_on_overrides.yaml" p_long || rc=1
            run_scene person "$T/gate_on_overrides.yaml" p_stand || rc=1 ;;
    box) run_scene box "$T/gate_on_overrides.yaml" b_long || rc=1 ;;
    *) echo "unknown cell $cell"; done_rc 8 ;;
  esac
done
# 켬 칸은 플러그인이 게이트를 켰다는 줄이 있어야 한다(끔 칸은 없어야 한다)
for name in $CELLS; do
  n=$(cat "$RAW/$name"/*/launch_*.out 2>/dev/null | grep -c "vision kind gate on")
  echo "gate-on lines in $name: $n"
  if [ "$name" = off ]; then [ "$n" = 0 ] || rc=1; else [ "$n" -gt 0 ] || rc=1; fi
done
# 판정은 세 칸이 다 있을 때만
for cell in off person box; do [ -d "$RAW/$cell" ] || { echo "no $RAW/$cell yet, judge later"; done_rc $rc; }; done
python3 "$T/judge.py" --config "$CFG" --root "$RAW" --cap 10 > "$RAW/judge.txt" 2>&1
jrc=$?; echo "judge rc=$jrc"; [ $jrc = 0 ] || rc=1
tail -9 "$RAW/judge.txt"
grep -q "^== 종합: 합격" "$RAW/judge.txt" || rc=1
done_rc $rc
