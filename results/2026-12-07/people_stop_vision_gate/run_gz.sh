#!/usr/bin/env bash
# 비전 종류 게이트 Gazebo nav_bench 판(기준 criteria_draft.md). 칸: 끔(p_long b_long) → 사람(p_long p_stand) → 상자(b_long), 각 5판.
# 주 세션이 기준을 확정 · 커밋한 뒤 돌린다. 이 스크립트는 Gazebo를 띄우므로 지시 없이 부르지 않는다.
# 사용: run_gz.sh <판 코드 커밋 8자리>
# 환경 변수:
#   VG_MARKER_CMD  nav_bench 움직이는 대역의 자리를 /sim/obstacle_markers(상자) · /sim/person_markers(원기둥)로 내는 명령.
#                  nav_bench는 지금 이 마커를 내지 않아 비전 대역이 아무것도 못 본다(criteria_draft.md 5절). 비면 멈춘다
#   VG_STANDIN_CMD 비전 대역 명령(기본: pode_avoidance vision_stand_in, publish_detections:=true)
set -u
CODE=${1:?code commit}
WT=$(cd "$(dirname "$(readlink -f "$0")")/../../.." && pwd)
T=$WT/results/2026-12-07/people_stop_vision_gate
B=/home/ane/ros2camp/eve1207/ws_b3
RAW=/home/ane/gz_runs/eve1207/b3
CFG=$T/vision_gate_bench.yaml
DOMAIN=61
LOCK=/home/ane/ros2camp/academy_1207_pm/gz.lock
STANDIN=${VG_STANDIN_CMD:-ros2 run pode_avoidance vision_stand_in --ros-args -r __ns:=/pode1 -p use_sim_time:=true -p publish_detections:=true}
done_rc() { echo "VG DONE rc=$1 $(date -Is)"; exit "$1"; }
echo "VG start $(date -Is)"
[ -n "${VG_MARKER_CMD:-}" ] || { echo "VG_MARKER_CMD is empty: the stand-in would see no mover"; done_rc 8; }
[ ! -e "$RAW" ] || { echo "$RAW already exists"; done_rc 8; }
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
echo "== 단위 시험"
for t in test_vision_gate test_people_rule test_people_stop test_people_wait_capped; do
  "$B/build/pode_people_stop/$t" > "/tmp/vg_$t.out" 2>&1 || { tail -3 "/tmp/vg_$t.out"; echo "$t failed"; done_rc 9; }
  tail -1 "/tmp/vg_$t.out"
done
echo "== precheck"
/home/ane/ros2camp/eve1207/precheck.sh $DOMAIN || { echo "precheck failed"; done_rc 9; }
cd "$WT" || done_rc 1
export BENCH_CONFIG=$CFG BENCH_CONTROLLERS=FollowPathGoal BENCH_DOMAIN=$DOMAIN BENCH_LOCK= \
  BENCH_PEOPLE_DIAG=1 BENCH_REPEATS=5
ON="people_stop:=true people_stop_hold:=true people_stop_diag:=true people_stop_ahead:=true people_stop_wait_cap_s:=10"
mkdir -p "$RAW"
# 마커 · 비전 대역은 칸 내내 띄운다(같은 도메인). 끝나면 TERM
$VG_MARKER_CMD > "$RAW/markers.out" 2>&1 &
marker=$!
$STANDIN > "$RAW/standin.out" 2>&1 &
standin=$!
trap 'kill -TERM $marker $standin 2>/dev/null' EXIT
run_cell() {  # 이름, overrides(빈 값 = 없음), 장면들
  local name=$1 ovr=$2; shift 2
  echo "== $name start $(date -Is) overrides=${ovr:-none} scenes $*"
  BENCH_LAUNCH_ARGS="$ON" BENCH_OVERRIDES="$ovr" \
    flock "$LOCK" bash tools/nav_bench/run_bench.sh "$RAW/$name" "$@"
  local rc=$?
  echo "== $name end $(date -Is) rc=$rc"
  return $rc
}
rc=0
run_cell off "" p_long b_long || rc=1
run_cell person "$T/gate_on_overrides.yaml" p_long p_stand || rc=1
run_cell box "$T/gate_on_overrides.yaml" b_long || rc=1
# 켬 칸은 플러그인이 게이트를 켰다는 줄이 있어야 한다(끔 칸은 없어야 한다)
for name in off person box; do
  n=$(cat "$RAW/$name"/*/launch_*.out 2>/dev/null | grep -c "vision kind gate on")
  echo "gate-on lines in $name: $n"
  if [ "$name" = off ]; then [ "$n" = 0 ] || rc=1; else [ "$n" -gt 0 ] || rc=1; fi
done
python3 "$T/judge.py" --config "$CFG" --root "$RAW" --cap 10 > "$RAW/judge.txt" 2>&1
jrc=$?; echo "judge rc=$jrc"; [ $jrc = 0 ] || rc=1
tail -9 "$RAW/judge.txt"
grep -q "^== 종합: 합격" "$RAW/judge.txt" || rc=1
done_rc $rc
