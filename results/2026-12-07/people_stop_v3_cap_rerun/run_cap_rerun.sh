#!/usr/bin/env bash
# G10 상한 칸 재판정(학원 PC 네이티브). results/2026-12-06/people_stop_v3_gz/recheck/run_g10.sh의 상한 칸만 옮긴 것:
# 판 명령 · 인자 · 판정 도구 · 기준은 그대로, 경로 · git · 잠금 · 도메인 · 렌더링 기록만 이 PC에 맞췄다(PLAN.md 3절).
# 사용: run_cap_rerun.sh <판 코드 커밋 8자리> <판 이름(cap1, cap2 ...)>
set -u
CODE=$1; NAME=$2
WT=/home/ane/ros2camp/podedrive_ws/src/roscamp-pode-drive/.claude/worktrees/agent-a2eaef11810c58c83
B=/home/ane/ros2camp/academy_1207_pm/ws_g10
RAW=/home/ane/gz_runs/a1207pm/G10
OUT=$RAW/people_v3_$NAME
T=$WT/results/2026-12-07/people_stop_v3_cap_rerun
H=$WT/results/2026-12-05/people_stop_gz/recheck/tt73_handcheck.py
CFG=$WT/tools/nav_bench/people_stop.yaml
DOMAIN=71
done_rc() { echo "G10 CAP DONE rc=$1 $(date -Is)"; exit "$1"; }
echo "G10 cap $NAME start $(date -Is)"
[ ! -e "$OUT" ] || { echo "$OUT already exists"; done_rc 8; }
HEAD=$(git -C "$WT" rev-parse --short=8 HEAD) || done_rc 8
# 판 코드는 PLAN.md가 정한 커밋. 그 뒤 커밋과 커밋하지 않은 변경은 빌드 · 판에 쓰는 곳을 건드리지 않아야 한다
CODEPATHS="pode pc sim interfaces tools/nav_bench"
# shellcheck disable=SC2086
changed="$(git -C "$WT" diff --name-only "$CODE" HEAD -- $CODEPATHS)$(git -C "$WT" status --porcelain -- $CODEPATHS)"
[ -z "$changed" ] || { echo "code changed after $CODE:"; echo "$changed"; done_rc 8; }
echo "worktree HEAD $HEAD, code $CODE"
set +u
. /opt/ros/jazzy/setup.bash
for f in $HOME/ros2_deps_ws/install/setup.bash $HOME/pinky_deps_ws/install/setup.bash; do [ -f "$f" ] && . "$f"; done
. "$B/install/setup.bash"
. /home/ane/ros2camp/academy_1207_pm/simenv.sh $DOMAIN || done_rc 2
set -u
echo "== 렌더링"
nvidia-smi --query-gpu=name,driver_version --format=csv
env | grep -E '^(LIBGL|GALLIUM|MESA|__GLX|__NV|DISPLAY|WAYLAND|QT_QPA|OGRE|GZ_|IGN_|ROS_DOMAIN|ROS_AUTO|ROS_LOCAL)' | sort
echo "LIBGL_ALWAYS_SOFTWARE=${LIBGL_ALWAYS_SOFTWARE-<unset>} GALLIUM_DRIVER=${GALLIUM_DRIVER-<unset>}"
echo "== 단위 시험"
for t in test_people_rule test_people_stop test_people_wait_capped; do "$B/build/pode_people_stop/$t" 2>&1 | tail -2; done
echo "== precheck"
/home/ane/ros2camp/academy_1207_pm/precheck.sh $DOMAIN || { echo "precheck failed"; done_rc 9; }
echo "== free -m"; free -m
cd "$WT" || done_rc 1
export BENCH_CONFIG=tools/nav_bench/people_stop.yaml BENCH_CONTROLLERS=FollowPathGoal BENCH_DOMAIN=$DOMAIN BENCH_LOCK=
ON="people_stop:=true people_stop_hold:=true people_stop_diag:=true people_stop_ahead:=true"
mkdir -p "$OUT"
# 실시간 비: 판 내내 /clock(sim)과 벽시계를 1 s마다 적는다
python3 "$T/rtf_probe.py" "$OUT/rtf.tsv" > "$OUT/rtf_probe.out" 2>&1 &
probe=$!
echo "== cap start $(date -Is)"
BENCH_LAUNCH_ARGS="$ON people_stop_wait_cap_s:=10" BENCH_PEOPLE_DIAG=1 BENCH_REPEATS=5 \
  bash tools/nav_bench/run_bench.sh "$OUT" p_long  # 저장소에서 실행 비트가 없다(100644): bash로 부른다
rc=$?; echo "== cap end $(date -Is) rc=$rc"
kill -TERM $probe 2>/dev/null; wait $probe 2>/dev/null
python3 "$T/rtf_probe.py" --summary "$OUT/rtf.tsv" "$OUT/legs"
python3 tools/nav_bench/people_report.py --config tools/nav_bench/people_stop.yaml \
  --legs "$OUT/legs" --out "$OUT/people.csv" > "$OUT/people_report.txt" 2>&1
echo "people_report rc=$?"
python3 "$H" "$OUT/legs" on > "$OUT/handcheck_cap.txt"; echo "handcheck rc=$?"
(cd tools/nav_bench && python3 "$WT/results/2026-12-06/people_stop_v3_gz/cap_check.py" --config "$CFG" \
  --legs "$OUT/legs" --cap 10) > "$OUT/cap_check.txt" 2>&1; echo "cap_check rc=$?"
tail -6 "$OUT/cap_check.txt"
done_rc $rc
