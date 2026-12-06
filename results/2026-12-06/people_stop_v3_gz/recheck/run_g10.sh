#!/usr/bin/env bash
# G10 TT-73 3차 고침 Gazebo 판(기준 docs/people_stop_v3_criteria_2026-12-06.md, 288a0760): 빌드 -> 켬 70 -> 끔 40 -> 상한 5 -> 지표.
# 주 세션이 GO 파일(판 코드 SHA 한 줄, 기준이 정한 1d9c8dbc)을 만들면 시작한다. 무거운 실행 잠금은 이 사슬이 내내 쥔다
# (run_bench.sh는 BENCH_LOCK= 로 잠금 끔). 어느 칸이든 실패하면 그 자리에서 멈춘다(끝 줄 G10 DONE rc=<0이 아님>).
D=/mnt/c/Users/pjw/AppData/Local/Temp/claude/95f025f67f393570/ed85ca25-6e98-4e0c-9dea-520ff81b1351/scratchpad/w6/g10
WT=/mnt/c/Users/pjw/ros2camp/wt/w6-people3
B=$HOME/gg_build/w6-people3
# WSL git은 Windows worktree(.git 파일의 C:/ 경로)를 읽지 못한다: Windows git을 interop로 부른다(12-06 확인)
GIT="/mnt/c/Program Files/Git/cmd/git.exe"
WTW=C:/Users/pjw/ros2camp/wt/w6-people3
done_rc() { echo "G10 DONE rc=$1 $(date -Is)"; exit "$1"; }
echo "G10 wait $(date -Is)"
until [ -s "$D/GO" ]; do sleep 30; done
CODE=$(head -1 "$D/GO" | tr -d '\r\n ')
# 12-07: 차례 사슬이 잠금을 내내 쥘 때는 G10_LOCK= 로 이 잠금을 끈다
LOCKD=${G10_LOCK-/mnt/c/Users/pjw/ros2camp/.heavy_run.lock}
if [ -n "$LOCKD" ]; then
  until mkdir "$LOCKD" 2>/dev/null; do echo "lock held by $(cat "$LOCKD/owner" 2>/dev/null), waiting $(date +%T)"; sleep 60; done
  echo "g10 chain $$ $(date -Is)" > "$LOCKD/owner"
  trap 'rm -rf "$LOCKD"' EXIT
fi
HEAD=$("$GIT" -C "$WTW" rev-parse --short=8 HEAD) || { echo "git failed"; done_rc 8; }
[ -n "$HEAD" ] || { echo "git gave no HEAD"; done_rc 8; }
echo "G10 start $(date -Is) GO $CODE worktree HEAD $HEAD"
# 판 코드는 기준 문서가 정한 1d9c8dbc. 그 뒤 커밋과 커밋하지 않은 변경은 빌드 · 판에 쓰는 곳을 건드리지 않아야 한다
[ "$CODE" = 1d9c8dbc ] || { echo "GO $CODE is not the criteria code 1d9c8dbc"; done_rc 8; }
CODEPATHS="pode pc sim interfaces tools/nav_bench"
# 12-07: run_bench.sh는 메모리 안전장치 고리(GZ_GUARD가 있을 때만 동작)만 더해졌어야 한다. 그 밖의 바뀐 줄이 있으면 멈춘다
# shellcheck disable=SC2086
d1=$("$GIT" -C "$WTW" diff --name-only "$CODE" HEAD -- $CODEPATHS ':(exclude)tools/nav_bench/run_bench.sh') || { echo "git diff failed"; done_rc 8; }
hk=$("$GIT" -C "$WTW" diff "$CODE" HEAD -- tools/nav_bench/run_bench.sh) || { echo "git diff failed"; done_rc 8; }
hk_bad=$(printf '%s\n' "$hk" | grep -E '^[-+]' | grep -vE '^(\+\+\+|---) ' \
         | grep -vE '^\+.*(GZ_GUARD|gz_guard|gz_hook_(pre|post)|12-07 메모리 안전장치)' || true)
[ -z "$hk_bad" ] || { echo "run_bench.sh changed beyond the guard hook:"; echo "$hk_bad"; done_rc 8; }
# shellcheck disable=SC2086
d2=$("$GIT" -C "$WTW" status --porcelain -- $CODEPATHS) || { echo "git status failed"; done_rc 8; }
changed="$d1$d2"
[ -z "$changed" ] || { echo "code changed after $CODE:"; echo "$changed"; done_rc 8; }
for d in people_v3_on people_v3_off people_v3_cap; do
  [ ! -e "$HOME/gz_runs/$d" ] || { echo "$HOME/gz_runs/$d already exists: move it away first"; done_rc 8; }
done
source /opt/ros/jazzy/setup.bash
for f in $HOME/ros2_deps_ws/install/setup.bash $HOME/pinky_deps_ws/install/setup.bash; do [ -f "$f" ] && source "$f"; done
echo "build start $(date +%T)"
MAKEFLAGS=-j4 colcon build --base-paths "$WT" --build-base "$B/build" --install-base "$B/install" \
  --packages-up-to fleet_gz_sim pode_people_stop pode_fsm --packages-skip pode_rl_controller pode_compute_bench \
  --packages-skip-regex 'learning.*' > "$D/build.log" 2>&1
brc=$?; tail -4 "$D/build.log"; echo "build end $(date +%T) rc=$brc"
[ $brc = 0 ] || done_rc 7
source /mnt/c/Users/pjw/AppData/Local/Temp/claude/95f025f67f393570/ed85ca25-6e98-4e0c-9dea-520ff81b1351/scratchpad/env.sh
set +u; source "$B/install/setup.bash"
for t in test_people_rule test_people_stop; do "$B/build/pode_people_stop/$t" 2>&1 | tail -2; done
cd "$WT" || done_rc 1
export BENCH_CONFIG=tools/nav_bench/people_stop.yaml BENCH_CONTROLLERS=FollowPathGoal BENCH_DOMAIN=94 BENCH_LOCK=
ON="people_stop:=true people_stop_hold:=true people_stop_diag:=true people_stop_ahead:=true"
cell() {  # 이름 출력폴더 반복 진단 인자 장면...
  local name=$1 out=$2 rep=$3 diag=$4 args=$5; shift 5
  echo "== $name start $(date -Is)"
  BENCH_LAUNCH_ARGS="$args" BENCH_PEOPLE_DIAG="$diag" BENCH_REPEATS="$rep" tools/nav_bench/run_bench.sh "$out" "$@"
  local rc=$?; echo "== $name end $(date -Is) rc=$rc"
  # 1 = 어느 장면의 bench_node 실패 또는 Nav2가 뜨지 않음: 다음 칸은 돌고 판 수 검사(g10_judge.py)가 판정 못 함으로 센다.
  # 그 밖(3 잠금 없음, 4 메모리 부족, 130 INT 등)은 그 자리에서 멈춘다. 출력 폴더는 비어 있던 것만 쓰므로 옛 기록과 섞이지 않는다
  case $rc in 0) ;; 1) cell_rc=1 ;; *) done_rc "$rc" ;; esac
}
cell_rc=0
cell on "$HOME/gz_runs/people_v3_on" 10 1 "$ON people_stop_wait_cap_s:=45" p_none p_pass p_stand p_long p_loop p_box p_corridor
cell off "$HOME/gz_runs/people_v3_off" 10 "" "" p_none p_pass p_stand p_box
cell cap "$HOME/gz_runs/people_v3_cap" 5 1 "$ON people_stop_wait_cap_s:=10" p_long
for d in people_v3_on people_v3_off people_v3_cap; do
  python3 tools/nav_bench/people_report.py --config tools/nav_bench/people_stop.yaml \
    --legs "$HOME/gz_runs/$d/legs" --out "$HOME/gz_runs/$d/people.csv" > "$HOME/gz_runs/$d/people_report.txt" 2>&1
  prc=$?; echo "people_report $d rc=$prc"; [ $prc = 0 ] || cell_rc=1
done
done_rc $cell_rc
