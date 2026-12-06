#!/usr/bin/env bash
# chain_1207.sh: 12-07 Gazebo 차례 사슬. 백그라운드 작업 하나로 일을 차례로 돈다(Gazebo는 한 번에 하나).
# 사용자 결정(12-07 계획 세션) 순서: G9 -> G12 -> G11 -> G10 -> G9b 1단계 -> (G10 합격 시 G8) -> G13 -> G15 -> G14(a, b) -> V6.
# - 무거운 실행 잠금을 사슬이 내내 쥐고, 판 스크립트마다 잠금을 끈다(RUN_BOARDS_LOCK= · GZQ_LOCK= · G10_LOCK= · RUN_YIELD_LOCK=).
# - 판마다 메모리 안전장치(gz_guard.sh): GZ_CHAIN(사슬 표지, 모든 자식이 물려받음) · GZ_GUARD · GZ_GUARD_DIR을 넘긴다.
#   판 앞: 여유 메모리(WSL 12000 MB · Windows 10000 MB) 확인, 모자라면 캐시 비우고 60 s씩 10번, 계속 모자라면 STOP.
#   판 뒤: 이 사슬 표지를 가진 판 프로세스(gz · ros2 · nav2 등)를 모두 정리. 판 중: 감시자가 Windows 4500 MB · WSL 1500 MB 밑이면 그 판을 멈춤.
# - 일마다 "JOB <이름> START/END rc=<n>" 줄. 멈춤: $SEQ/stop_all(다음 일 앞에서), $GZ_GUARD_DIR/STOP(안전장치가 씀).
# - 사슬이 어떻게 끝나든(EXIT · INT · TERM · HUP) 사슬 표지를 가진 프로세스를 모두 끄고 잠금을 푼다.
# 사용: chain_1207.sh [일...]  (없으면 전체 차례)
SP=/mnt/c/Users/pjw/AppData/Local/Temp/claude/95f025f67f393570/ed85ca25-6e98-4e0c-9dea-520ff81b1351/scratchpad
SEQ=$SP/w6/seq
WTS=/mnt/c/Users/pjw/ros2camp/wt
GIT="/mnt/c/Program Files/Git/cmd/git.exe"
GUARD_SRC=$WTS/w5-report/results/2026-12-07/gz_guard/gz_guard.sh
export GZ_CHAIN=chain1207_$$ GZ_GUARD_DIR=$SEQ/guard1207
mkdir -p "$GZ_GUARD_DIR" || exit 1
# 판 도중 저장소의 gz_guard.sh가 바뀌어도 이 사슬은 시작 때 사본을 쓴다(사본의 sha256을 적음)
export GZ_GUARD=$GZ_GUARD_DIR/gz_guard_run.sh
cp "$GUARD_SRC" "$GZ_GUARD" || exit 1
# shellcheck disable=SC1090
. "$GZ_GUARD" || exit 1
echo "CHAIN start $(date -Is) pid $$ GZ_CHAIN=$GZ_CHAIN guard sha256 $(sha256sum "$GZ_GUARD" | cut -c1-16)"

LOCKD=/mnt/c/Users/pjw/ros2camp/.heavy_run.lock
until mkdir "$LOCKD" 2>/dev/null; do echo "lock held by $(cat "$LOCKD/owner" 2>/dev/null), waiting $(date +%T)"; sleep 60; done
echo "chain_1207 $$ $(date -Is)" > "$LOCKD/owner"
on_exit() {
  local rc=$?
  trap - EXIT INT TERM HUP
  gz_clear all > /dev/null 2>&1 || echo "CHAIN exit: some chain processes survive KILL: $(gz_chain_procs all | tr '\n' ' ')"
  rm -rf "$LOCKD"
  echo "CHAIN EXIT rc=$rc $(date -Is)"
}
trap on_exit EXIT
trap 'echo "CHAIN signal $(date -Is)"; exit 130' INT TERM HUP

# 판 스크립트 하나가 기준 커밋 뒤로 안전장치 고리 줄만 더했는지 본다($1 worktree Windows 경로, $2 기준 커밋, $3 파일)
hookonly() {
  local hk bad
  hk=$("$GIT" -C "$1" diff "$2" HEAD -- "$3") || return 1
  bad=$(printf '%s\n' "$hk" | grep -E '^[-+]' | grep -vE '^(\+\+\+|---) ' \
        | grep -vE '^\+.*(GZ_GUARD|gz_guard|gz_hook_(pre|post)|12-07 메모리 안전장치)' || true)
  [ -z "$bad" ] || { echo "$3 changed beyond the guard hook since $2:"; echo "$bad"; return 1; }
}

G9W=$WTS/w6-tt75fix
G9WW=C:/Users/pjw/ros2camp/wt/w6-tt75fix
G9D=$G9W/results/2026-12-06/cleaner_static_v3_gz/scripts
g9_check() {  # 판 코드 63398382, 판 도구와 기준 4c239c78(판 전 기준 커밋). 그 뒤는 run_boards.sh 안전장치 고리만
  local head d1 d2 d3
  head=$("$GIT" -C "$G9WW" rev-parse --short=8 HEAD) || return 8
  d1=$("$GIT" -C "$G9WW" diff --name-only 63398382 HEAD -- pode pc sim interfaces) || return 8
  d2=$("$GIT" -C "$G9WW" diff --name-only 4c239c78 HEAD -- results/2026-12-06/cleaner_static_v3_gz/scripts \
       docs/cleaner_static_v3_gz_criteria_2026-12-06.md ':(exclude)results/2026-12-06/cleaner_static_v3_gz/scripts/run_boards.sh') || return 8
  hookonly "$G9WW" 4c239c78 results/2026-12-06/cleaner_static_v3_gz/scripts/run_boards.sh || return 8
  d3=$("$GIT" -C "$G9WW" status --porcelain -- pode pc sim interfaces results/2026-12-06/cleaner_static_v3_gz/scripts) || return 8
  [ -z "$d1$d2$d3" ] || { echo "code or tools changed:"; echo "$d1$d2$d3"; return 8; }
  echo "G9 worktree HEAD $head: code check ok"
}
job_g9() {
  g9_check || return $?
  bash "$G9D/build_v3.sh" || { echo "G9 build failed"; return 7; }
  RUN_BOARDS_LOCK= bash "$G9D/run_boards.sh" all
}
job_v6() {  # G9 여유 판(scenes.SPARE). 빌드는 G9 때 것
  g9_check || return $?
  RUN_BOARDS_LOCK= bash "$G9D/run_boards.sh" spare
}

GZQ=$SP/w6/gzq/gz_queue.sh
job_g12() { GZQ_LOCK= bash "$GZQ" g12; }
job_g11() { GZQ_LOCK= bash "$GZQ" g11; }
job_g13() { GZQ_LOCK= bash "$GZQ" g13; }
job_g15() { GZQ_LOCK= bash "$GZQ" g15; }
job_g14() { GZQ_LOCK= bash "$GZQ" g14a g14b; }

job_g10() {  # GO 파일(판 코드 1d9c8dbc)은 주 세션이 사슬 시작 전에 만들어 둔다
  G10_LOCK= bash "$SP/w6/g10/run_g10.sh"
}

job_g9b1() {  # 판 코드 SHA는 $SEQ/g9b1.code(주 세션이 merge · 판 전 기준을 확인한 뒤 씀). 없으면 60분까지 기다린다
  local WT=$WTS/w7-yield1s WTW=C:/Users/pjw/ros2camp/wt/w7-yield1s code head d1 d2 t item scene cell k rc
  local S=$WTS/w7-yield1s/results/2026-12-06/cleaner_yield_gz/scripts B=$HOME/gg_build/w7-yield1s
  for t in $(seq 1 120); do [ -s "$SEQ/g9b1.code" ] && break; [ "$t" = 1 ] && echo "G9b1 waits for $SEQ/g9b1.code"; sleep 30; done
  [ -s "$SEQ/g9b1.code" ] || { echo "G9b1: no g9b1.code after 60 min: skipped"; return 9; }
  code=$(head -1 "$SEQ/g9b1.code" | tr -d '\r\n ')
  head=$("$GIT" -C "$WTW" rev-parse --short=8 HEAD) || return 8
  d1=$("$GIT" -C "$WTW" diff --name-only "$code" HEAD -- pode pc sim interfaces results/2026-12-06/cleaner_yield_gz/scripts \
       results/2026-12-06/cleaner_yield_gz/CRITERIA.md) || return 8
  d2=$("$GIT" -C "$WTW" status --porcelain -- pode pc sim interfaces results/2026-12-06/cleaner_yield_gz/scripts) || return 8
  [ -z "$d1$d2" ] || { echo "G9b1 code or tools changed after $code:"; echo "$d1$d2"; return 8; }
  echo "G9b1 code $code worktree HEAD $head: code check ok"
  ( source /opt/ros/jazzy/setup.bash
    for f in "$HOME/ros2_deps_ws/install/setup.bash" "$HOME/pinky_deps_ws/install/setup.bash"; do [ -f "$f" ] && source "$f"; done
    mkdir -p "$B" && cd "$B" || exit 1
    echo "G9b1 build start $(date +%T)"
    MAKEFLAGS=-j4 colcon build --base-paths "$WT" --build-base "$B/build" --install-base "$B/install" \
      --packages-up-to fleet_gz_sim pode_follow_wall pode_fsm --packages-skip pode_rl_controller pode_compute_bench \
      --packages-skip-regex 'learning.*' > "$B/build.log" 2>&1 || { tail -20 "$B/build.log"; exit 7; }
    echo "G9b1 build end $(date +%T)" ) || { echo "G9b1 build failed"; return 7; }
  export BUILD_DIR=$B DOMAIN=85 CODE_SHA=$code RUN_YIELD_LOCK= RUNS_DIR=$HOME/gz_runs/cleaner_yield_gz_s1
  # 0단계와 같은 판 수 · ABBA 순서(CRITERIA 3.5): fleet8 칸마다 5판, p3park 칸마다 3판
  for item in fleet8:baseline:1 fleet8:stage1:1 fleet8:stage1:2 fleet8:baseline:2 fleet8:baseline:3 fleet8:stage1:3 \
              fleet8:stage1:4 fleet8:baseline:4 fleet8:baseline:5 fleet8:stage1:5 p3park:baseline:1 p3park:stage1:1 \
              p3park:stage1:2 p3park:baseline:2 p3park:baseline:3 p3park:stage1:3; do
    [ -e "$GZ_GUARD_DIR/STOP" ] && { echo "G9b1: guard STOP, stop before $item"; return 75; }
    IFS=: read -r scene cell k <<< "$item"
    if [ -d "$RUNS_DIR/${scene}_${cell}_$k" ]; then echo "G9b1 skip $item (folder exists)"; continue; fi
    echo "G9b1 start $item $(date +%T)"
    bash "$S/run_yield.sh" "$scene" "$cell" 1 "$k"; rc=$?
    echo "G9b1 end $item rc=$rc $(date +%T)"
    [ $rc = 0 ] || { echo "G9b1 stop rc=$rc"; return $rc; }
  done
}

job_g8() {  # G10 합격일 때만. 주 세션이 G10을 판정해 $SEQ/g8.go(돌릴 스크립트) 또는 $SEQ/g8.skip(까닭)를 쓴다. 40분 안에 없으면 건너뜀
  local t
  for t in $(seq 1 240); do
    if [ -e "$SEQ/g8.skip" ]; then echo "G8 skipped: $(head -3 "$SEQ/g8.skip")"; return 0; fi
    if [ -s "$SEQ/g8.go" ]; then echo "G8 go: running $SEQ/g8.go"; bash "$SEQ/g8.go"; return $?; fi
    [ "$t" = 1 ] && echo "G8 waits for g8.go or g8.skip (up to 40 min)"
    sleep 10
  done
  echo "G8: no decision in 40 min: skipped"; return 3
}

[ $# -gt 0 ] || set -- g9 g12 g11 g10 g9b1 g8 g13 g15 g14 v6
for j in "$@"; do
  if [ -e "$SEQ/stop_all" ]; then echo "CHAIN stop_all set: stop before $j $(date -Is)"; exit 10; fi
  if [ -e "$GZ_GUARD_DIR/STOP" ]; then echo "CHAIN guard STOP ($(cat "$GZ_GUARD_DIR/STOP")): stop before $j $(date -Is)"; exit 11; fi
  type "job_$j" > /dev/null 2>&1 || { echo "CHAIN unknown job $j"; exit 2; }
  echo "JOB $j START $(date -Is) (WSL $(gz_wsl_avail) MB, Windows $(gz_win_free) MB)"
  ( "job_$j" ); rc=$?
  echo "JOB $j END rc=$rc $(date -Is)"
  echo "$j $rc $(date -Is)" >> "$SEQ/chain1207_jobs.txt"
  # 일 뒤에 남은 사슬 프로세스(판 셸 포함)를 정리한다
  gz_clear all || echo "CHAIN after $j: some chain processes survive KILL"
done
echo "CHAIN all jobs done $(date -Is)"
