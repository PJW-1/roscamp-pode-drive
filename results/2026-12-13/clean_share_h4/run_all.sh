#!/usr/bin/env bash
# run_all.sh <설치본 커밋>: clean_share H4 3판을 칸 1을 한 번 잡은 채로 차례로 돌리고 판정한다(criteria.md).
#   - 설치본 ~/gg_build/cs1213/install의 .built_head가 <설치본 커밋>으로 시작해야 한다. --dry-run 1이 통과해야 판을 돈다.
#   - 판마다 run_cs.sh N. 끝 코드 3(무효)은 같은 번호로 다시(번호마다 3번까지), 1(설정 · precheck · 가드)은 한 번 더,
#     같은 도구 실패가 두 번이면 멈춘다. 판 2가 끝난 뒤 판 1 · 2가 같은 안전 항목에서 불합격이면 판 3을 돌지 않는다.
#   - 끝나면 cs_judge.py로 판정한다. 기록은 $R/run_all.log.
# 부르기(칸 1 차례가 왔을 때만, 미리 flock으로 기다리지 않는다):
#   bash run_all.sh <커밋>      (안에서 HEAVY_SLOT_ONLY=1 heavy_slot.sh로 칸 1을 잡는다)
set -u
MY=$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)
WANT=${1:-}; [ -n "$WANT" ] || { echo "usage: run_all.sh <install commit>"; exit 2; }
I=$HOME/gg_build/cs1213/install
R=${R:-$HOME/gz_runs/clean_share_h4_2026-12-13}
mkdir -p "$R"
LOG=$R/run_all.log
say() { echo "$(date '+%F %T') $*" | tee -a "$LOG"; }
head=$(cat "$I/.built_head" 2>/dev/null)
case $head in "$WANT"*) ;; *) say "install .built_head '$head' is not $WANT: stop"; exit 1 ;; esac
judge() {
  ( set +u; source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh >/dev/null 2>&1; source "$I/local_setup.bash"
    nice -n 10 python3 "$MY/cs_judge.py" "$R" ) >> "$LOG" 2>&1
}
same_safety_fail() {  # 판 1 · 2가 같은 안전 항목에서 불합격인가(cs_judge.json의 fail 줄)
  python3 - "$R/cs_judge.json" <<'PY'
import json, sys
SAFE = ("whole_run_touch_0", "contact_0_in_meetings", "meeting_gap_over_0.034", "wall_shelf_gap_over_0",
        "pode_fsm_deaths_0")
try:
    fail = json.load(open(sys.argv[1], encoding="utf-8"))["fail"]
except Exception:
    sys.exit(1)
f1 = {k for k in SAFE if f"run1: {k}" in fail}
f2 = {k for k in SAFE if f"run2: {k}" in fail}
both = sorted(f1 & f2)
print(" ".join(both))
sys.exit(0 if both else 1)
PY
}
loop() {
  local n tries rc tool_fail=0
  for n in 1 2 3; do
    tries=0
    while :; do
      tries=$((tries + 1))
      say "run$n try $tries"
      env HEAVY_LOCK_HELD=1 GZ_INSTALL="$I" CS_DOMAIN=95 R="$R" bash "$MY/run_cs.sh" "$n"; rc=$?
      say "run$n try $tries rc=$rc"
      if [ $rc = 0 ]; then break; fi
      if [ $rc = 3 ]; then
        [ $tries -lt 3 ] && continue
        say "run$n invalid 3 times: stop"; return 1
      fi
      tool_fail=$((tool_fail + 1))
      [ $tool_fail -ge 2 ] && { say "runner failed twice (rc=$rc): stop"; return 1; }
    done
    if [ $n = 2 ]; then
      judge
      if items=$(same_safety_fail); then say "run1 and run2 fail the same safety items ($items): run3 not run"; return 0; fi
    fi
  done
}
export -f loop say judge same_safety_fail
export MY I R LOG
say "start: install $head, domain 95"
env GZ_INSTALL="$I" CS_DOMAIN=95 R="$R" bash "$MY/run_cs.sh" --dry-run 1 >> "$LOG" 2>&1 \
  || { say "dry-run failed: stop (see $LOG)"; exit 1; }
say "dry-run ok"
HEAVY_SLOT_ONLY=1 bash "$HOME/ros2camp/heavy_slot.sh" bash -c loop >> "$LOG" 2>&1; rc=$?
say "loop rc=$rc"
judge; jrc=$?
say "judge rc=$jrc (0 pass, 1 fail, 2 undecidable)"
tail -20 "$R/cs_judge.md" 2>/dev/null
exit $jrc
