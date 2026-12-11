#!/usr/bin/env bash
# 네 controller 계열 비교의 Gazebo 판(criteria.md). 실행 하나가 시나리오를 차례로 돌고, 시나리오마다 무거운 작업 칸 1
# (heavy_slot.sh, HEAVY_SLOT_ONLY=1)을 잡고 tools/nav_bench/run_bench.sh로 controller를 6판씩 번갈아 돈다. 칸은 시나리오가 끝나면 놓는다.
# 사용(WSL, Git Bash에서는 이 파일을 부르는 스크립트 파일을 `MSYS_NO_PATHCONV=1 wsl -e bash <파일>`로):
#   bash run_families.sh OUT_DIR [시나리오 ...]
#   시나리오: a_hall e_corridor d_robot c_moving q2e3 (비면 다섯 모두, 이 순서)
# 시나리오 잠금: 시나리오마다 OUT_DIR/<시나리오>.lock을 flock -n으로 잡는다. 다른 실행이 쥐고 있으면(경합) 폴더를 건드리지 않고
#   건너뛰고 OUT_DIR/runs.txt에 적는다(실패로 세지 않음). 잠금 파일을 못 열거나 flock이 오류를 내면 칸 프로세스 실패로 센다.
# 같은 시나리오를 다시 돌면 (잠금을 잡은 뒤) 있던 OUT_DIR/<시나리오>를 <시나리오>.old-<시각>으로 옮기고 새로 돈다.
#   옮기지 못하면 판을 돌지 않고 칸 프로세스 실패로 센다(옛 판으로 판단하지 않는다).
# 조기 종료는 없다(criteria.md 3절, 사용자 결정 12-11 21:50): controller마다 판을 다 돈다. 다만 시나리오가 끝날 때마다 그 시나리오의
#   판 기록을 controller별 t_start 순으로 보아, "움직이지 않고 끝난 판"(t_end − t_start < 10 s, truth 첫 점에서 0.05 m 미만)이
#   그 controller 차례로 두 번 이어지면(시나리오를 넘어서도) 그 controller를 다음 시나리오부터 뺀다(OUT_DIR/stopped.txt).
#   기록이 잘렸거나 모자라 판단하지 못하면 "cannot judge"로 적고 빼지 않는다. 도는 시나리오는 끊지 않는다.
#   시작할 때 OUT_DIR/stopped.txt(앞 실행이 멈춘 controller)를 읽어 뺀다(못 읽으면 멈춘다). 이어짐 수는 실행마다 0에서 센다.
#   판단은 이번 실행의 cell이 run_bench.sh 직전에 쓴 표지(OUT_DIR/<시나리오>/.started = 이 실행의 RUN_ID)가 있을 때만 한다.
#   controller가 모두 빠지면 run_bench.sh를 부르지 않고 멈춘다.
#   칸 프로세스가 같은 실패(같은 단계 · 같은 끝 코드)로 연달아 두 번 실패하면 멈춘다. run_bench.sh 안에서 Nav2 기동이
#   두 번 다 실패한 시나리오(그 runs.txt의 "Nav2 did not come up (try 2)")도 같은 실패 두 번이라 바로 멈춘다.
#   runs.txt · stopped.txt를 쓰지 못하면 멈춘다.
# 환경 변수:
#   FAM_CONTROLLERS  돌 controller(공백으로 나눔). 첫 것이 출발점으로 되돌아가는 controller라 FollowPathGoal을 앞에 둔다.
#                    비면 FollowPathGoal FollowPathDWB FollowPathMPPI_G_settle_A3_e_f_g FollowPathRL FollowPathRLShim
#   FAM_REPEATS      시나리오마다 controller마다 판 수(기본 6)
#   FAM_INSTALL      colcon install 폴더(기본 ~/gg_build/fam4/install)
#   시험용(tools/test/test_run_families.py): FAM_SLOT(칸 도우미), RUN_BENCH(run_bench.sh), FAM_ENV(환경 스크립트), FAM_MV(옮기기 명령)
# 칸 1만 쓰고 도메인은 88이다(칸 2는 12-11 19:58부터 Gazebo에 쓰지 않는다). cell은 HEAVY_LOCK이 정확히
#   $HOME/ros2camp/.heavy_run.lock이고 실제로 잡혀 있는지(다른 프로세스의 flock -n이 실패하는지) 보고, 아니면 돌지 않는다.
# 남는 것: OUT_DIR/<시나리오>/legs/*.json(판별), OUT_DIR/<시나리오>/<이름>/(launch · bench 로그),
#   OUT_DIR/<시나리오>/runs.txt, OUT_DIR/runs.txt(대기 · 건너뜀 · 판단 · 멈춤), OUT_DIR/commit.txt, OUT_DIR/stopped.txt.
set -u
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
REPO=$(cd "$HERE/../../.." && pwd)
OUT=$(readlink -f "${1:?usage: run_families.sh OUT_DIR [scenario ...]}"); shift
SCENARIOS=("$@"); [ ${#SCENARIOS[@]} -gt 0 ] || SCENARIOS=(a_hall e_corridor d_robot c_moving q2e3)
CTLS=${FAM_CONTROLLERS:-FollowPathGoal FollowPathDWB FollowPathMPPI_G_settle_A3_e_f_g FollowPathRL FollowPathRLShim}
REPEATS=${FAM_REPEATS:-6}
INSTALL=${FAM_INSTALL:-$HOME/gg_build/fam4/install}
SLOT=${FAM_SLOT:-$HOME/ros2camp/heavy_slot.sh}
RUN_BENCH=${RUN_BENCH:-$REPO/tools/nav_bench/run_bench.sh}
ENV_SH=${FAM_ENV:-/mnt/c/Users/pjw/ros2camp/wt/w6_env.sh}
MV=${FAM_MV:-mv}
# cell의 끝 코드(0 · 1 · 3 · 4 · 130은 run_bench.sh 그대로, 판 기록이 이번 실행의 것)
RC_SLOT=2 RC_MOVE=20 RC_BUSY=22 RC_LOCK=23 RC_LOG=24 RC_MARK=25
SLOT1_LOCK=$HOME/ros2camp/.heavy_run.lock
RUN_ID="$$-$(date +%s%N)"
for s in "${SCENARIOS[@]}"; do
  case $s in a_hall|e_corridor|d_robot|c_moving|q2e3) ;; *) echo "unknown scenario $s" >&2; exit 2;; esac
done
[ -f "$INSTALL/setup.bash" ] || { echo "no $INSTALL/setup.bash (build first)" >&2; exit 2; }
mkdir -p "$OUT"

# runs.txt에 한 줄 적는다. 못 쓰면 1
log() {
  echo "$(date -Is) $*" | tee -a "$OUT/runs.txt"
  [ "${PIPESTATUS[1]}" = 0 ] || { echo "cannot write $OUT/runs.txt" >&2; return 1; }
}

# 합친 커밋을 남긴다. Windows에서 만든 worktree는 .git 파일의 gitdir이 C:/ 경로라 /mnt/c/로 바꿔 읽는다
gitdir=$(sed -n 's/^gitdir: //p' "$REPO/.git" 2>/dev/null | sed 's#^\([A-Za-z]\):/#/mnt/\L\1/#')
commit=$(git -C "$REPO" rev-parse HEAD 2>/dev/null || git --git-dir="$gitdir" rev-parse HEAD 2>/dev/null || echo unknown)
dirty=$(git --git-dir="$gitdir" --work-tree="$REPO" status --porcelain --untracked-files=no 2>/dev/null | head -1)
echo "$(date -Is) repo $REPO commit $commit${dirty:+ (tracked files changed)} install $INSTALL controllers $CTLS repeats $REPEATS" \
  >> "$OUT/commit.txt" || { echo "cannot write $OUT/commit.txt" >&2; exit 1; }

# 시나리오 하나의 판 기록을 판단한다: judge LEGS_DIR "ctl ..." "ctl=이어짐 ..."
# 내는 줄: STILL ctl repeat 걸린초 움직인m / CANNOT ctl 이유 / STREAK ctl n / STOP ctl. 도구가 실패하면 0이 아닌 끝 코드
judge() {
  python3 - "$1" "$REPEATS" "$2" "$3" <<'EOF'
import json
import math
import sys
from pathlib import Path
legs, repeats = Path(sys.argv[1]), int(sys.argv[2])
ctls = sys.argv[3].split()
streak = {k: int(v) for k, v in (i.split("=") for i in sys.argv[4].split())}
recs = {c: [] for c in ctls}
bad = {c: [] for c in ctls}
for p in sorted(legs.glob("*.json")) if legs.is_dir() else []:
    owner = [c for c in ctls if f"_{c}_" in p.name]
    try:
        r = json.loads(p.read_text(encoding="utf-8"))
        ctl = r["controller"]
        rec = (float(r["t_start"]), float(r["t_end"]), r["repeat"], r["status"],
               [(float(q[1]), float(q[2])) for q in r["truth"]])
    except Exception as e:  # 잘린 JSON, 빠진 값
        for c in owner or ctls:
            bad[c].append(f"{p.name}: {type(e).__name__}")
        continue
    if ctl not in recs:
        continue
    if not rec[4]:
        bad[ctl].append(f"{p.name}: empty truth")
        continue
    recs[ctl].append(rec)
for c in ctls:
    if len(recs[c]) + len(bad[c]) < repeats:
        bad[c].append(f"{len(recs[c]) + len(bad[c])} of {repeats} legs")
for c in ctls:
    if bad[c]:
        print("CANNOT", c, "; ".join(bad[c]))
        streak[c] = 0
        continue
    n = streak.get(c, 0)
    for t0, t1, rep, status, pts in sorted(recs[c]):
        moved = max(math.dist(pts[0], q) for q in pts)
        if t1 - t0 < 10.0 and moved < 0.05:
            n += 1
            print("STILL", c, rep, f"{t1 - t0:.1f}", f"{moved:.3f}", status)
        else:
            n = 0
        if n >= 2:
            print("STOP", c)
            break
    streak[c] = n
for c in ctls:
    print("STREAK", c, streak[c])
EOF
}

# 칸 안에서 도는 한 시나리오: cell 시나리오 "ctl ..."
cell() {
  local s=$1 ctls=$2 dom=88 lock frc rc
  [ "${HEAVY_LOCK:-}" = "$SLOT1_LOCK" ] || {
    echo "$s: not inside heavy slot 1 $SLOT1_LOCK (HEAVY_LOCK=${HEAVY_LOCK:-})" >&2; return $RC_SLOT; }
  # 칸이 실제로 잡혀 있으면 다른 프로세스의 flock -n은 실패한다(75)
  flock -n -E 75 "$HEAVY_LOCK" true; frc=$?
  [ "$frc" = 75 ] || { echo "$s: heavy slot 1 is not held (flock -n exit $frc), refuse" >&2; return $RC_SLOT; }
  # 다른 실행이 이 시나리오를 돌고 있으면 폴더를 건드리지 않고 건너뛴다(잠금은 이 셸이 끝날 때 풀린다)
  if ! exec {lock}>>"$OUT/$s.lock"; then
    log "$s: lock error, cannot open $OUT/$s.lock" || return $RC_LOG; return $RC_LOCK
  fi
  flock -n -E "$RC_BUSY" "$lock"; frc=$?
  if [ "$frc" = "$RC_BUSY" ]; then
    log "$s: another run holds $OUT/$s.lock, skip" || return $RC_LOG; return $RC_BUSY
  elif [ "$frc" != 0 ]; then
    log "$s: lock error, flock exit $frc" || return $RC_LOG; return $RC_LOCK
  fi
  set +u
  source "$ENV_SH"
  source "$INSTALL/setup.bash"
  set -u
  export GALLIUM_DRIVER=d3d12 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
  local cfg=$REPO/tools/nav_bench/scenarios.yaml name=$s out=$OUT/$s
  if [ "$s" = q2e3 ]; then  # 11-22와 같은 설정 파일, 그 안의 시나리오 이름은 a_hall
    cfg=$REPO/results/2026-11-22/compare_012/q2e3.yaml; name=a_hall
  fi
  if [ -e "$out" ]; then
    $MV "$out" "$out.old-$(date +%Y%m%dT%H%M%S)" || { log "$s: cannot move old $out" || return $RC_LOG; return $RC_MOVE; }
  fi
  # 이번 실행이 이 폴더의 판 기록을 만든다는 표지(이것이 없거나 다른 RUN_ID면 판단하지 않는다)
  { mkdir -p "$out" && echo "$RUN_ID" > "$out/.started"; } || { log "$s: cannot write $out/.started" || return $RC_LOG; return $RC_MARK; }
  log "$s: start on domain $dom with $ctls" || return $RC_LOG
  # run_bench.sh의 자체 잠금(mkdir)은 끈다: 칸은 heavy_slot.sh가 잡았고, 그 잠금 파일과 이름이 겹친다
  BENCH_LOCK="" BENCH_DOMAIN=$dom BENCH_REPEATS=$REPEATS BENCH_CONTROLLERS="$ctls" BENCH_CONFIG=$cfg \
    BENCH_OVERRIDES=$REPO/sim/fleet_gz_sim/nav_overrides/nav_families.yaml BENCH_LAUNCH_ARGS="mppi_auto:=false" \
    bash "$RUN_BENCH" "$out" "$name"
  rc=$?
  return $rc
}
export -f cell log
export OUT INSTALL REPO REPEATS RUN_BENCH ENV_SH MV RC_SLOT RC_MOVE RC_BUSY RC_LOCK RC_LOG RC_MARK SLOT1_LOCK RUN_ID
export HEAVY_SLOT_ONLY=1

rc=0
fails=0
last_fail=""
active=$CTLS
# 앞 실행이 멈춘 controller는 빼고 시작한다(손으로 다시 부를 때)
if [ -e "$OUT/stopped.txt" ]; then
  prior=$(cat "$OUT/stopped.txt") || { echo "cannot read $OUT/stopped.txt, stop" >&2; exit 1; }
  while read -r ctl _; do
    [ -n "$ctl" ] && active=$(echo " $active " | sed "s/ $ctl / /; s/^ *//; s/ *$//")
  done <<< "$prior"
  log "run $RUN_ID: controllers stopped by an earlier run left out (stopped.txt), running $active" || exit 1
fi
streaks=""
for c in $CTLS; do streaks="$streaks $c=0"; done
for s in "${SCENARIOS[@]}"; do
  if [ -z "$active" ]; then
    log "$s: every controller stopped, stop (run_bench.sh not called)" || exit 1
    exit 1
  fi
  log "$s: waiting for heavy slot 1" || exit 1
  bash "$SLOT" bash -c 'cell "$1" "$2"' _ "$s" "$active"
  crc=$?
  # 이번 실행의 cell이 run_bench.sh를 불렀는지: 표지가 이 RUN_ID인가
  ran=0
  [ "$(cat "$OUT/$s/.started" 2>/dev/null)" = "$RUN_ID" ] && ran=1
  case $crc in
    0) fails=0; last_fail="" ;;
    "$RC_BUSY") ;;  # 다른 실행이 돌고 있다: 실패로 세지 않는다
    "$RC_LOG") echo "$s: cannot write $OUT/runs.txt, stop" >&2; exit 1 ;;
    *)
      rc=1
      if [ "$ran" = 1 ]; then kind="run_bench exit $crc"; else kind="before run_bench exit $crc"; fi
      if [ "$kind" = "$last_fail" ]; then fails=$((fails + 1)); else fails=1; fi
      last_fail=$kind
      log "$s: cell process failure ($kind)" || exit 1 ;;
  esac
  # run_bench.sh 안에서 Nav2 기동이 두 번 다 실패했으면 그 자체가 같은 실패 두 번이다
  if [ "$ran" = 1 ] && grep -q "Nav2 did not come up (try 2)" "$OUT/$s/runs.txt" 2>/dev/null; then
    log "$s: Nav2 did not come up twice inside run_bench.sh (same failure twice), stop" || exit 1
    exit 1
  fi
  # 이번 실행이 run_bench.sh를 불렀을 때만 그 판 기록으로 움직이지 않은 판을 판단한다
  case $ran in
    0) ;;
    *)
      if ! verdict=$(judge "$OUT/$s/legs" "$active" "$streaks"); then
        log "$s: cannot judge any controller (judge failed), streaks reset, nothing stopped" || exit 1
        streaks=""; for c in $active; do streaks="$streaks $c=0"; done
      else
        streaks=""
        while read -r kind ctl rest; do
          case $kind in
            STILL) log "$s: $ctl leg $rest (did not move)" || exit 1 ;;
            CANNOT) log "$s: cannot judge $ctl ($rest), not stopped" || exit 1 ;;
            STREAK) streaks="$streaks $ctl=$rest" ;;
            STOP)
              log "$s: $ctl stopped: two legs in a row ended within 10 s without moving; left out of the next scenarios" || exit 1
              echo "$ctl $s $(date -Is)" >> "$OUT/stopped.txt" || { echo "cannot write $OUT/stopped.txt, stop" >&2; exit 1; }
              echo "$s: $ctl stopped (see $OUT/stopped.txt)" >&2
              active=$(echo " $active " | sed "s/ $ctl / /; s/^ *//; s/ *$//") ;;
          esac
        done <<< "$verdict"
      fi ;;
  esac
  if [ "$fails" -ge 2 ]; then
    log "$s: same cell failure twice in a row ($last_fail), stop" || exit 1
    exit 1
  fi
done
exit $rc
