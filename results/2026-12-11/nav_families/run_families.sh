#!/usr/bin/env bash
# 네 controller 계열 비교의 Gazebo 판(criteria.md). 실행 하나가 시나리오를 차례로 돌고, 시나리오마다 무거운 작업 칸 1
# ($HOME/ros2camp/.heavy_run.lock)을 스스로 flock으로 잡고 tools/nav_bench/run_bench.sh로 controller를 6판씩 번갈아 돈다.
# 칸은 시나리오가 끝나면 놓는다. 칸 1이 차 있으면 놓일 때까지 기다린다. heavy_slot.sh는 거치지 않는다(칸 2는 쓰지 않는다).
# 사용(WSL, Git Bash에서는 이 파일을 부르는 스크립트 파일을 `MSYS_NO_PATHCONV=1 wsl -e bash <파일>`로):
#   bash run_families.sh OUT_DIR [시나리오 ...]
#   시나리오: a_hall e_corridor d_robot c_moving q2e3 (비면 다섯 모두, 이 순서). 같은 시나리오를 두 번 주면 거부한다.
# 한 번에 실행 하나: 시작할 때 OUT_DIR/run.lock을 flock -n으로 잡는다. 다른 실행이 쥐고 있으면 OUT_DIR의 다른 것을 건드리지 않고
#   끝 코드 3으로 끝난다. 잠금 오류는 끝 코드 1. run_bench.sh와 그 아래 프로세스에는 이 잠금을 물려주지 않는다.
# 같은 시나리오를 다시 돌면 있던 OUT_DIR/<시나리오>를 <시나리오>.old-<시각>으로 옮기고 새로 돈다.
#   옮기지 못하면 판을 돌지 않고 칸 프로세스 실패로 센다(옛 판으로 판단하지 않는다).
# 조기 종료는 없다(criteria.md 3절, 사용자 결정 12-11 21:50): controller마다 판을 다 돈다. 다만 시나리오가 끝날 때마다 그 시나리오의
#   판 기록을 controller별 t_start 순으로 보아, "움직이지 않고 끝난 판"(t_end − t_start < 10 s, truth 첫 점에서 0.05 m 미만)이
#   그 controller 차례로 두 번 이어지면(시나리오를 넘어서도) 그 controller를 다음 시나리오부터 뺀다(OUT_DIR/stopped.txt).
#   기록이 잘렸거나 모자라 판단하지 못하면 "cannot judge"로 적고 빼지 않는다. 도는 시나리오는 끊지 않는다.
#   시작할 때 OUT_DIR/stopped.txt(앞 실행이 멈춘 controller)를 읽어 뺀다(못 읽으면, 끊어진 링크여도 멈춘다). 이어짐 수는 실행마다 0에서 센다.
#   판단은 cell이 run_bench.sh 바로 앞에 쓴 표지(OUT_DIR/<시나리오>/.started = "RUN_ID 시나리오 차례")가 이번 것일 때만 한다.
#   controller가 모두 빠지면 run_bench.sh를 부르지 않고 멈춘다.
#   칸 프로세스가 같은 실패(같은 단계 · 같은 끝 코드)로 연달아 두 번 실패하면 멈춘다. run_bench.sh 안에서 Nav2 기동이
#   두 번 다 실패한 시나리오(그 runs.txt의 "Nav2 did not come up (try 2)")도 같은 실패 두 번이라 바로 멈춘다. 그 로그를 못 읽어도 멈춘다.
#   runs.txt · stopped.txt를 쓰지 못하면 멈춘다.
# 끝 코드: 0 모두 성공, 1 실패 · 멈춤, 2 사용법(모르는 · 겹친 시나리오, install 없음), 3 다른 실행이 같은 OUT_DIR을 쓰는 중.
# 환경 변수:
#   FAM_CONTROLLERS  돌 controller(공백으로 나눔). 첫 것이 출발점으로 되돌아가는 controller라 FollowPathGoal을 앞에 둔다.
#                    비면 FollowPathGoal FollowPathDWB FollowPathMPPI_G_settle_A3_e_f_g FollowPathRL FollowPathRLShim
#   FAM_REPEATS      시나리오마다 controller마다 판 수(기본 6)
#   FAM_INSTALL      colcon install 폴더(기본 ~/gg_build/fam4/install)
#   시험용(tools/test/test_run_families.py, HOME도 시험 폴더로 바꾼다): RUN_BENCH(run_bench.sh), FAM_ENV(환경 스크립트), FAM_MV(옮기기 명령)
# 도메인은 88(칸 1)이다.
# 남는 것: OUT_DIR/<시나리오>/legs/*.json(판별), OUT_DIR/<시나리오>/<이름>/(launch · bench 로그), OUT_DIR/<시나리오>/.started,
#   OUT_DIR/<시나리오>/runs.txt, OUT_DIR/runs.txt(대기 · 판단 · 멈춤), OUT_DIR/commit.txt, OUT_DIR/stopped.txt, OUT_DIR/run.lock.
set -u
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
REPO=$(cd "$HERE/../../.." && pwd)
OUT=$(readlink -f "${1:?usage: run_families.sh OUT_DIR [scenario ...]}"); shift
SCENARIOS=("$@"); [ ${#SCENARIOS[@]} -gt 0 ] || SCENARIOS=(a_hall e_corridor d_robot c_moving q2e3)
CTLS=${FAM_CONTROLLERS:-FollowPathGoal FollowPathDWB FollowPathMPPI_G_settle_A3_e_f_g FollowPathRL FollowPathRLShim}
REPEATS=${FAM_REPEATS:-6}
INSTALL=${FAM_INSTALL:-$HOME/gg_build/fam4/install}
RUN_BENCH=${RUN_BENCH:-$REPO/tools/nav_bench/run_bench.sh}
ENV_SH=${FAM_ENV:-/mnt/c/Users/pjw/ros2camp/wt/w6_env.sh}
MV=${FAM_MV:-mv}
SLOT1_LOCK=$HOME/ros2camp/.heavy_run.lock
# cell의 끝 코드(run_bench.sh를 부른 뒤면 run_bench.sh의 끝 코드 그대로)
RC_MOVE=20 RC_SLOT=23 RC_LOG=24 RC_MARK=25
RUN_ID="$$-$(date +%s%N)"
declare -A seen
for s in "${SCENARIOS[@]}"; do
  case $s in a_hall|e_corridor|d_robot|c_moving|q2e3) ;; *) echo "unknown scenario $s" >&2; exit 2;; esac
  [ -z "${seen[$s]:-}" ] || { echo "scenario $s given twice" >&2; exit 2; }
  seen[$s]=1
done
[ -f "$INSTALL/setup.bash" ] || { echo "no $INSTALL/setup.bash (build first)" >&2; exit 2; }
mkdir -p "$OUT"

# 한 번에 실행 하나(이 OUT_DIR). 잠금을 잡기 전에는 OUT_DIR에 아무것도 쓰지 않는다
exec {RUNLOCK}>>"$OUT/run.lock" || { echo "cannot open $OUT/run.lock" >&2; exit 1; }
flock -n -E 75 "$RUNLOCK"; frc=$?
if [ "$frc" = 75 ]; then
  echo "another run uses $OUT ($OUT/run.lock held), not started" >&2; exit 3
elif [ "$frc" != 0 ]; then
  echo "cannot lock $OUT/run.lock (flock exit $frc), not started" >&2; exit 1
fi

# runs.txt에 한 줄 적는다. 못 쓰면 1
log() {
  echo "$(date -Is) $*" | tee -a "$OUT/runs.txt"
  [ "${PIPESTATUS[1]}" = 0 ] || { echo "cannot write $OUT/runs.txt" >&2; return 1; }
}

# 합친 커밋을 남긴다. Windows에서 만든 worktree는 .git 파일의 gitdir이 C:/ 경로라 /mnt/c/로 바꿔 읽는다
gitdir=$(sed -n 's/^gitdir: //p' "$REPO/.git" 2>/dev/null | sed 's#^\([A-Za-z]\):/#/mnt/\L\1/#')
commit=$(git -C "$REPO" rev-parse HEAD 2>/dev/null || git --git-dir="$gitdir" rev-parse HEAD 2>/dev/null || echo unknown)
dirty=$(git --git-dir="$gitdir" --work-tree="$REPO" status --porcelain --untracked-files=no 2>/dev/null | head -1)
echo "$(date -Is) run $RUN_ID repo $REPO commit $commit${dirty:+ (tracked files changed)} install $INSTALL controllers $CTLS repeats $REPEATS" \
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

# 한 시나리오: cell 시나리오 "ctl ..." 차례. 하위 셸에서 부른다(칸 1 잠금은 하위 셸이 끝나면 풀린다)
cell() {
  local s=$1 ctls=$2 idx=$3 dom=88 slot frc
  # 칸 1을 이 실행이 직접 잡는다. 잡은 fd는 run_bench.sh와 그 아래 프로세스가 물려받는다(heavy_slot.sh와 같은 방식)
  exec {slot}>>"$SLOT1_LOCK" || { log "$s: slot 1 lock error, cannot open $SLOT1_LOCK" || return $RC_LOG; return $RC_SLOT; }
  flock -n -E 75 "$slot"; frc=$?
  if [ "$frc" = 75 ]; then
    log "$s: waiting for heavy slot 1 ($SLOT1_LOCK held by another job)" || return $RC_LOG
    flock "$slot"; frc=$?
  fi
  [ "$frc" = 0 ] || { log "$s: slot 1 lock error, flock exit $frc" || return $RC_LOG; return $RC_SLOT; }
  export HEAVY_LOCK=$SLOT1_LOCK
  set +u
  source "$ENV_SH"
  source "$INSTALL/setup.bash"
  set -u
  export GALLIUM_DRIVER=d3d12 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
  local cfg=$REPO/tools/nav_bench/scenarios.yaml name=$s out=$OUT/$s
  if [ "$s" = q2e3 ]; then  # 11-22와 같은 설정 파일, 그 안의 시나리오 이름은 a_hall
    cfg=$REPO/results/2026-11-22/compare_012/q2e3.yaml; name=a_hall
  fi
  if [ -e "$out" ] || [ -L "$out" ]; then
    $MV "$out" "$out.old-$(date +%Y%m%dT%H%M%S)" || { log "$s: cannot move old $out" || return $RC_LOG; return $RC_MOVE; }
  fi
  mkdir -p "$out" || { log "$s: cannot make $out" || return $RC_LOG; return $RC_MARK; }
  log "$s: start on domain $dom with $ctls" || return $RC_LOG
  # 표지는 run_bench.sh를 부르기 바로 앞에, 다른 일 없이 쓴다. run_bench.sh의 자체 잠금(mkdir)은 끈다(칸은 위에서 잡았다).
  # OUT_DIR 잠금은 run_bench.sh에 물려주지 않는다(남은 프로세스가 다음 실행을 막지 않게)
  echo "$RUN_ID $s $idx" > "$out/.started" || { log "$s: cannot write $out/.started" || return $RC_LOG; return $RC_MARK; }
  BENCH_LOCK="" BENCH_DOMAIN=$dom BENCH_REPEATS=$REPEATS BENCH_CONTROLLERS="$ctls" BENCH_CONFIG=$cfg \
    BENCH_OVERRIDES=$REPO/sim/fleet_gz_sim/nav_overrides/nav_families.yaml BENCH_LAUNCH_ARGS="mppi_auto:=false" \
    bash "$RUN_BENCH" "$out" "$name" {RUNLOCK}>&-
}

rc=0
fails=0
last_fail=""
active=$CTLS
# 앞 실행이 멈춘 controller는 빼고 시작한다(손으로 다시 부를 때). 끊어진 링크도 읽기 실패다
if [ -e "$OUT/stopped.txt" ] || [ -L "$OUT/stopped.txt" ]; then
  prior=$(cat "$OUT/stopped.txt") || { echo "cannot read $OUT/stopped.txt, stop" >&2; exit 1; }
  while read -r ctl _; do
    [ -n "$ctl" ] && active=$(echo " $active " | sed "s/ $ctl / /; s/^ *//; s/ *$//")
  done <<< "$prior"
  log "run $RUN_ID: controllers stopped by an earlier run left out (stopped.txt), running $active" || exit 1
fi
streaks=""
for c in $CTLS; do streaks="$streaks $c=0"; done
idx=0
for s in "${SCENARIOS[@]}"; do
  idx=$((idx + 1))
  if [ -z "$active" ]; then
    log "$s: every controller stopped, stop (run_bench.sh not called)" || exit 1
    exit 1
  fi
  ( cell "$s" "$active" "$idx" )
  crc=$?
  # 이 실행의 이 차례 cell이 run_bench.sh를 불렀는지: 표지가 "RUN_ID 시나리오 차례"인가
  ran=0
  [ "$(cat "$OUT/$s/.started" 2>/dev/null)" = "$RUN_ID $s $idx" ] && ran=1
  if [ "$ran" = 0 ] && [ "$crc" = "$RC_LOG" ]; then
    echo "$s: cannot write $OUT/runs.txt, stop" >&2; exit 1
  fi
  if [ "$crc" = 0 ]; then
    fails=0; last_fail=""
  else
    rc=1
    if [ "$ran" = 1 ]; then kind="run_bench exit $crc"; else kind="before run_bench exit $crc"; fi
    if [ "$kind" = "$last_fail" ]; then fails=$((fails + 1)); else fails=1; fi
    last_fail=$kind
    log "$s: cell process failure ($kind)" || exit 1
  fi
  # run_bench.sh 안에서 Nav2 기동이 두 번 다 실패했으면 그 자체가 같은 실패 두 번이다. 그 로그를 못 읽어도 멈춘다
  blog=$OUT/$s/runs.txt
  if [ "$ran" = 1 ] && { [ -e "$blog" ] || [ -L "$blog" ]; }; then
    grep -q "Nav2 did not come up (try 2)" "$blog"; g=$?
    if [ "$g" = 0 ]; then
      log "$s: Nav2 did not come up twice inside run_bench.sh (same failure twice), stop" || exit 1
      exit 1
    elif [ "$g" != 1 ]; then
      log "$s: cannot read $blog (grep exit $g), stop" || exit 1
      exit 1
    fi
  elif [ "$ran" = 1 ]; then
    # 로그 없이 끝날 수 있는 끝 코드: 4(메모리 부족, run_bench.sh:49가 첫 로그 줄 :53보다 먼저), 130(INT/TERM trap, 어디서나),
    # 126 · 127(bash가 run_bench.sh를 못 돌림). 3(잠금 없음)은 BENCH_LOCK=""라 나오지 않는다. 이것들은 위에서 칸 실패로 셌다
    case $crc in
      4|126|127|130) ;;
      *) log "$s: Nav2 log missing ($blog, run_bench exit $crc), cannot check, stop" || exit 1
         exit 1 ;;
    esac
  fi
  # 이번 실행이 run_bench.sh를 불렀을 때만 그 판 기록으로 움직이지 않은 판을 판단한다
  if [ "$ran" = 1 ]; then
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
    fi
  fi
  if [ "$fails" -ge 2 ]; then
    log "$s: same cell failure twice in a row ($last_fail), stop" || exit 1
    exit 1
  fi
done
exit $rc
