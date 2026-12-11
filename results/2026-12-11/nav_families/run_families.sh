#!/usr/bin/env bash
# 네 controller 계열 비교의 Gazebo 판(criteria.md). 시나리오 하나마다 무거운 작업 칸 하나(heavy_slot.sh)를 잡고
# tools/nav_bench/run_bench.sh로 다섯 controller를 6판씩 번갈아 돈다. 칸은 시나리오가 끝나면 놓는다.
# 사용(WSL, Git Bash에서는 이 파일을 부르는 스크립트 파일을 `MSYS_NO_PATHCONV=1 wsl -e bash <파일>`로):
#   bash run_families.sh OUT_DIR [시나리오 ...]
#   시나리오: a_hall e_corridor d_robot c_moving q2e3 (비면 다섯 모두, 이 순서)
# 두 칸으로 나눠 돌리려면 시나리오를 나눠 두 번 부른다(OUT_DIR은 같게. 시나리오마다 폴더가 따로고, 아래 공유 파일을 같이 본다).
# 시나리오 잠금: 시나리오마다 OUT_DIR/<시나리오>.lock을 flock -n으로 잡는다. 다른 실행이 그 시나리오를 돌고 있으면
#   폴더를 건드리지 않고 건너뛰고 OUT_DIR/runs.txt에 적는다(끝 코드는 바꾸지 않는다).
# 같은 시나리오를 다시 돌면 (잠금을 잡은 뒤) 있던 OUT_DIR/<시나리오>를 <시나리오>.old-<시각>으로 옮기고 새로 돈다.
#   옮기지 못하면 판을 돌지 않고 칸 프로세스 실패로 센다(옛 판으로 조기 종료를 판단하지 않는다).
# 조기 종료(criteria.md 3절): 칸이 끝나면 그 칸의 controller별 앞 3판을 보고, 셋 다 같은 실패면 OUT_DIR/excluded.txt에 적는다
#   (RPP면 OUT_DIR/STOP_ALL을 만든다). 두 실행 모두 시나리오를 시작하기 전마다 두 파일을 읽어, STOP_ALL이 있으면 멈추고
#   excluded.txt의 controller는 빼고 돈다. 이미 도는 시나리오는 끊지 않는다. 칸 프로세스가 연달아 두 번 실패해도 멈춘다.
# 환경 변수:
#   FAM_CONTROLLERS  돌 controller(공백으로 나눔). 첫 것이 출발점으로 되돌아가는 controller라 FollowPathGoal을 앞에 둔다.
#                    비면 FollowPathGoal FollowPathDWB FollowPathMPPI_G_settle_A3_e_f_g FollowPathRL FollowPathRLShim
#   FAM_REPEATS      시나리오마다 controller마다 판 수(기본 6)
#   FAM_INSTALL      colcon install 폴더(기본 ~/gg_build/fam4/install)
#   시험용(tools/test/test_run_families.py): FAM_SLOT(칸 도우미), RUN_BENCH(run_bench.sh), FAM_ENV(환경 스크립트), FAM_MV(옮기기 명령)
# 도메인은 잡은 칸으로 정한다: .heavy_run.lock → 88, .heavy_run.lock2 → 89(두 판이 동시에 돌아도 겹치지 않게).
# 남는 것: OUT_DIR/<시나리오>/legs/*.json(판별), OUT_DIR/<시나리오>/<이름>/(launch · bench 로그),
#   OUT_DIR/<시나리오>/runs.txt, OUT_DIR/runs.txt(대기 · 건너뜀 · 조기 종료), OUT_DIR/commit.txt, OUT_DIR/excluded.txt, OUT_DIR/STOP_ALL.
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
# cell의 끝 코드(0 · 1은 run_bench.sh 그대로, 판 기록이 이번 실행의 것)
RC_MOVE=20 RC_STOP=21 RC_BUSY=22
for s in "${SCENARIOS[@]}"; do
  case $s in a_hall|e_corridor|d_robot|c_moving|q2e3) ;; *) echo "unknown scenario $s" >&2; exit 2;; esac
done
[ -f "$INSTALL/setup.bash" ] || { echo "no $INSTALL/setup.bash (build first)" >&2; exit 2; }
mkdir -p "$OUT"

# 합친 커밋을 남긴다. Windows에서 만든 worktree는 .git 파일의 gitdir이 C:/ 경로라 /mnt/c/로 바꿔 읽는다
gitdir=$(sed -n 's/^gitdir: //p' "$REPO/.git" 2>/dev/null | sed 's#^\([A-Za-z]\):/#/mnt/\L\1/#')
commit=$(git -C "$REPO" rev-parse HEAD 2>/dev/null || git --git-dir="$gitdir" rev-parse HEAD 2>/dev/null || echo unknown)
dirty=$(git --git-dir="$gitdir" --work-tree="$REPO" status --porcelain --untracked-files=no 2>/dev/null | head -1)
echo "$(date -Is) repo $REPO commit $commit${dirty:+ (tracked files changed)} install $INSTALL controllers $CTLS repeats $REPEATS" \
  >> "$OUT/commit.txt"

# 칸의 판 기록에서 앞 3판이 모두 같은 실패(SUCCEEDED가 아닌 같은 status)인 controller와 그 status
same_fail() {
  python3 - "$1" "$REPEATS" <<'EOF'
import json
import sys
from pathlib import Path
legs, n = Path(sys.argv[1]), 3
if int(sys.argv[2]) < n:  # 판이 셋보다 적으면 이 규칙을 쓰지 않는다
    sys.exit(0)
by = {}
for p in legs.glob("*.json"):
    r = json.loads(p.read_text(encoding="utf-8"))
    by.setdefault(r["controller"], {})[r["repeat"]] = r["status"]
for ctl, st in by.items():
    first = [st.get(i) for i in range(n)]
    if None not in first and first[0] != "SUCCEEDED" and len(set(first)) == 1:
        print(ctl, first[0])
EOF
}

# 칸 안에서 도는 한 시나리오. 칸 경로(HEAVY_LOCK)로 도메인을 고른다
cell() {
  local s=$1 dom lock ctls ctl status rc
  case "$(basename "${HEAVY_LOCK:-}")" in .heavy_run.lock) dom=88;; .heavy_run.lock2) dom=89;;
    *) echo "$s: not inside heavy_slot.sh (HEAVY_LOCK=${HEAVY_LOCK:-})" >&2; return 2;; esac
  # 다른 실행이 이 시나리오를 돌고 있으면 폴더를 건드리지 않고 건너뛴다(잠금은 이 셸이 끝날 때 풀린다)
  exec {lock}>>"$OUT/$s.lock"
  if ! flock -n "$lock"; then
    echo "$(date -Is) $s: another run holds $OUT/$s.lock, skip" | tee -a "$OUT/runs.txt"; return $RC_BUSY
  fi
  if [ -e "$OUT/STOP_ALL" ]; then
    echo "$(date -Is) $s: STOP_ALL ($(cat "$OUT/STOP_ALL")), not started" | tee -a "$OUT/runs.txt"; return $RC_STOP
  fi
  ctls=$CTLS
  if [ -f "$OUT/excluded.txt" ]; then
    while read -r ctl _; do [ -n "$ctl" ] && ctls=$(echo " $ctls " | sed "s/ $ctl / /; s/^ *//; s/ *$//"); done < "$OUT/excluded.txt"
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
    $MV "$out" "$out.old-$(date +%Y%m%dT%H%M%S)" || { echo "$(date -Is) $s: cannot move old $out" | tee -a "$OUT/runs.txt"; return $RC_MOVE; }
  fi
  echo "$(date -Is) $s: start on domain $dom with $ctls" | tee -a "$OUT/runs.txt"
  # run_bench.sh의 자체 잠금(mkdir)은 끈다: 칸은 heavy_slot.sh가 잡았고, 그 잠금 파일과 이름이 겹친다
  BENCH_LOCK="" BENCH_DOMAIN=$dom BENCH_REPEATS=$REPEATS BENCH_CONTROLLERS="$ctls" BENCH_CONFIG=$cfg \
    BENCH_OVERRIDES=$REPO/sim/fleet_gz_sim/nav_overrides/nav_families.yaml BENCH_LAUNCH_ARGS="mppi_auto:=false" \
    bash "$RUN_BENCH" "$out" "$name"
  rc=$?
  # 조기 종료 판단은 이번 실행이 쓴 판 기록으로만(잠금을 쥔 채)
  while read -r ctl status; do
    [ -n "$ctl" ] || continue
    echo "$(date -Is) $s: $ctl failed its first 3 legs with $status" | tee -a "$OUT/runs.txt"
    if [ "$ctl" = FollowPathGoal ]; then
      echo "$s: RPP failed its first 3 legs with $status" > "$OUT/STOP_ALL"
      echo "$(date -Is) $s: RPP failed, STOP_ALL for every run" | tee -a "$OUT/runs.txt"
    else
      echo "$ctl $s $status" >> "$OUT/excluded.txt"
      echo "$(date -Is) $s: $ctl excluded from the next scenarios of every run" | tee -a "$OUT/runs.txt"
    fi
  done < <(same_fail "$out/legs")
  return $rc
}
export -f cell same_fail
export OUT INSTALL REPO CTLS REPEATS RUN_BENCH ENV_SH MV RC_MOVE RC_STOP RC_BUSY

rc=0
fails=0
for s in "${SCENARIOS[@]}"; do
  if [ -e "$OUT/STOP_ALL" ]; then
    echo "$(date -Is) $s: STOP_ALL ($(cat "$OUT/STOP_ALL")), stop" | tee -a "$OUT/runs.txt"; exit 1
  fi
  echo "$(date -Is) $s: waiting for a heavy slot" | tee -a "$OUT/runs.txt"
  bash "$SLOT" bash -c 'cell "$1"' _ "$s"
  crc=$?
  case $crc in
    0) fails=0 ;;
    "$RC_BUSY") ;;  # 다른 실행이 돌고 있다: 실패로 세지 않는다
    "$RC_STOP") exit 1 ;;
    *) rc=1; fails=$((fails + 1)) ;;
  esac
  if [ -e "$OUT/STOP_ALL" ]; then
    echo "$(date -Is) $s: STOP_ALL, stop" | tee -a "$OUT/runs.txt"; exit 1
  fi
  if [ "$fails" -ge 2 ]; then
    echo "$(date -Is) $s: second cell failure in a row, stop" | tee -a "$OUT/runs.txt"; exit 1
  fi
done
exit $rc
