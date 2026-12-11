#!/usr/bin/env bash
# 네 controller 계열 비교의 Gazebo 판(criteria.md). 시나리오 하나마다 무거운 작업 칸 하나(heavy_slot.sh)를 잡고
# tools/nav_bench/run_bench.sh로 다섯 controller를 6판씩 번갈아 돈다. 칸은 시나리오가 끝나면 놓는다.
# 사용(WSL, Git Bash에서는 이 파일을 부르는 스크립트 파일을 `MSYS_NO_PATHCONV=1 wsl -e bash <파일>`로):
#   bash run_families.sh OUT_DIR [시나리오 ...]
#   시나리오: a_hall e_corridor d_robot c_moving q2e3 (비면 다섯 모두, 이 순서)
# 두 칸으로 나눠 돌리려면 시나리오를 나눠 두 번 부른다(OUT_DIR은 같아도 된다. 시나리오마다 폴더가 따로다).
# 같은 시나리오를 다시 돌면 있던 OUT_DIR/<시나리오>를 OUT_DIR/<시나리오>.old-<시각>으로 옮기고 새로 돈다(판이 섞이지 않게).
# 조기 종료(criteria.md 3절): 칸이 끝날 때마다 controller별 앞 3판을 보고, 셋 다 같은 실패면 다음 시나리오부터 뺀다
# (RPP면 전체를 멈춘다). 칸이 연달아 두 번 실패(run_bench.sh가 0이 아님)해도 멈춘다. 두 번 부른 것끼리는 결정을 나누지 않는다.
# 환경 변수:
#   FAM_CONTROLLERS  돌 controller(공백으로 나눔). 첫 것이 출발점으로 되돌아가는 controller라 FollowPathGoal을 앞에 둔다.
#                    비면 FollowPathGoal FollowPathDWB FollowPathMPPI_G_settle_A3_e_f_g FollowPathRL FollowPathRLShim
#   FAM_REPEATS      시나리오마다 controller마다 판 수(기본 6)
#   FAM_INSTALL      colcon install 폴더(기본 ~/gg_build/fam4/install)
# 도메인은 잡은 칸으로 정한다: .heavy_run.lock → 88, .heavy_run.lock2 → 89(두 판이 동시에 돌아도 겹치지 않게).
# 남는 것: OUT_DIR/<시나리오>/legs/*.json(판별), OUT_DIR/<시나리오>/<이름>/(launch · bench 로그),
#   OUT_DIR/<시나리오>/runs.txt, OUT_DIR/runs.txt(대기 · 조기 종료), OUT_DIR/commit.txt.
set -u
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
REPO=$(cd "$HERE/../../.." && pwd)
OUT=$(readlink -f "${1:?usage: run_families.sh OUT_DIR [scenario ...]}"); shift
SCENARIOS=("$@"); [ ${#SCENARIOS[@]} -gt 0 ] || SCENARIOS=(a_hall e_corridor d_robot c_moving q2e3)
CTLS=${FAM_CONTROLLERS:-FollowPathGoal FollowPathDWB FollowPathMPPI_G_settle_A3_e_f_g FollowPathRL FollowPathRLShim}
REPEATS=${FAM_REPEATS:-6}
INSTALL=${FAM_INSTALL:-$HOME/gg_build/fam4/install}
SLOT=$HOME/ros2camp/heavy_slot.sh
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

# 칸 안에서 도는 한 시나리오. 칸 경로(HEAVY_LOCK)로 도메인을 고른다
cell() {
  local s=$1 dom
  case "$(basename "${HEAVY_LOCK:-}")" in .heavy_run.lock) dom=88;; .heavy_run.lock2) dom=89;;
    *) echo "$s: not inside heavy_slot.sh (HEAVY_LOCK=${HEAVY_LOCK:-})" >&2; return 2;; esac
  set +u
  source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh
  source "$INSTALL/setup.bash"
  set -u
  export GALLIUM_DRIVER=d3d12 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
  local cfg=$REPO/tools/nav_bench/scenarios.yaml name=$s out=$OUT/$s
  if [ "$s" = q2e3 ]; then  # 11-22와 같은 설정 파일, 그 안의 시나리오 이름은 a_hall
    cfg=$REPO/results/2026-11-22/compare_012/q2e3.yaml; name=a_hall
  fi
  if [ -e "$out" ]; then mv "$out" "$out.old-$(date +%Y%m%dT%H%M%S)" || { echo "$s: cannot move old $out" >&2; return 3; }; fi
  # run_bench.sh의 자체 잠금(mkdir)은 끈다: 칸은 heavy_slot.sh가 잡았고, 그 잠금 파일과 이름이 겹친다
  BENCH_LOCK="" BENCH_DOMAIN=$dom BENCH_REPEATS=$REPEATS BENCH_CONTROLLERS="$CTLS" BENCH_CONFIG=$cfg \
    BENCH_OVERRIDES=$REPO/sim/fleet_gz_sim/nav_overrides/nav_families.yaml BENCH_LAUNCH_ARGS="mppi_auto:=false" \
    bash "$REPO/tools/nav_bench/run_bench.sh" "$out" "$name"
}
export -f cell
export OUT INSTALL REPO CTLS REPEATS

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

rc=0
fails=0
for s in "${SCENARIOS[@]}"; do
  echo "$(date -Is) $s: waiting for a heavy slot (controllers $CTLS)" | tee -a "$OUT/runs.txt"
  if bash "$SLOT" bash -c 'cell "$1"' _ "$s"; then fails=0; else rc=1; fails=$((fails + 1)); fi
  if [ "$fails" -ge 2 ]; then
    echo "$(date -Is) $s: second cell failure in a row, stop" | tee -a "$OUT/runs.txt"; exit 1
  fi
  while read -r ctl status; do
    [ -n "$ctl" ] || continue
    echo "$(date -Is) $s: $ctl failed its first 3 legs with $status" | tee -a "$OUT/runs.txt"
    if [ "$ctl" = FollowPathGoal ]; then echo "RPP failed its first 3 legs: stop" | tee -a "$OUT/runs.txt"; exit 1; fi
    CTLS=$(echo " $CTLS " | sed "s/ $ctl / /; s/^ *//; s/ *$//")
    echo "$(date -Is) dropping $ctl from the next scenarios (early stop rule)" | tee -a "$OUT/runs.txt"
  done < <(same_fail "$OUT/$s/legs")
  export CTLS
done
exit $rc
