#!/usr/bin/env bash
# Smac padding Gazebo 칸(docs/smac_padding_criteria_2026-12-04.md 4절). nav_bench, headless, 도메인 77.
# 기본은 명령만 찍는다(DRY=1). 실제로 돌리려면:
#   DRY=0 bash results/2026-12-04/smac_padding/gz/run_pad_cells.sh
# 환경 변수:
#   INSTALL    이 브랜치를 빌드한 install(기본 ~/gg_build/smac-pad/install)
#   OUT_ROOT   원자료 폴더(기본 ~/gz_runs/smac_padding_2026-12-04)
#   PADDING    S 칸 global costmap footprint_padding(기본 0.02, 기준 문서 값. 바꾸면 이 기준의 판이 아니다)
#   MAX_EXTRA  (장면, 계획기)마다 보충 칸 최대 횟수(기본 3)
# 잠금 ~/ros2camp/.heavy_run.lock은 nav_bench run_bench.sh가 칸마다 잡고 놓는다.
# 칸마다 실시간 비를 적고, 장면의 ABBA 네 칸 뒤 유효 판(rtf 0.95 이상 확인)이 10판에 모자라면 그만큼 보충 칸을 돈다.
set -u
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
REPO=$(cd "$HERE/../../../.." && pwd)
DRY=${DRY:-1}
INSTALL=${INSTALL:-$HOME/gg_build/smac-pad/install}
OUT_ROOT=${OUT_ROOT:-$HOME/gz_runs/smac_padding_2026-12-04}
PADDING=${PADDING:-0.02}
MAX_EXTRA=${MAX_EXTRA:-3}
LOCK=$HOME/ros2camp/.heavy_run.lock
DOMAIN=77
RUNS=10
STAGE1=$REPO/results/2026-12-04/smac_lattice/gz
BENCH=${NAV_BENCH:-$REPO/tools/nav_bench/run_bench.sh}  # 시험용으로만 바꾼다
JUDGE=$REPO/tools/nav_bench/smac_pad_cells.py
ROOT=$OUT_ROOT/cells
# 장면 이름과 설정 파일
SCENES=("f_cart $STAGE1/corridor.yaml" "hall_cart $STAGE1/corridor.yaml" "e3_box $STAGE1/e3.yaml"
        "e2_dock $HERE/e2_dock.yaml" "e3_dock $HERE/e3_dock.yaml")

setup() {
  [ "$DRY" = 0 ] || return 0
  set +u
  source /opt/ros/jazzy/setup.bash
  source "$INSTALL/setup.bash" || { echo "no install at $INSTALL"; exit 1; }
  set -u
  ros2 pkg prefix nav2_smac_planner > /dev/null || { echo "nav2_smac_planner missing"; exit 1; }
  # padding 인자가 없는 옛 install이면 S 칸이 Gazebo를 띄우기 전에 멈추지만, 미리 막는다
  grep -q smac_footprint_padding "$(ros2 pkg prefix pode_nav_config)/share/pode_nav_config/launch/nav2.launch.py" \
    || { echo "install $INSTALL has no smac_footprint_padding (rebuild this branch)"; exit 1; }
  # 앞 실행의 칸이 남아 있으면 판과 되돌아가기 기록이 섞인다: 새 OUT_ROOT로 돌린다
  if [ -n "$(ls -A "$ROOT" 2>/dev/null)" ]; then
    echo "already has cells: $ROOT (use a new OUT_ROOT)"; exit 2
  fi
  mkdir -p "$ROOT"
  { echo "start $(date -Is) repo $(git -C "$REPO" rev-parse --short HEAD) install $INSTALL padding $PADDING domain $DOMAIN"; } \
    >> "$OUT_ROOT/runs.txt"
}

# 칸 하나: run_bench.sh가 잠금을 잡고 Gazebo 한 대에서 repeats판을 돈다. 칸 이름 = <장면>_<N|S>_<a|b|c1..>
cell() {  # scene config planner tag repeats
  local scene=$1 config=$2 planner=$3 tag=$4 repeats=$5 args
  if [ "$planner" = S ]; then
    args="nav_smac_lattice:=true nav_smac_padding:=$PADDING"
  else
    args="nav_smac_lattice:=false"
  fi
  local cmd=(env BENCH_DOMAIN=$DOMAIN BENCH_LOCK="$LOCK" BENCH_CONFIG="$config"
             BENCH_CONTROLLERS=FollowPathGoal BENCH_REPEATS="$repeats" BENCH_LAUNCH_ARGS="$args"
             bash "$BENCH" "$ROOT/${scene}_${planner}_$tag" "$scene")
  echo "+ ${cmd[*]}"
  [ "$DRY" = 0 ] || return 0
  "${cmd[@]}"
  echo "${scene}_${planner}_$tag exit $? $(date -Is)" >> "$OUT_ROOT/runs.txt"
}

valid() {  # scene planner -> 유효 판 수
  python3 "$JUDGE" count --root "$ROOT" --scene "$1" --planner "$2"
}

note_rtf() {  # scene planner tag
  [ "$DRY" = 0 ] || return 0
  local legs=$ROOT/${1}_${2}_$3/legs
  python3 - "$legs" >> "$OUT_ROOT/rtf.txt" <<'EOF'
import json, sys
from pathlib import Path
legs = Path(sys.argv[1])
vals = []
for p in sorted(legs.glob("*.json")):
    r = json.loads(p.read_text())
    vals.append(round((r["t_end"] - r["t_start"]) / r["wall_s"], 4) if r.get("wall_s") else None)
print(legs.parent.name, "rtf", vals)
EOF
}

# 장면마다 N 5 -> S 5 -> S 5 -> N 5(ABBA), 그다음 모자란 판 보충
scene_cells() {  # scene config
  local scene=$1 config=$2 p tag k have
  for spec in "N a" "S a" "S b" "N b"; do
    set -- $spec
    cell "$scene" "$config" "$1" "$2" 5
    note_rtf "$scene" "$1" "$2"
  done
  for p in N S; do
    for k in $(seq "$MAX_EXTRA"); do
      if [ "$DRY" != 0 ]; then
        echo "+ (보충) n=\$(python3 $JUDGE count --root $ROOT --scene $scene --planner $p);" \
             "n < $RUNS 이면 ${scene}_${p}_c$k 칸을 $RUNS-n판"
        break
      fi
      have=$(valid "$scene" "$p")
      echo "$scene $p valid $have/$RUNS $(date -Is)" >> "$OUT_ROOT/runs.txt"
      [ "$have" -ge "$RUNS" ] && break
      cell "$scene" "$config" "$p" "c$k" $((RUNS - have))
      note_rtf "$scene" "$p" "c$k"
    done
  done
}

setup
for spec in "${SCENES[@]}"; do
  set -- $spec
  scene_cells "$1" "$2"
done
echo "+ python3 $JUDGE judge --root $ROOT --out $OUT_ROOT/judge"
if [ "$DRY" = 0 ]; then
  python3 "$JUDGE" judge --root "$ROOT" --out "$OUT_ROOT/judge" | tee "$OUT_ROOT/judge.txt"
  echo "end $(date -Is)" >> "$OUT_ROOT/runs.txt"
fi
