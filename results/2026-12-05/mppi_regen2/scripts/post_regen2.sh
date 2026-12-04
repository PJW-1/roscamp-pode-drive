#!/usr/bin/env bash
# 잡음 다시 뽑기 재비교 칸 분석: regen2_analyze.py 표와 판정 → e3_stall_table.py 멈춤 표 → 칸 기록 복사.
#   bash post_regen2.sh           # 결과: results/2026-12-05/mppi_regen2/sim/(summary.md · summary.json · legs_seen.csv · cells/ · stall/)
# 환경 변수는 run_regen2.sh와 같다(R2_ENV, R2_INSTALL, R2_ROOT). 칸 폴더는 바꾸지 않는다.
# R2_OUT: 분석 결과 폴더(기본 저장소 results/2026-12-05/mppi_regen2/sim)
# e3_stall_table.py는 12-04 regen 폴더의 것을 그대로 부른다(바꾸지 않음).
set -u
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
REPO=$(cd "$HERE/../../../.." && pwd)
R2_ENV=${R2_ENV:-/mnt/c/Users/pjw/AppData/Local/Temp/claude/95f025f67f393570/ed85ca25-6e98-4e0c-9dea-520ff81b1351/scratchpad/env.sh}
R2_INSTALL=${R2_INSTALL:-$HOME/gg_build/w5_regen2/install}
R2_ROOT=${R2_ROOT:-$HOME/gz_runs/mppi_regen2_2026-12-05}
OUT=${R2_OUT:-$REPO/results/2026-12-05/mppi_regen2/sim}
unset GIT_DIR GIT_WORK_TREE
set +u
source "$R2_ENV"
source "$R2_INSTALL/local_setup.bash"
set -u
mkdir -p "$OUT/cells" "$OUT/stall"
for d in "$R2_ROOT"/sim/R2_* "$R2_ROOT"/smoke/R2_*; do
  [ -d "$d" ] || continue
  c=$(basename "$d"); mkdir -p "$OUT/cells/$c"
  for f in cell.txt runs.txt params.txt valid_*.json bag_reindex.txt; do [ -f "$d/$f" ] && cp "$d/$f" "$OUT/cells/$c/"; done
done
cp "$R2_ROOT"/rtf_*.txt "$R2_ROOT/commits.txt" "$OUT/" 2>/dev/null
# 칸마다 bag 끝(sim 시각)이 마지막 구간 끝보다 뒤인지(기록기가 kill -9로 끝나 reindex한 칸도 구간 자료가 다 들어 있는지)
: > "$OUT/bag_cover.txt"
for d in "$R2_ROOT"/sim/R2_* "$R2_ROOT"/smoke/R2_*; do
  [ -d "$d" ] || continue
  scen=$(awk 'NR==1{for(i=1;i<=NF;i++) if($i=="scenario") print $(i+1)}' "$d/cell.txt")
  end=$(ros2 bag info "$d/$scen/bag" 2>/dev/null | sed -n 's/^End:.*(\([0-9.]*\))$/\1/p')
  last=$(python3 -c "import glob, json, sys; print(max(json.load(open(f))['t_end'] for f in glob.glob(sys.argv[1] + '/legs/*.json')))" "$d")
  re=$([ -f "$d/bag_reindex.txt" ] && echo reindexed || echo closed)
  ok=$(python3 -c "import sys; print('ok' if sys.argv[1] and float(sys.argv[1]) >= float(sys.argv[2]) else 'SHORT')" "${end:-}" "$last")
  echo "$(basename "$d") bag_end ${end:-none} last_leg_end $last $re $ok" >> "$OUT/bag_cover.txt"
done
python3 -B "$HERE/regen2_analyze.py" --root "$R2_ROOT/sim" --out "$OUT" > "$OUT/analyze.out" 2>&1
echo "regen2_analyze exit $?"
cells=$(cd "$R2_ROOT/sim" && ls -d R2_* | tr '\n' ' ')
D=$REPO/docs/mppi_sim_tune_2026-12-02
python3 -B "$REPO/results/2026-12-04/mppi_regen/scripts/e3_stall_table.py" --root "$R2_ROOT/sim" --cells $cells \
  --world "$REPO/sim/fleet_gz_sim/worlds/arena_v7.sdf" \
  --scen oe3=$D/oe3.yaml e3_box=$D/e3_box.yaml --out "$OUT/stall/stall_table.json" > "$OUT/stall/stall_table.txt" 2>&1
echo "e3_stall_table exit $?"
sed -n '/## (가)/,/## controller/p' "$OUT/summary.md"
