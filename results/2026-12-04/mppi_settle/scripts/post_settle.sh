#!/usr/bin/env bash
# 넘김 정착 칸 분석: 칸마다 유효 조건(g_valid.py, G · G_settle) → settle_analyze.py 표와 판정(넘김 꼴은 칸 bag에서).
#   bash post_settle.sh            # 결과: results/2026-12-04/mppi_settle/sim/(summary.md · summary.json · <칸>/)
# 환경 변수는 run_settle.sh와 같다(ST_ENV, ST_BUILD, ST_INSTALL, ST_ROOT). 칸 폴더는 바꾸지 않는다.
# ST_OUT: 분석 결과 폴더(기본 저장소 results/2026-12-04/mppi_settle/sim)
set -u
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
REPO=$(cd "$HERE/../../../.." && pwd)
ST_ENV=${ST_ENV:-/mnt/c/Users/pjw/AppData/Local/Temp/claude/95f025f67f393570/ed85ca25-6e98-4e0c-9dea-520ff81b1351/scratchpad/env.sh}
ST_BUILD=${ST_BUILD:-$HOME/gg_build/n5_settle}
ST_INSTALL=${ST_INSTALL:-$ST_BUILD/install}
ST_ROOT=${ST_ROOT:-$HOME/gz_runs/mppi_settle_2026-12-04}
unset GIT_DIR GIT_WORK_TREE
set +u
source "$ST_ENV"
source "$ST_INSTALL/local_setup.bash"
set -u
G0B6=$REPO/results/2026-12-03/mppi_0b6/sim
OUT=${ST_OUT:-$REPO/results/2026-12-04/mppi_settle/sim}
DC="FollowPathMPPI_G FollowPathMPPI_G_settle"
for pair in ST_oe3:oe3 ST_e3box:e3_box; do
  cell=${pair%%:*}; scen=${pair##*:}
  [ -d "$ST_ROOT/sim/$cell/$scen" ] || { echo "$cell: no run, skip"; continue; }
  mkdir -p "$OUT/$cell"
  for name in $DC; do
    python3 "$G0B6/g_valid.py" --run "$ST_ROOT/sim/$cell/$scen" --name $name --others $DC > "$OUT/$cell/valid_$name.json"
    echo "$cell valid $name exit $?"
  done
  for f in cell.txt runs.txt; do cp "$ST_ROOT/sim/$cell/$f" "$OUT/$cell/" 2>/dev/null; done
  r1=$ST_ROOT/sim/${cell}_r1
  if [ -d "$r1" ]; then
    cp "$r1/runs.txt" "$OUT/$cell/r1_runs.txt"
    cp "$r1/cell.txt" "$OUT/$cell/r1_cell.txt"
    # 보충 칸: odom 간격은 어떤 controller를 돌렸든 보고, 지연 보상 controller는 돌린 것만 본다
    python3 "$G0B6/g_valid.py" --run "$r1/$scen" --name FollowPathMPPI_G --others > "$OUT/$cell/valid_r1_odom.json"
    for name in $DC; do
      head -1 "$r1/cell.txt" | grep -qw "$name" || continue
      python3 "$G0B6/g_valid.py" --run "$r1/$scen" --name $name --others > "$OUT/$cell/valid_r1_$name.json"
      echo "${cell}_r1 valid $name exit $?"
    done
  fi
done
cp "$ST_ROOT/commits.txt" "$OUT/" 2>/dev/null
python3 -B "$HERE/settle_analyze.py" --root "$ST_ROOT/sim" --out "$OUT" > "$OUT/analyze.out" 2>&1
echo "settle_analyze exit $?"
tail -40 "$OUT/analyze.out"
