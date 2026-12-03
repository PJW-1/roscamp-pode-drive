#!/usr/bin/env bash
# RotationShim 없는 G 칸 분석: 칸마다 유효 조건(g_valid.py, G · G_noshim) → noshim_analyze.py 표와 판정.
#   bash post_noshim.sh            # 결과: results/2026-12-03/mppi_noshim/sim/(summary.md · summary.json · <칸>/)
# 환경 변수는 run_noshim.sh와 같다(NS_ENV, NS_INSTALL, NS_ROOT). 칸 폴더는 바꾸지 않는다.
set -u
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
REPO=$(cd "$HERE/../../../.." && pwd)
NS_ENV=${NS_ENV:-/mnt/c/Users/pjw/AppData/Local/Temp/claude/95f025f67f393570/ed85ca25-6e98-4e0c-9dea-520ff81b1351/scratchpad/env.sh}
NS_INSTALL=${NS_INSTALL:-$HOME/gg_build/n4_noshim/install}
NS_ROOT=${NS_ROOT:-$HOME/gz_runs/mppi_noshim_2026-12-03}
set +u
source "$NS_ENV"
source "$NS_INSTALL/local_setup.bash"
set -u
A=$REPO/results/2026-12-03/mppi_noshim
G0B6=$REPO/results/2026-12-03/mppi_0b6/sim
OUT=$A/sim
for pair in NS_oe3:oe3 NS_e3box:e3_box; do
  cell=${pair%%:*}; scen=${pair##*:}
  [ -d "$NS_ROOT/sim/$cell/$scen" ] || { echo "$cell: no run, skip"; continue; }
  mkdir -p "$OUT/$cell"
  for name in FollowPathMPPI_G FollowPathMPPI_G_noshim; do
    python3 "$G0B6/g_valid.py" --run "$NS_ROOT/sim/$cell/$scen" --name $name \
      --others FollowPathMPPI_G FollowPathMPPI_G_noshim FollowPathMPPI_L1_noshim > "$OUT/$cell/valid_$name.json"
    echo "$cell valid $name exit $?"
  done
  for f in cell.txt runs.txt; do cp "$NS_ROOT/sim/$cell/$f" "$OUT/$cell/" 2>/dev/null; done
  [ -d "$NS_ROOT/sim/${cell}_r1" ] && cp "$NS_ROOT/sim/${cell}_r1/runs.txt" "$OUT/$cell/r1_runs.txt"
done
python3 -B "$A/noshim_analyze.py" --root "$NS_ROOT/sim" --out "$OUT" > "$OUT/analyze.out" 2>&1
echo "noshim_analyze exit $?"
tail -40 "$OUT/analyze.out"
