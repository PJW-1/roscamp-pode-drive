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
  r1=$NS_ROOT/sim/${cell}_r1
  if [ -d "$r1" ]; then
    cp "$r1/runs.txt" "$OUT/$cell/r1_runs.txt"
    cp "$r1/cell.txt" "$OUT/$cell/r1_cell.txt"
    # 보충 칸에 돌린 지연 보상 controller도 유효 조건을 따로 본다(L1_noshim은 noshim_analyze.py가 로그로 본다)
    # odom 간격은 어떤 controller를 돌렸든 본다(요약 줄 항목은 쓰지 않는다)
    python3 "$G0B6/g_valid.py" --run "$r1/$scen" --name FollowPathMPPI_G_noshim --others > "$OUT/$cell/valid_r1_odom.json"
    for name in FollowPathMPPI_G FollowPathMPPI_G_noshim; do
      head -1 "$r1/cell.txt" | grep -qw "$name" || continue
      python3 "$G0B6/g_valid.py" --run "$r1/$scen" --name $name --others > "$OUT/$cell/valid_r1_$name.json"
      echo "${cell}_r1 valid $name exit $?"
    done
  fi
done
python3 -B "$A/noshim_analyze.py" --root "$NS_ROOT/sim" --out "$OUT" > "$OUT/analyze.out" 2>&1
echo "noshim_analyze exit $?"
tail -40 "$OUT/analyze.out"
