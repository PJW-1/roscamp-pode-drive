#!/usr/bin/env bash
# 후진 금지 칸 분석: 칸마다 유효 조건(g_valid.py, G · G_fwd) → fwd_analyze.py 표와 판정(넘김 꼴은 칸 bag에서).
#   bash post_fwd.sh            # 결과: results/2026-12-04/mppi_fwd/sim/(summary.md · summary.json · <칸>/)
# 환경 변수는 run_fwd.sh와 같다(FW_INSTALL, FW_ROOT). 칸 폴더는 바꾸지 않는다.
# FW_OUT: 분석 결과 폴더(기본 저장소 results/2026-12-04/mppi_fwd/sim)
set -u
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
REPO=$(cd "$HERE/../../../.." && pwd)
FW_INSTALL=${FW_INSTALL:-$REPO/install}
FW_ROOT=${FW_ROOT:-$HOME/ros2camp/podedrive_ws/mppi_fwd_2026-12-04}
unset GIT_DIR GIT_WORK_TREE
set +u
source /opt/ros/jazzy/setup.bash
source "$HOME/pinky_deps_ws/install/setup.bash"
source "$FW_INSTALL/local_setup.bash"
set -u
G0B6=$REPO/results/2026-12-03/mppi_0b6/sim
OUT=${FW_OUT:-$REPO/results/2026-12-04/mppi_fwd/sim}
DC="FollowPathMPPI_G FollowPathMPPI_G_fwd"
for pair in FW_oe3:oe3 FW_e3box:e3_box; do
  cell=${pair%%:*}; scen=${pair##*:}
  [ -d "$FW_ROOT/sim/$cell/$scen" ] || { echo "$cell: no run, skip"; continue; }
  mkdir -p "$OUT/$cell"
  for name in $DC; do
    python3 "$G0B6/g_valid.py" --run "$FW_ROOT/sim/$cell/$scen" --name $name --others $DC > "$OUT/$cell/valid_$name.json"
    echo "$cell valid $name exit $?"
  done
  for f in cell.txt runs.txt; do cp "$FW_ROOT/sim/$cell/$f" "$OUT/$cell/" 2>/dev/null; done
  cp "$FW_ROOT/rtf_$cell"*.txt "$OUT/$cell/" 2>/dev/null
  r1=$FW_ROOT/sim/${cell}_r1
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
cp "$FW_ROOT/commits.txt" "$OUT/" 2>/dev/null
python3 -B "$HERE/fwd_analyze.py" --root "$FW_ROOT/sim" --out "$OUT" > "$OUT/analyze.out" 2>&1
echo "fwd_analyze exit $?"
tail -40 "$OUT/analyze.out"
