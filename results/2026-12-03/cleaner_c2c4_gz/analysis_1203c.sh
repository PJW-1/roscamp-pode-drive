#!/usr/bin/env bash
# 12-03 "한 번만 고쳐 보기" 판 분석(11.8.16, bag은 읽기만 한다). 사용: analysis_1203c.sh
#   g1~g6(corner), h1~h6(front corner), a1~a6(amcl), f1~f6(front)를 b 판과 같은 스크립트 · 같은 인자로 돈다. 결과는 try1/<묶음>_*.jsonl, 표는 try1/tables.md.
#   집 PC에서는 W · B · R을 환경 변수로 바꾼다.
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
W=${W:-$(cd "$HERE/../../.." && pwd)}
D=$W/results/2026-12-01
R=${R:-$HOME/gz_runs/fw_c2c4_1203c}
B=${B:-$HOME/gg_build/fw-c2c4-1203c}
O=$HERE/try1
source /opt/ros/jazzy/setup.bash
source "$HOME/pinky_pro/install/local_setup.bash"
source "$HOME/ros2_ws/install/local_setup.bash"
source "$B/install/local_setup.bash"
set -u
mkdir -p "$O"
fail=0
step() {  # $1 = 이름, 나머지 = 명령
  name=$1; shift
  "$@" || { echo "FAILED: $name"; fail=1; }
}
for g in g h a f; do
  case $g in g) tail=corner;; a) tail=amcl;; f) tail=front;; *) tail=front_corner;; esac
  runs=""
  for i in 1 2 3 4 5 6; do [ -d "$R/${g}${i}_$tail/bag" ] && runs="$runs $R/${g}${i}_$tail"; done
  rm -f "$O/${g}"_*.jsonl "$O/${g}"_*.err
  [ -n "$runs" ] || { echo "no runs for group $g"; continue; }
  step ${g}_analyze bash -c 'set -o pipefail; python3 "$0" "${@:3}" 2> "$2" | grep "^{" > "$1"' "$D/cleaner_fix_gz/analyze.py" "$O/${g}_analysis.jsonl" "$O/${g}_analyze.err" $runs
  step ${g}_stub_split bash -c 'python3 "$0" "${@:3}" > "$1" 2> "$2"' "$HERE/stub_split.py" "$O/${g}_stub_split.jsonl" "$O/${g}_stub_split.err" $runs
  step ${g}_stub_split_e1s bash -c 'python3 "$0" --leg "edge 1" --wall S "${@:3}" > "$1" 2> "$2"' "$HERE/stub_split.py" "$O/${g}_stub_split_e1s.jsonl" "$O/${g}_stub_split_e1s.err" $runs
  step ${g}_cause bash -c 'python3 "$0" "${@:3}" > "$1" 2> "$2"' "$D/cleaner_fix_gz2/cause.py" "$O/${g}_cause.jsonl" "$O/${g}_cause.err" $runs
  step ${g}_fw_corr bash -c 'python3 "$0" "${@:3}" > "$1" 2> "$2"' "$HERE/fw_corr_check.py" "$O/${g}_fw_corr.jsonl" "$O/${g}_fw_corr.err" $runs
  step ${g}_amcl bash -c 'python3 "$0" "${@:3}" > "$1" 2> "$2"' "$HERE/amcl_check.py" "$O/${g}_amcl.jsonl" "$O/${g}_amcl.err" $runs
  step ${g}_front bash -c 'python3 "$0" "${@:3}" > "$1" 2> "$2"' "$HERE/front_check.py" "$O/${g}_front.jsonl" "$O/${g}_front.err" $runs
done
cp "$R/rtf_runs.txt" "$O/rtf_runs.txt" 2>/dev/null
cp "$R"/code_*.txt "$O/" 2>/dev/null
if [ "$fail" = 1 ]; then
  rm -f "$O/tables.md"
  echo "analysis failed; tables.md not written"; exit 1
fi
python3 "$HERE/tables_c.py" > "$O/tables.md" 2> "$O/tables.err" || { echo "FAILED: tables"; exit 1; }
wc -c "$O"/*.jsonl "$O"/*.err 2>/dev/null | tail -30
