#!/usr/bin/env bash
# 12-03 학원 PC 판 분석(bag은 읽기만 한다). 사용: analysis_1203.sh [a|b|all]
#   a: 충돌 검사 켠 참고 판 4개 -> ref_cc.jsonl, analysis_cc.jsonl
#   b: 기준 2 원인 가르기 6판 -> stub_split.jsonl, analysis_b.jsonl, cause_b.jsonl, zero_b.jsonl
# 표는 tables.py가 이 폴더의 jsonl로 만든다(tables.md).
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
W=/home/ane/ros2camp/wt/fw-c2c4-1203
D=$W/results/2026-12-01
R=/home/ane/gz_runs/fw_c2c4_1203
B=/home/ane/gg_build/fw-c2c4-1203
source /opt/ros/jazzy/setup.bash
source "$HOME/pinky_pro/install/local_setup.bash"
source "$HOME/ros2_ws/install/local_setup.bash"
source "$B/install/local_setup.bash"
set -u
what=${1:-all}
have() { out=""; for r in "$@"; do [ -d "$R/$r/bag" ] && out="$out $R/$r"; done; echo "$out"; }
if [ "$what" = a ] || [ "$what" = all ]; then
  runs=$(have c1_ref_person_cc c2_ref_person_cc c3_lap_cc c4_lap_cc)
  if [ -n "$runs" ]; then
    python3 "$HERE/ref_cc_check.py" $runs > "$HERE/ref_cc.jsonl" 2> "$HERE/ref_cc.err"
    python3 "$D/cleaner_fix_gz/analyze.py" $runs 2> "$HERE/analyze_cc.err" | grep '^{' > "$HERE/analysis_cc.jsonl"
  fi
fi
if [ "$what" = b ] || [ "$what" = all ]; then
  runs=$(have b1_on b2_on b3_on b4_on b5_on b6_on)
  if [ -n "$runs" ]; then
    python3 "$HERE/stub_split.py" $runs > "$HERE/stub_split.jsonl" 2> "$HERE/stub_split.err"
    python3 "$D/cleaner_fix_gz/analyze.py" $runs 2> "$HERE/analyze_b.err" | grep '^{' > "$HERE/analysis_b.jsonl"
    python3 "$D/cleaner_fix_gz2/cause.py" $runs > "$HERE/cause_b.jsonl" 2> "$HERE/cause_b.err"
    # 충돌 검사를 끈 판의 명령 0 구간(헛멈춤 (다)의 견줄 값)
    python3 "$HERE/ref_cc_check.py" $runs > "$HERE/zero_b.jsonl" 2> "$HERE/zero_b.err"
  fi
fi
cp "$R/rtf_runs.txt" "$HERE/rtf_runs.txt" 2>/dev/null
python3 "$HERE/tables.py" > "$HERE/tables.md" 2> "$HERE/tables.err"
wc -c "$HERE"/*.jsonl "$HERE"/*.err 2>/dev/null | tail -20
