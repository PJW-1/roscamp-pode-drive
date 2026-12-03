#!/usr/bin/env bash
# 12-03 학원 PC 판 분석(bag은 읽기만 한다). 사용: analysis_1203.sh [a|b|all]
#   a: 충돌 검사 켠 참고 판(c1 세 로봇 모두, d1~d4 청소 로봇만) -> ref_cc.jsonl, analysis_cc.jsonl
#   b: 기준 2 원인 가르기 6판 -> stub_split.jsonl, stub_split_e1s.jsonl, analysis_b.jsonl, cause_b.jsonl, zero_b.jsonl,
#      fw_corr.jsonl(FollowWall이 건 보정, 11.8.15)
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
fail=0
# 분석 하나: 실패하면 적어 두고, 끝에 표를 만들지 않는다
step() {  # $1 = 이름, 나머지 = 명령
  name=$1; shift
  "$@" || { echo "FAILED: $name"; fail=1; }
}
have() { out=""; for r in "$@"; do [ -d "$R/$r/bag" ] && out="$out $R/$r"; done; echo "$out"; }
if [ "$what" = a ] || [ "$what" = all ]; then
  runs=$(have c1_ref_person_cc d1_ref_person_cleaner_cc d2_ref_person_cleaner_cc d3_lap_cleaner_cc d4_lap_cleaner_cc)
  rm -f "$HERE/ref_cc.jsonl" "$HERE/analysis_cc.jsonl"
  if [ -n "$runs" ]; then
    step ref_cc bash -c 'python3 "$0" "${@:3}" > "$1" 2> "$2"' "$HERE/ref_cc_check.py" "$HERE/ref_cc.jsonl" "$HERE/ref_cc.err" $runs
    step analyze_cc bash -c 'set -o pipefail; python3 "$0" "${@:3}" 2> "$2" | grep "^{" > "$1"' "$D/cleaner_fix_gz/analyze.py" "$HERE/analysis_cc.jsonl" "$HERE/analyze_cc.err" $runs
  else
    echo "no runs for group a"
  fi
fi
if [ "$what" = b ] || [ "$what" = all ]; then
  runs=$(have b1_on b2_on b3_on b4_on b5_on b6_on)
  rm -f "$HERE/stub_split.jsonl" "$HERE/stub_split_e1s.jsonl" "$HERE/analysis_b.jsonl" "$HERE/cause_b.jsonl" "$HERE/zero_b.jsonl" "$HERE/fw_corr.jsonl"
  if [ -n "$runs" ]; then
    step stub_split bash -c 'python3 "$0" "${@:3}" > "$1" 2> "$2"' "$HERE/stub_split.py" "$HERE/stub_split.jsonl" "$HERE/stub_split.err" $runs
    # 판을 본 뒤 더한 분석: edge 1 남쪽 벽 표본을 같은 방법으로 나눈다
    step stub_split_e1s bash -c 'python3 "$0" --leg "edge 1" --wall S "${@:3}" > "$1" 2> "$2"' "$HERE/stub_split.py" "$HERE/stub_split_e1s.jsonl" "$HERE/stub_split_e1s.err" $runs
    step analyze_b bash -c 'set -o pipefail; python3 "$0" "${@:3}" 2> "$2" | grep "^{" > "$1"' "$D/cleaner_fix_gz/analyze.py" "$HERE/analysis_b.jsonl" "$HERE/analyze_b.err" $runs
    step cause_b bash -c 'python3 "$0" "${@:3}" > "$1" 2> "$2"' "$D/cleaner_fix_gz2/cause.py" "$HERE/cause_b.jsonl" "$HERE/cause_b.err" $runs
    # 충돌 검사를 끈 판의 명령 0 구간(헛멈춤 (다)의 견줄 값)
    step zero_b bash -c 'python3 "$0" "${@:3}" > "$1" 2> "$2"' "$HERE/ref_cc_check.py" "$HERE/zero_b.jsonl" "$HERE/zero_b.err" $runs
    # FollowWall이 건 보정과 거부 사유(판을 본 뒤 더한 분석, 11.8.15)
    step fw_corr bash -c 'python3 "$0" "${@:3}" > "$1" 2> "$2"' "$HERE/fw_corr_check.py" "$HERE/fw_corr.jsonl" "$HERE/fw_corr.err" $runs
  else
    echo "no runs for group b"
  fi
fi
cp "$R/rtf_runs.txt" "$HERE/rtf_runs.txt" 2>/dev/null
if [ "$fail" = 1 ]; then
  rm -f "$HERE/tables.md"
  echo "analysis failed; tables.md not written"; exit 1
fi
python3 "$HERE/tables.py" > "$HERE/tables.md" 2> "$HERE/tables.err" || { echo "FAILED: tables"; exit 1; }
wc -c "$HERE"/*.jsonl "$HERE"/*.err 2>/dev/null | tail -20
