#!/usr/bin/env bash
# 배치가 끝난 뒤 분석(bag은 읽기만 한다). 지금 돌리지 않는다.
# 사용: analysis.sh   -> 이 폴더에 analysis.jsonl, spin_check.txt, cause.jsonl, ref_check.jsonl
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
W=/home/ane/ros2camp/wt/fw-c2c4
D=$W/results/2026-12-01
R=/home/ane/gz_runs/fw_c2c4
B=/home/ane/gg_build/fw-c2c4
source /opt/ros/jazzy/setup.bash
source "$HOME/pinky_pro/install/local_setup.bash"
source "$HOME/ros2_ws/install/local_setup.bash"
source "$B/install/local_setup.bash"
export ROS_DOMAIN_ID=77 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

# set -u는 ROS 환경 설정 뒤에 켠다(/opt/ros/jazzy/setup.bash가 정의 안 된 변수를 읽어 멈춘다, 12-03 확인)
set -u
runs=""; ons=""
for r in 1_on 2_off 3_off 4_on 5_on 6_off 7_off 8_on 9_on 10_off; do
  [ -d "$R/$r/bag" ] || continue
  runs="$runs $R/$r"
  case $r in *_on) ons="$ons $R/$r";; esac
done
refs=""
for r in 11_ref_box 12_ref_person; do [ -d "$R/$r/bag" ] && refs="$refs $R/$r"; done

# 판정 숫자(한 줄 JSON씩)
python3 "$D/cleaner_fix_gz/analyze.py" $runs 2> "$HERE/analyze.err" | grep '^{' > "$HERE/analysis.jsonl"
# 켠 판의 edge 3 제자리 돌기 구간
[ -n "$ons" ] && python3 "$D/cleaner_fix_gz3/spin_check.py" $ons > "$HERE/spin_check.txt" 2>&1
# 원인 나누기
python3 "$D/cleaner_fix_gz2/cause.py" $runs > "$HERE/cause.jsonl" 2> "$HERE/cause.err"
# 기준 2판: 사건 순서와 장애물·벽 틈
[ -n "$refs" ] && python3 "$HERE/ref_check.py" $refs > "$HERE/ref_check.jsonl" 2> "$HERE/ref_check.err"
tail -3 "$HERE/analysis.jsonl" | cut -c1-400
cat "$HERE/ref_check.jsonl" 2>/dev/null | cut -c1-1500
