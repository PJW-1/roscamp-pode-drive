#!/usr/bin/env bash
# central 묶음 다시 재기(판 환경 무효 처리, 기록 2절). pc/central 시험은 도메인 57 ~ 66을 코드에 고정해,
# 합친 트리와 main을 같이 돈 전체 판에서 두 트리의 central 노드가 서로 섞였다(01:13:50 ~ 01:14:07 겹침).
# 이 스크립트는 그 트리의 central 묶음만 혼자 돌아(다른 시험이 없을 때, 두 고정 도메인 잠금 안) 전체 판 자리에 넣는다.
# 원래 결과(central.xml · central.log · summary 줄)는 <트리>/out_invalid/에 그대로 옮겨 둔다.
# 사용: central_alone.sh <main|merged>   (무거운 실행 잠금 안에서)
T=$1
case $T in main) DOM=61 ;; merged) DOM=63 ;; *) echo "bad tree"; exit 2 ;; esac
B=$HOME/gg_build/s1210
SRC=$B/$T/src OUT=$B/$T/out INV=$B/$T/out_invalid
[ -f "$OUT/central.xml" ] || { echo "no full-run central.xml"; exit 2; }
[ -e "$INV/central.xml" ] && { echo "already moved"; exit 2; }
mkdir -p "$INV"
mv "$OUT/central.xml" "$OUT/central.log" "$INV/"
grep '^central rc=' "$OUT/summary.txt" > "$INV/summary_line.txt"
# shellcheck disable=SC1091
source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh
# shellcheck disable=SC1090
source "$SRC/install/setup.bash"
export ROS_DOMAIN_ID=$DOM ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST PYTHONDONTWRITEBYTECODE=1
cd "$SRC/pc/central" || exit 3
date -Is > "$INV/alone_start.txt"
flock "$HOME/.fleet_manager_tests.lock" flock "$HOME/.s1210_pinned.lock" \
  timeout -k 30 1800 nice -n 10 python3 -m pytest -q -p no:cacheprovider -o junit_family=xunit2 \
  "--junitxml=$OUT/central.xml" test > "$OUT/central.log" 2>&1
rc=$?
line="central rc=$rc $(grep -E '(passed|failed|error|no tests ran)' "$OUT/central.log" | tail -1)"
sed -i "s|^central rc=.*|$line|" "$OUT/summary.txt"
echo "$T $line" | tee -a "$B/central_alone.txt"
