#!/usr/bin/env bash
# 사용자 결정(12-18) 두 판 더의 둘째: p_3(자리 3). p_2d는 셸이 멈춘 뒤 손으로 마무리했다(README 4절)
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd); ROOT=${GZ_OUT:-$HOME/gz_runs/mppi1218}
source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh; source "${SRC:-$HOME/gg_build/mppi1218/src}/install/local_setup.bash" || exit 1
read -r load n < <(bash "$HERE/quiet.sh"); echo "before p_3: load $load others $n"
bash "$HERE/run.sh" p_3 3 p || { echo "p_3: run.sh failed"; exit 1; }
for tool in items waste; do python3 "$HERE/$tool.py" "$ROOT/p_3" > "$ROOT/p_3/$tool.txt" 2>&1 || echo "p_3 $tool failed"; done
(cd "$ROOT/p_3" && python3 "$HERE/../tools/stay.py" "$ROOT/p_3" > stay.txt 2>&1) || echo "p_3 stay.py failed"
echo "== p_3 $(tail -n 1 "$ROOT/p_3/judge.txt" | cut -c1-300) $(date +%T)"
