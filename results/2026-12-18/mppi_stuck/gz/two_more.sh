#!/usr/bin/env bash
# 사용자 결정(12-18): 무효가 이어진 뒤 부하가 끝나면 P를 두 판만 더 돈다(p_2d 자리 2, p_3 자리 3). 무효여도 다시 돌지 않는다
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd); ROOT=${GZ_OUT:-$HOME/gz_runs/mppi1218}
source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh; source "${SRC:-$HOME/gg_build/mppi1218/src}/install/local_setup.bash" || exit 1
for pair in "p_2d 2" "p_3 3"; do
  set -- $pair; name=$1
  bash "$HERE/run.sh" "$name" "$2" p || { echo "$name: run.sh failed"; exit 1; }
  for tool in items waste; do python3 "$HERE/$tool.py" "$ROOT/$name" > "$ROOT/$name/$tool.txt" 2>&1 || echo "$name $tool failed"; done
  (cd "$ROOT/$name" && python3 "$HERE/../tools/stay.py" "$ROOT/$name" > stay.txt 2>&1) || echo "$name stay.py failed"
  echo "== $name $(python3 -c 'import json,sys; v=json.load(open(sys.argv[1])); print("valid" if v["valid"] else "invalid", v["why"], "contacts", v["contacts"], "shipped", v["shipped"], "order_s", v["order_s"])' "$ROOT/$name/verdict.json" 2>&1 | tail -1) $(date +%T)"
done
echo "two more done $(date +%T)"
