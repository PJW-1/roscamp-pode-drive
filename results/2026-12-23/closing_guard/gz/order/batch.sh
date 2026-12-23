#!/usr/bin/env bash
# 단계 4(README 2.4) 주문 판 9판: 칸 차례 끔 → 멈춤 → 비키기 → 멈춤 → 비키기 → 끔 → 비키기 → 끔 → 멈춤(칸마다 3판, 자리마다 한 번씩
# 앞에 섬), 상자 자리 1, 창 없이. 무효면 같은 칸으로 두 번까지 다시 돈다(바탕 real1217_gz/batch.sh와 같음).
# 조기 종료(README 2.4): 한 칸의 앞 2 유효판이 같은 까닭으로 실패하면 그 칸의 남은 판을 건너뛰고 runs.txt에 적는다(CG_EARLY_STOP=0이면 끔).
# 사용(WSL): bash batch.sh    환경 값은 run.sh와 같다(SRC, GZ_OUT, CG_DOMAIN ...)
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd); ROOT=${GZ_OUT:-$HOME/gz_runs/closing_guard_1223/order}
source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh; source "${SRC:-$HOME/gg_build/closing_guard_1223/src}/install/local_setup.bash" || exit 1  # items.py · waste.py가 쓴다
mkdir -p "$ROOT"
ORDER="off stop dodge stop dodge off dodge off stop"
declare -A seen skipped
for arm in $ORDER; do
  if [ -n "${skipped[$arm]:-}" ]; then echo "== $arm skipped (early stop: ${skipped[$arm]})" | tee -a "$ROOT/runs.txt"; continue; fi
  seen[$arm]=$(( ${seen[$arm]:-0} + 1 ))
  for again in "" b c; do
    name=cg_${arm}_${seen[$arm]}$again
    bash "$HERE/run.sh" "$name" 1 "$arm" || { echo "$name: run.sh failed"; exit 1; }
    for tool in items waste; do python3 "$HERE/$tool.py" "$ROOT/$name" > "$ROOT/$name/$tool.txt" 2>&1 || { echo "$tool failed:"; tail -3 "$ROOT/$name/$tool.txt"; }; done
    valid=$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1])).get("valid"))' "$ROOT/$name/verdict.json" 2>/dev/null)
    echo "== $name valid $valid $(date +%T)"
    [ "$valid" = True ] && break
    [ "$again" = c ] && { echo "invalid three times: stopped"; exit 0; }
  done
  if [ "${CG_EARLY_STOP:-1}" = 1 ] && why=$(python3 "$HERE/arms.py" "$ROOT" --early "$arm"); then
    skipped[$arm]=$why; echo "== early stop $arm: first two valid runs failed with $why" | tee -a "$ROOT/runs.txt"
  fi
done
python3 "$HERE/arms.py" "$ROOT" | tee "$ROOT/arms.txt"
echo "batch done $(date +%T)"
