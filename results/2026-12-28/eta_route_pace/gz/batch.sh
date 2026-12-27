#!/usr/bin/env bash
# 끔 · 켬을 번갈아 세 판씩: batch.sh  무효 판은 이름 뒤에 b, c를 붙여 두 번까지 다시 돈다. 판정에 못 미쳐도 멈추지 않는다. 끝에 compare.md를 쓴다
# 이미 verdict.json이 있는 판은 건너뛴다(멈춘 묶음을 이어 돌 때)
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd); export GZ_OUT=${GZ_OUT:-$HOME/gz_runs/eta_route_pace_1228}
mkdir -p "$GZ_OUT"
line() {  # 한 줄 요약. 유효하면 0
  python3 - "$GZ_OUT/$1" <<'PY'
import json, sys
from pathlib import Path
f = Path(sys.argv[1])
if not (f / "verdict.json").exists():
    sys.exit(f"== {f.name} INVALID no verdict (see run.log, judge.txt)")
v = json.loads((f / "verdict.json").read_text(encoding="utf-8"))
print(f"== {f.name} {'valid' if v['valid'] else 'INVALID ' + str(v['why'])} shipped {v['shipped']}/6 robot contacts {v['robot_contacts']} "
      f"thing contacts {v['thing_contacts']} isolated {v['isolated']} per min {v['orders_per_min']} order {v['order_mean_s']} s wait {v['wait_s']} s")
sys.exit(not v["valid"])
PY
}
for k in 1 2 3; do
  for cell in off on; do
    for again in "" b c; do
      name=${cell}_$k$again
      # 앞 판이 채운 WSL 페이지 캐시를 비운다(비밀번호 없이, narrow_gap_costmap gz_guard.sh와 같은 방법). 안 되면 그냥 간다
      timeout 30 /mnt/c/Windows/System32/wsl.exe -d "$WSL_DISTRO_NAME" -u root -e sh -c 'sync; echo 1 > /proc/sys/vm/drop_caches' > /dev/null 2>&1 < /dev/null
      code=0
      [ -e "$GZ_OUT/$name/verdict.json" ] || { RUN_NAME=$name bash "$HERE/run.sh" "$cell" "$k" > "$GZ_OUT/$name.run.log" 2>&1 < /dev/null; code=$?; }
      line "$name" 2>&1 && break
      echo "   $name: run.sh exit $code, $(date +%T)"
    done
  done
done
python3 "$HERE/compare.py" "$GZ_OUT" | tee "$GZ_OUT/compare.md"
echo "batch done $(date +%T)"
