for spec in "integ_1214b_hold/h4/1_on 224 232" "integ_1214b_hold/h4/2_on 225 232" "integ_1214b_hold/h4/2_on 64 68"; do
  set -- $spec; R=$HOME/gz_runs/r1214/$1
  echo "== $1 $2-$3"
  awk -F, -v a=$2 -v b=$3 'NR>1 && $1>=a && $1<=b' $R/robots.csv | awk -F, '{k=$2; if (!(k in s)) {s[k]=1; printf "%s %s (%.3f, %.3f) %s\n", $1, $2, $3, $4, $5}}'
  python3 - $R/fleet_record.jsonl $2 $3 <<'PY'
import json, sys
lo, hi = float(sys.argv[2]) - 8, float(sys.argv[3])
for l in open(sys.argv[1]):
    d = json.loads(l)
    if d.get("code") and lo <= float(d.get("t", 0)) <= hi and (d.get("robot") == "pode3" or d["code"].startswith("ZONE")):
        print(f'  {d["t"]:7.1f} {d.get("robot",""):6} {d["code"]:16} {d.get("detail","")[:120]}')
PY
done
