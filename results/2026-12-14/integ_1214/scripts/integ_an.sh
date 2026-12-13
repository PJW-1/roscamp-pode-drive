# 판 하나 요약: 사용 bash integ_an.sh <판 폴더>
source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh
source $HOME/gg_build/r1214/release/src/install/setup.bash
D=/mnt/c/Users/pjw/AppData/Local/Temp/claude/s/347330648408/scratchpad
C=$1; echo "==== $C"
tail -n 1 $C/fh4.txt 2>/dev/null | cut -c1-400
python3 - $C <<'PY'
import json, sys
from pathlib import Path
run = Path(sys.argv[1])
try:
    j = json.load(open(run / "fh4.json"))
    print("verdict", j.get("verdict"), "| items", {k: v for k, v in j.get("items", {}).items()})
    print("why", j.get("why"))
    rec = j.get("record", {})
    print("record", {k: rec[k] for k in list(rec)[:40] if not isinstance(rec[k], (list, dict))})
except Exception as e:
    print("no fh4.json", e)
try:
    s = json.load(open(run / "summary.json"))
    print("summary", {k: s[k] for k in s if not isinstance(s[k], (list, dict))})
except Exception as e:
    print("no summary", e)
PY
grep -E "dock (WORK|OUTBOUND)" $C/launch.log | sed 's/.*\]: //' | awk '{print $1, $3, $4, $5, $6, $7}' | sort | uniq -c | sort -rn | head -4
python3 $D/ho.py $C
echo "-- W wall gaps"; python3 $D/a9.py $C/bag pode1,pode2 2>/dev/null | awk '{print}' | sort -k10 -n | head -3
echo "-- shelf-corner passes"; python3 $D/a12.py $C 2>/dev/null | grep -v "^      "
echo "-- cleaner standing"; python3 $D/a10.py $C 2>/dev/null | sed -n '/pode3 standing/,$p' | tail -1
