# 묶음 하나의 판마다 요약 한 줄 + 자세한 분석 파일. 사용: bash batch_table.sh <TAG>
S=/mnt/c/Users/pjw/AppData/Local/Temp/claude/s/347330648408/scratchpad
B=$HOME/gz_runs/r1214/$1
for d in $B/h4/*_on; do
  [ -f $d/fh4.json ] || { echo "$(basename $d) no fh4.json"; continue; }
  bash $S/integ_an.sh $d > $d/analysis.txt 2>&1
  python3 - $d <<'PY'
import json, sys, re, csv, math, bisect
from pathlib import Path
d = Path(sys.argv[1])
j = json.load(open(d / "fh4.json"))
fails = [k for k, v in j["items"].items() if v is not True]
for k in ("a_object_contact_0", "b_stop_before", "c_keepout_body_0", "d_wheels_end"):
    pass
rec = j["record"]
a = (d / "analysis.txt").read_text(errors="replace")
ho = re.search(r"mean grant \+([\d.]+) s, mean docked \+([\d.]+) s", a)
cross = re.search(r"crossing grants: (\d+)", a)
stand = re.search(r"standing 3 s\+ total ([\d.]+) s", a)
clean = re.search(r"pode3 cleaning [\d.]+ -> [\d.]+ s \(([\d.]+) s\)", a)
wgap = [float(x) for x in re.findall(r"min east gap\s+([\d.]+) cm", a)]
ev = {}
for l in open(d / "fleet_record.jsonl"):
    x = json.loads(l)
    c = x.get("code")
    if c in ("CLEAN_STUCK", "CLEAN_HOME", "CLEAN_LAP_DONE", "DOCK_FAILED", "ROBOT_ISOLATED"):
        ev[c] = ev.get(c, 0) + 1
pos = {}
for row in csv.DictReader(open(d / "robots.csv")):
    pos.setdefault(row["robot"], []).append((float(row["time_s"]), float(row["x"])))
xs = []
for row in csv.DictReader(open(d / "zones.csv")):
    if row["zone"] != "OUT_DOCK": continue
    old = set(filter(None, row["old_holder"].split(","))); new = set(filter(None, row["new_holder"].split(",")))
    for r in old - new:
        P = pos[r]; k = min(bisect.bisect_left([p[0] for p in P], float(row["time_s"])), len(P) - 1); xs.append(P[k][1])
print(f'{d.name:5} {j.get("verdict","?"):5} fails={",".join(fails) or "-"} gap={rec.get("whole_run_min_gap_m")} '
      f'ship={rec.get("orders_shipped")} dur={json.load(open(d/"summary.json")).get("duration_s") if (d/"summary.json").exists() else None} '
      f'ho={ho.group(1) if ho else "?"}/{ho.group(2) if ho else "?"} outx={sum(xs)/len(xs) if xs else float("nan"):.2f} '
      f'cross={cross.group(1) if cross else "?"} wgap_min={min(wgap) if wgap else "?"} stand={stand.group(1) if stand else "?"}/{clean.group(1) if clean else "?"} '
      f'ev={ev} s2={ {k: v for k, v in j["items"].items() if k not in ("orders_8_of_8","contact_0","pode_fsm_deaths_0","clean_stuck_0","cleaner_o_in_le_191.6","all_robots_idle_end","dock_front_0","dock_D2","dock_D3")} }')
PY
done
