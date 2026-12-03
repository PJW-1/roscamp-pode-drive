"""판마다 끔 · 켬 차이: 결과가 달라진 seed와 CLEAN_STUCK · CLEAN_HOME이 바뀐 seed, 위반. 이 폴더에서 돌린다."""
import glob
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
R = {}
for f in glob.glob(str(HERE / "runs" / "*.json")):
    r = json.loads(Path(f).read_text())
    R[(r["map"], r["flag"], r["seed"])] = r


def body(r):
    return json.dumps({k: v for k, v in r.items() if k not in ("flag", "overrides")}, sort_keys=True)


for m in ("v7", "d2"):
    seeds = sorted(s for mm, f, s in R if mm == m and f == "off")
    diff = [s for s in seeds if body(R[(m, "off", s)]) != body(R[(m, "on", s)])]
    print(f"{m}: 결과가 달라진 seed {len(diff)}/{len(seeds)}")
    for s in diff:
        a, b = R[(m, "off", s)]["clean_yield_events"], R[(m, "on", s)]["clean_yield_events"]
        if (a["CLEAN_STUCK"], a["CLEAN_HOME"]) != (b["CLEAN_STUCK"], b["CLEAN_HOME"]):
            print(f"  seed {s}: STUCK {a['CLEAN_STUCK']}->{b['CLEAN_STUCK']}, "
                  f"HOME {a['CLEAN_HOME']}->{b['CLEAN_HOME']}")
    for f in ("off", "on"):
        v = [(s, R[(m, f, s)]["violations"]) for s in seeds if R[(m, f, s)]["violations"]]
        print(f"  위반 {f}: {v}")
