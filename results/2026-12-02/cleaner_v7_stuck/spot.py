"""서쪽 비킬 자리 STUCK과 seed별 전후 비교. python3 spot.py (이 폴더에서)

자리: 청소 로봇이 (0.585, 0.315)에서 0.03 m 안에 선 채 난 STUCK. 지도 · 코드별로 수, 난 seed, 그 seed의 바퀴 완료와 지연을 낸다.
"""
import json
import math
import statistics
from collections import Counter

SPOT, NEAR = (0.585, 0.315), 0.03
FILES = {"v7 전": "trace_v7.json", "옛 지도 전": "trace_oldmap.json", "v7 후": "after_v7.json"}


def load(name):
    runs = json.load(open(name, encoding="utf-8"))["runs"]
    base = {r["seed"]: r["orders_end"] for r in runs if r["condition"] == "no_cleaner"}
    return {r["seed"]: {**r, "delay": r["orders_end"] - base[r["seed"]]}
            for r in runs if r["condition"] == "default"}


def stucks(run):
    return [x for x in run["trace"]["records"] if x["kind"] == "stuck"]


def at_spot(rec):
    return math.dist(rec["cleaner"], SPOT) <= NEAR


def full(run):
    return run["lines_done"] == run["lines_total"]


def med(vals):
    return round(statistics.median(vals), 1) if vals else None


data = {label: load(name) for label, name in FILES.items()}
for label, runs in data.items():
    recs = [x for r in runs.values() for x in stucks(r)]
    spot = [x for x in recs if at_spot(x)]
    no_place = sum("no place out of its way" in (x.get("last_home") or "") for x in recs)
    print(f"{label}: STUCK {len(recs)}, 서쪽 비킬 자리 {len(spot)}, "
          f"바로 앞 CLEAN_HOME이 'no place out of its way'인 것 {no_place}, "
          f"막은 지점 {dict(Counter(n for x in recs for n in x['nodes']).most_common(6))}")

before, old, after = data["v7 전"], data["옛 지도 전"], data["v7 후"]
seeds = sorted(s for s, r in before.items() if any(at_spot(x) for x in stucks(r)))
rest = sorted(set(before) - set(seeds))
print(f"\nv7 전에 서쪽 비킬 자리 STUCK이 난 seed {len(seeds)}개: {seeds}")
for name, group in (("그 seed", seeds), ("나머지 seed", rest)):
    print(f"{name} {len(group)}개: 바퀴 완료 옛 지도 {sum(full(old[s]) for s in group)} / v7 전 "
          f"{sum(full(before[s]) for s in group)} / v7 후 {sum(full(after[s]) for s in group)}, "
          f"지연 가운데 값 옛 지도 {med([old[s]['delay'] for s in group])} / v7 전 "
          f"{med([before[s]['delay'] for s in group])} / v7 후 {med([after[s]['delay'] for s in group])} s")

down = [s for s in before if after[s]["delay"] < before[s]["delay"] - 0.05]
up = [s for s in before if after[s]["delay"] > before[s]["delay"] + 0.05]
print(f"\nv7 전 -> 후 지연: 준 seed {len(down)}, 는 seed {len(up)}, 같은 seed {len(before) - len(down) - len(up)}")
worst = sorted(before, key=lambda s: after[s]["delay"] - before[s]["delay"])
for s in worst[-5:][::-1] + worst[:5]:
    print(f"  seed {s}: 지연 {before[s]['delay']:.1f} -> {after[s]['delay']:.1f} s, STUCK "
          f"{len(stucks(before[s]))} -> {len(stucks(after[s]))}, 줄 {before[s]['lines_done']} -> {after[s]['lines_done']}")
print("지연 20 s 넘는 seed: 전", sorted(s for s in before if before[s]["delay"] > 20),
      "후", sorted(s for s in after if after[s]["delay"] > 20))
