"""stuck_events.py 결과를 보고서 2절 기준으로 분류한다. 레포 뿌리에서:

    python3 results/2026-12-03/cleaner_d2_stuck/classify.py > results/2026-12-03/cleaner_d2_stuck/classify.md
"""
import gzip
import json
import math
import re
from collections import Counter, defaultdict
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
RUNS = HERE / "runs"
OLD = REPO / "results/2026-12-02/cleaner_h4/remeasure"
CLEANER = "pode3"
FLAG = {"off": "straight", "on": "plan"}
OTHER = {"off": "plan", "on": "straight"}
NODES = {k: (v["x"], v["y"]) for k, v in yaml.safe_load(
    (REPO / "pc/fleet_core/fleet_core/data/fleet_map_d2.yaml").read_text())["nodes"].items()}
DOCK_WAY = ("W_Q", "N_W", "X_W")
H4_WINDOW_S = 30.0


def home_kind(detail: str) -> str:
    if "no place out of its way" in detail:
        return "H1 비킬 자리 없음"
    if "cannot yield to" in detail:
        return "H2 비킬 다리를 못 쥠"
    if "still meets it" in detail:
        return "H3 비킨 뒤에도 만남"
    return "H5 그 밖"


def leg_kind(why: str) -> str:
    rules = [("B1 비켜 주는 로봇 띠를 못 벗어남", "does not leave " , "'s way"),
             ("B5 base", "does not leave ", "'s base"), ("B5 base", "'s base passes near", None),
             ("B2 다른 로봇 띠와 만남", "meets ", "'s way"), ("B3 운반 로봇이 길 옆에 섬", " stands near", None),
             ("B4 남이 쥔 지점", " is held by ", None), ("B4 남이 쥔 지점", "cannot take", None),
             ("B6 운반 로봇이 기다리는 지점", " waits for ", None)]
    if not why:
        return "B0 막힘 없음"
    for name, a, b in rules:
        if a in why and (b is None or b in why):
            return name
    return "B7 그 밖"


def nearest(p):
    k = min(NODES, key=lambda n: math.dist(NODES[n], p))
    return k, math.dist(NODES[k], p)


def load(cond, seed):
    run = json.loads((RUNS / f"{cond}_{seed}.json").read_text())
    with gzip.open(RUNS / "events" / f"{cond}_{seed}.json.gz", "rt", encoding="utf-8") as f:
        events = json.load(f)
    return run, events


def old_counts():
    out = {}
    for c in ("off", "on"):
        runs = []
        for f in (OLD / f"{c}_d2.json", OLD / f"extra_d2_seed21_120_{c}.json"):
            runs += [r for r in json.loads(f.read_text())["runs"] if r["kind"] != "no_cleaner"]
        out[c] = {r["seed"]: r["clean_yield_events"]["CLEAN_STUCK"] for r in runs}
    return out


def table(rows, head):
    print("| " + " | ".join(head) + " |")
    print("|" + "---|" * len(head))
    for r in rows:
        print("| " + " | ".join(str(x) for x in r) + " |")
    print()


def main():
    seeds = sorted({int(p.stem.split("_")[1]) for p in RUNS.glob("off_*.json")}
                   & {int(p.stem.split("_")[1]) for p in RUNS.glob("on_*.json")})
    old = old_counts()
    stucks, homes, per_seed = {"off": [], "on": []}, {"off": [], "on": []}, {}
    misc = {"off": Counter(), "on": Counter()}
    for seed in seeds:
        for cond in ("off", "on"):
            run, events = load(cond, seed)
            tr = run["trace"]
            mine = [e for e in events if e[1] == CLEANER]
            per_seed[(cond, seed)] = run["clean_yield_events"]["CLEAN_STUCK"]
            misc[cond]["edge_stuck"] += sum("back off the edge" in e[3] for e in mine
                                            if e[2] == "CLEAN_STUCK")
            misc[cond]["stalled"] += run["stalled_at"] is not None
            for h in tr["homes"]:
                after = [s for s in tr["stucks"] if s["t"] >= h["t"]]
                nxt = [x["t"] for x in tr["homes"] if x["t"] > h["t"]]
                stop = nxt[0] if nxt else math.inf
                homes[cond].append({"seed": seed, **h, "kind": home_kind(h["detail"]),
                                    "to_stuck": any(s["t"] < stop for s in after)})
            for s in tr["stucks"]:
                before = [h for h in tr["homes"] if h["t"] <= s["t"]]
                h = before[-1] if before else None
                pos = tuple(s["snap"]["cleaner"])
                node, gap = nearest(pos)
                why = s["home_cf"][FLAG[cond]]["why"]
                why_other = s["home_cf"][OTHER[cond]]["why"]
                dock = node in DOCK_WAY and gap <= 0.25
                seed9 = False
                if dock and leg_kind(why).startswith("B3"):
                    who = re.match(r"(pode\d+) stands near", why)
                    t = s["snap"]["transports"].get(who[1]) if who else None
                    seed9 = t is not None and math.dist(tuple(t["at"]), NODES["W_Q"]) <= 0.15
                lo = (h["t"] if h else s["t"]) - H4_WINDOW_S
                window = [e for e in mine if lo <= e[0] <= s["t"]]
                h4a = any("gives up the way" in e[3] for e in window)
                h4b = any("its way changed" in e[3] and "gives up the way" not in e[3] for e in window)
                sent = [e[0] for e in mine if e[2] == "CLEAN_SENT" and e[0] > s["t"]]
                stucks[cond].append({
                    "seed": seed, "t": s["t"], "home": home_kind(h["detail"]) if h else "(없음)",
                    "home_detail": h["detail"] if h else "", "leg": leg_kind(why), "why": why,
                    "leg_other": leg_kind(why_other), "why_other": why_other,
                    "area": s["snap"]["area"], "node": node, "gap": round(gap, 3), "dock": dock,
                    "seed9": seed9, "h4a": h4a, "h4b": h4b,
                    "dur": round(sent[0] - s["t"], 1) if sent else None,
                    "home_yield_cf": h.get("yield_cf") if h else None})
    # ---- 1. 다시 돌린 수와 앞 자료 ----
    print("## 다시 돌린 판과 앞 자료(remeasure) 견주기\n")
    same = {c: sum(per_seed[(c, s)] == old[c].get(s) for s in seeds) for c in ("off", "on")}
    tot = {c: sum(per_seed[(c, s)] for s in seeds) for c in ("off", "on")}
    otot = {c: sum(old[c].get(s, 0) for s in seeds) for c in ("off", "on")}
    table([[c, len(seeds), tot[c], otot[c], same[c], misc[c]["edge_stuck"], misc[c]["stalled"]]
           for c in ("off", "on")],
          ["조건", "seed 수", "STUCK 합(다시)", "STUCK 합(앞 자료)", "seed별 같은 수", "가장자리 STUCK", "교착 판"])
    diffs = Counter(per_seed[("on", s)] - per_seed[("off", s)] for s in seeds)
    print("seed별 켬 − 끔: " + ", ".join(f"{k:+d}: {v}" for k, v in sorted(diffs.items())) + "\n")
    both0 = sum(per_seed[("on", s)] == per_seed[("off", s)] == 0 for s in seeds)
    print(f"같은 수 중 둘 다 0: {both0}\n")
    up = sorted(seeds, key=lambda s: per_seed[("off", s)] - per_seed[("on", s)])[:10]
    print("켬 − 끔이 큰 seed: " + ", ".join(f"{s}({per_seed[('off', s)]}→{per_seed[('on', s)]})" for s in up) + "\n")
    # ---- 2. 집 간 수와 STUCK 전환율 ----
    print("## 집 간 수(CLEAN_HOME)와 STUCK 전환\n")
    rows = []
    for c in ("off", "on"):
        n, k = len(homes[c]), sum(h["to_stuck"] for h in homes[c])
        rows.append([c, n, k, f"{k / n:.3f}" if n else "-", len(stucks[c]),
                     dict(Counter(h["kind"] for h in homes[c]))])
    table(rows, ["조건", "CLEAN_HOME", "STUCK으로 이어진 수", "전환율", "STUCK", "집 간 까닭"])
    # ---- 3. 분류표 ----
    print("## STUCK 분류: 집 간 까닭 × 집 다리 거절 (그 판의 띠 기준)\n")
    keys = sorted({(x["home"], x["leg"]) for c in stucks for x in stucks[c]})
    table([[a, b, sum((x["home"], x["leg"]) == (a, b) for x in stucks["off"]),
            sum((x["home"], x["leg"]) == (a, b) for x in stucks["on"])] for a, b in keys],
          ["집 간 까닭", "집 다리 거절", "끔", "켬"])
    print("## 집 다리 거절만\n")
    legs = sorted({x["leg"] for c in stucks for x in stucks[c]})
    table([[b, sum(x["leg"] == b for x in stucks["off"]), sum(x["leg"] == b for x in stucks["on"])]
           for b in legs], ["집 다리 거절", "끔", "켬"])
    print("## 자리\n")
    places = sorted({(x["area"], x["node"]) for c in stucks for x in stucks[c]})
    table([[a, n, sum((x["area"], x["node"]) == (a, n) for x in stucks["off"]),
            sum((x["area"], x["node"]) == (a, n) for x in stucks["on"])] for a, n in places],
          ["구역", "가까운 지점", "끔", "켬"])
    table([[c, sum(x["dock"] for x in stucks[c]), sum(x["seed9"] for x in stucks[c]),
            sum(x["h4a"] for x in stucks[c]), sum(x["h4b"] for x in stucks[c]),
            sum(x["h4a"] or x["h4b"] for x in stucks[c])] for c in ("off", "on")],
          ["조건", "도크 진입로", "seed 9 꼴", "H4 (가)", "H4 (나)", "(가) 또는 (나)"])
    # ---- 4. 띠 반사실 ----
    print("## 띠 반사실 (같은 tick에 띠만 바꿈)\n")
    rows = []
    for c in ("off", "on"):
        h1 = [h for h in homes[c] if h["kind"].startswith("H1") and h.get("yield_cf")]
        plan_used = [h for h in h1 if h["yield_cf"]["plan"]["band_pts"] != h["yield_cf"]["straight"]["band_pts"]
                     or h["yield_cf"]["plan"]["band_len"] != h["yield_cf"]["straight"]["band_len"]]
        ok = {k: sum(h["yield_cf"][k]["backup"] or h["yield_cf"][k]["yield"] for h in h1)
              for k in ("straight", "plan")}
        ok_used = {k: sum(h["yield_cf"][k]["backup"] or h["yield_cf"][k]["yield"] for h in plan_used)
                   for k in ("straight", "plan")}
        dl = [h["yield_cf"]["plan"]["band_len"] - h["yield_cf"]["straight"]["band_len"] for h in plan_used]
        rows.append([c, len(h1), ok["straight"], ok["plan"], len(plan_used), ok_used["straight"],
                     ok_used["plan"], f"{sum(dl) / len(dl):+.3f}" if dl else "-"])
    table(rows, ["조건", "H1 집 간 수", "곧은 선이면 다리 있음", "실제 경로면 다리 있음",
                 "두 띠가 다른 때", "그중 곧은 선이면 있음", "그중 실제 경로면 있음", "띠 길이 차 평균 m(실제 − 곧은)"])
    rows = []
    for c in ("off", "on"):
        flip = Counter((x["leg"], x["leg_other"]) for x in stucks[c] if x["leg"] != x["leg_other"])
        rows.append([c, len(stucks[c]), sum(x["leg"] != x["leg_other"] for x in stucks[c]),
                     sum(x["leg_other"].startswith("B0") for x in stucks[c]), dict(flip)])
    table(rows, ["조건", "STUCK", "다른 띠면 거절이 바뀜", "다른 띠면 막힘 없음", "(그 판 → 다른 띠)"])
    # ---- 5. 지속 ----
    print("## STUCK 지속(다음 CLEAN_SENT까지 s)\n")
    rows = []
    for c in ("off", "on"):
        d = sorted(x["dur"] for x in stucks[c] if x["dur"] is not None)
        if d:
            rows.append([c, len(d), d[len(d) // 2], round(sum(d) / len(d), 1), d[-1],
                         sum(x["dur"] is None for x in stucks[c])])
    table(rows, ["조건", "수", "가운데 값", "평균", "최대", "판 끝까지 못 보냄"])
    out = {"stucks": stucks, "homes": homes,
           "per_seed": {f"{c}_{s}": per_seed[(c, s)] for c, s in per_seed}}
    (HERE / "classify.json").write_text(json.dumps(out, ensure_ascii=False, indent=1))


if __name__ == "__main__":
    main()
