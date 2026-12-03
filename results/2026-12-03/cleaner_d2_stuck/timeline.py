"""대표 seed의 시각 순서: python3 results/2026-12-03/cleaner_d2_stuck/timeline.py 64 109 111

seed마다 끔 · 켬 사건이 처음 갈린 곳, 켬 판 STUCK마다 그 앞 CLEAN_HOME 20 s 전부터 STUCK 10 s 뒤까지의
사건(청소 로봇 전부, 운반 로봇은 다리 · 물러나기 · 막힘 사건), 띠 반사실, 같은 시간의 끔 판 청소 로봇 사건을 찍는다.
"""
import gzip
import json
import sys
from pathlib import Path

RUNS = Path(__file__).resolve().parent / "runs"
CLEANER = "pode3"
TRANSPORT_CODES = ("RETREAT_START", "RETREAT_WAIT", "RETREAT_DONE", "BLOCKED", "BLOCKED_WAIT",
                   "ZONE_GRANTED", "ZONE_WAIT", "LOCAL_YIELD", "HALL_YIELD", "BASE_END_WAIT", "ARRIVED")


def load(cond, seed):
    run = json.loads((RUNS / f"{cond}_{seed}.json").read_text())
    with gzip.open(RUNS / "events" / f"{cond}_{seed}.json.gz", "rt", encoding="utf-8") as f:
        return run, json.load(f)


def show(e):
    return f"  {e[0]:7.1f} {e[1]:6s} {e[2]:20s} {e[3][:150]}"


def main(seeds):
    for seed in seeds:
        on, ev_on = load("on", seed)
        off, ev_off = load("off", seed)
        print(f"==== seed {seed}: STUCK 끔 {off['clean_yield_events']['CLEAN_STUCK']} · "
              f"켬 {on['clean_yield_events']['CLEAN_STUCK']}, 집 끔 {off['clean_yield_events']['CLEAN_HOME']} · "
              f"켬 {on['clean_yield_events']['CLEAN_HOME']}")
        k = next((i for i, (a, b) in enumerate(zip(ev_off, ev_on)) if a != b), None)
        if k is not None:
            print("처음 갈린 사건:")
            print("  끔" + show(ev_off[k])[1:])
            print("  켬" + show(ev_on[k])[1:])
        homes = on["trace"]["homes"]
        for s in on["trace"]["stucks"]:
            h = [x for x in homes if x["t"] <= s["t"]][-1]
            lo, hi = h["t"] - 20.0, s["t"] + 10.0
            print(f"-- 켬 STUCK {s['t']:.1f} (그 앞 CLEAN_HOME {h['t']:.1f}), 청소 로봇 {s['snap']['cleaner']} "
                  f"{s['snap']['area']}")
            cf = h.get("yield_cf")
            if cf:
                print(f"   집 갈 때 띠 반사실: 곧은 선 {cf['straight']} / 실제 경로 {cf['plan']}")
            print(f"   STUCK 때 집 다리: 실제 경로 띠 '{s['home_cf']['plan']['why']}' / 곧은 선 띠 "
                  f"'{s['home_cf']['straight']['why']}', 비켜 준 로봇 {s.get('escape_from')}")
            for name, t in s["snap"]["transports"].items():
                print(f"   {name}: at {t['at']} node {t['node']} goal_end {t['goal_end']} holds {t['holds']} "
                      f"waits {t['waits']} standing {t['standing']}")
            for e in ev_on:
                if lo <= e[0] <= hi and (e[1] == CLEANER or e[2] in TRANSPORT_CODES):
                    print(show(e))
            print("   같은 시간 끔 판(청소 로봇):")
            for e in ev_off:
                if lo <= e[0] <= hi and e[1] == CLEANER:
                    print(show(e))
        print()


if __name__ == "__main__":
    main([int(a) for a in sys.argv[1:]])
