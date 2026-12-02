"""STUCK · 긴 대기 기록을 기준 문서(docs/cleaner_v7_stuck_criteria_2026-12-02.md)의 규칙으로 센다.

    python3 results/2026-12-02/cleaner_v7_stuck/analyze.py trace_v7.json trace_oldmap.json
"""
import json
import sys
from collections import Counter
from pathlib import Path

HERE = Path(__file__).resolve().parent
O_IN_STAND_M = 0.10


def h1(rec) -> bool:
    """H1 꼬리표: 이유가 O_IN을 가리킴, 막은 로봇이 O_IN 0.10 m 안에 서 있음, 그 로봇의 goal 끝이 O_IN."""
    if "O_IN" in rec["nodes"]:
        return True
    other = rec["transports"].get(rec["by"])
    if other is None:
        return False
    return ((other["standing"] and other["o_in_gap"] is not None
             and other["o_in_gap"] <= O_IN_STAND_M) or other["goal_end"] == "O_IN")


def kind_of(rec) -> str:
    """규칙 이름. 직접 물은 값이 없으면 구간에서 가장 많이 나온 사건의 규칙, 피난은 refuge."""
    if rec["rule"] != "none":
        return rec["rule"]
    if rec["stage"] == "home":
        return "refuge"
    said = rec.get("said_rules") or {}
    return f"({max(said, key=said.get)})" if said else "none"


def load(name):
    runs = json.loads((HERE / name).read_text(encoding="utf-8"))["runs"]
    return {c: [r for r in runs if r["condition"] == c]
            for c in dict.fromkeys(r["condition"] for r in runs)}


def table(title, cells: Counter, total):
    print(f"\n{title} (합 {total:g})")
    for (area, rule), v in sorted(cells.items(), key=lambda kv: -kv[1]):
        print(f"  {area:7} {rule:10} {v:8.1f}  {100 * v / total if total else 0:5.1f} %")


def count(runs, label):
    stuck, wait_n, wait_s = Counter(), Counter(), Counter()
    tag = Counter()
    for r in runs:
        for rec in r["trace"]["records"]:
            key = (rec["area"], kind_of(rec))
            if rec["kind"] == "stuck":
                stuck[key] += 1
                tag["stuck"] += 1
                tag["stuck_h1"] += h1(rec)
                tag["stuck_south"] += rec["area"] == "south"
                tag["stuck_h1_o_in_node"] += "O_IN" in rec["nodes"]
            else:
                wait_n[key] += 1
                wait_s[key] += rec["dur"]
                tag["wait_s"] += rec["dur"]
                tag["wait_n"] += 1
                tag["wait_s_h1"] += rec["dur"] if h1(rec) else 0
                tag["wait_s_south"] += rec["dur"] if rec["area"] == "south" else 0
    tw, nodes = Counter(), Counter()
    for r in runs:
        for n, c in r["trace"]["transport_waits"].items():
            tw.update(c)
        for n, c in r["trace"]["transport_waits_by_node"].items():
            nodes.update(c)
    print(f"\n===== {label}: {len(runs)}판 =====")
    print({k: round(v, 1) for k, v in tag.items()})
    table("STUCK 영역 x 규칙", stuck, tag["stuck"])
    table("긴 대기 초 영역 x 규칙", wait_s, tag["wait_s"])
    print("\n운반 대기 초:", {k: round(v, 1) for k, v in tw.items()})
    print("청소 로봇 때문인 운반 대기 초(지점 · 막힘 영역):",
          {k: round(v, 1) for k, v in sorted(nodes.items(), key=lambda kv: -kv[1])})
    return tag, stuck, tw, nodes


def main(argv):
    out = {}
    for name in argv:
        conds = load(name)
        for cond, runs in conds.items():
            out[(name, cond)] = count(runs, f"{name} {cond}")
    if len(argv) == 2:
        (a, sa, ta, na), (b, sb, tb, nb) = out[(argv[0], "default")], out[(argv[1], "default")]
        ds = a["stuck"] - b["stuck"]
        print(f"\n===== 차이 (v7 - 옛 지도, default) =====\nΔS = {ds}")
        print(f"H1 STUCK: 몫 {a['stuck_h1']}/{a['stuck']} = {100 * a['stuck_h1'] / a['stuck']:.1f} %, "
              f"늘어난 몫 {a['stuck_h1'] - b['stuck_h1']}/{ds} = "
              f"{100 * (a['stuck_h1'] - b['stuck_h1']) / ds:.1f} %")
        print(f"H2 STUCK(남쪽 통로): 몫 {a['stuck_south']}/{a['stuck']}, 늘어난 몫 "
              f"{a['stuck_south'] - b['stuck_south']}/{ds} = "
              f"{100 * (a['stuck_south'] - b['stuck_south']) / ds:.1f} %")
        dw = a["wait_s"] - b["wait_s"]
        print(f"ΔW = {dw:.1f} s, H1 {a['wait_s_h1'] - b['wait_s_h1']:.1f}, "
              f"남쪽 {a['wait_s_south'] - b['wait_s_south']:.1f}")
        dt = (ta["wait_on_cleaner_s"] + ta["blocked_by_cleaner_s"]
              - tb["wait_on_cleaner_s"] - tb["blocked_by_cleaner_s"])
        print(f"ΔT = {dt:.1f} s, H1 {ta['h1_s'] - tb['h1_s']:.1f} "
              f"({100 * (ta['h1_s'] - tb['h1_s']) / dt if dt else 0:.1f} %)")
        print("영역 x 규칙 STUCK 차이:")
        for key in sorted(set(sa) | set(sb), key=lambda k: -(sa[k] - sb[k])):
            print(f"  {key[0]:7} {key[1]:10} {sa[key]:3d} - {sb[key]:3d} = {sa[key] - sb[key]:+d} "
                  f"({100 * (sa[key] - sb[key]) / ds:+.0f} %)")
        print("지점별 운반 대기 차이:", {k: round(na[k] - nb[k], 1)
                                 for k in sorted(set(na) | set(nb), key=lambda k: -(na[k] - nb[k]))})


if __name__ == "__main__":
    main(sys.argv[1:] or ["trace_v7.json", "trace_oldmap.json"])
