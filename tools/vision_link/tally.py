"""비전 연결 헤드리스 판정: run_scene.py가 낸 json들을 기준(결과 README 1절)으로 센다.

  python3 tools/vision_link/tally.py <폴더> [--scenes robot cart] [--csv 나올.csv]
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import statistics as st
import sys
from pathlib import Path

STOP_M, TIME_LIMIT, RUNS = 0.65, 1.20, 5
SCENES = ("person", "robot", "cart", "cut")
WAITS = ("person",)  # 서서 기다려야 하는 장면. 나머지는 끔과 같아야 한다
COUNTS = ("follow_goals", "nav_goals", "backups")


def waited_well(r):
    """만날 때마다 stop_m 안에서 서고, 상대가 비킨 뒤 이어 갔다."""
    if not r["ok"] or len(r["stands"]) != 2 or any(s["why"] != "clear" for s in r["stands"]):
        return False
    if len(r["gone_at_s"]) != 2 or None in r["gone_at_s"]:
        return False
    return all(stood_for(s, gone, r["still_s"])
               for s, gone in zip(r["stands"], r["gone_at_s"], strict=True))


def stood_for(stand, gone, spans):
    """그 상대를 보고 선 자리(stop_m 안)에서, 비키기 시작할 때를 넘겨 서 있던 구간이 있다."""
    return any(math.dist(stand["at"], (x, y)) <= STOP_M + 0.01 and since <= gone + 1.0 and go >= gone
               for since, go, x, y, _ in spans)


def se(v):
    return st.stdev(v) / math.sqrt(len(v)) if len(v) > 1 else 0.0


def main():
    p = argparse.ArgumentParser()
    p.add_argument("folder")
    p.add_argument("--scenes", nargs="+", choices=SCENES, default=SCENES)
    p.add_argument("--csv")
    a = p.parse_args()
    rows = [json.loads(f.read_text(encoding="utf-8")) for f in sorted(Path(a.folder).glob("*.json"))]
    by = {}
    for r in rows:
        by.setdefault((r["scene"], r["link"]), []).append(r)
    fails = []

    def check(name, ok):
        print(f"  {'통과' if ok else '불합격'}  {name}")
        if not ok:
            fails.append(name)
    for scene in a.scenes:
        on, off = by.get((scene, 1), []), by.get((scene, 0), [])
        print(f"{scene}: 켬 {len(on)}판, 끔 {len(off)}판")
        if len(on) != RUNS or len(off) != RUNS:
            check(f"{scene} 켬 · 끔 {RUNS}판씩 있다", False)
        if not on or not off:
            continue
        if scene in WAITS:
            n = sum(waited_well(r) for r in on)
            check(f"1. 서서 기다리고 비킨 뒤 이어 가 마침 {n}/{len(on)}", n == len(on))
        else:
            n = sum(len(r["stands"]) for r in on)
            check(f"3. 비전 때문에 선 횟수 {n}", n == 0)
            ok = [sum(r["ok"] for r in v) for v in (on, off)]
            check(f"3. 주문 성공 켬 {ok[0]} · 끔 {ok[1]}", ok[0] == ok[1])
            for key in COUNTS:
                x, y = (sum(r[key] for r in v) for v in (on, off))
                check(f"3. {key} 켬 {x} · 끔 {y}", abs(x - y) <= 2 * math.sqrt(x + y))
        n = sum(r["contacts"] for r in on)
        gap = min(min(r["min_gap_m"]) for r in on)
        check(f"2. 켬 접촉 {n}(가장 가까운 틈 {gap:.3f} m, 끔 접촉 "
              f"{sum(r['contacts'] for r in off)})", n == 0)
        x, y = ([r["order_s"] for r in v] for v in (on, off))
        check(f"4. 주문 시간 켬 {st.mean(x):.1f} s · 끔 {st.mean(y):.1f} s "
              f"({100 * (st.mean(x) / st.mean(y) - 1):+.1f} %)", st.mean(x) <= TIME_LIMIT * st.mean(y))
        d, e = st.mean(x) - st.mean(y), 2 * math.hypot(se(x), se(y))
        print(f"  기록  차이 {d:+.2f} s, 2SE {e:.2f} s")
    for r in by.get(("stays", 1), []):
        print(f"기록 {r['name']}: 주문 {'성공' if r['ok'] else r['reason']} {r['order_s']} s, 접촉 "
              f"{r['contacts']}, 선 까닭 {[(s['why'], s.get('after_s')) for s in r['stands']]}")
    crashed = [r["name"] for r in rows if r["crashed"]]
    if crashed:
        fails.append("노드 예외")
        print("노드 예외:", crashed)
    print("판정:", "합격" if not fails else f"불합격 {fails}")
    if a.csv:
        keys = ["name", "scene", "link", "rep", "ok", "reason", "order_s", "contacts", "min_gap_m",
                *COUNTS, "cancels", "stands", "gone_at_s", "still_s"]
        with open(a.csv, "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(keys)
            w.writerows([r[k] if not isinstance(r[k], (list, dict)) else
                         json.dumps(r[k], ensure_ascii=False) for k in keys] for r in rows)
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
