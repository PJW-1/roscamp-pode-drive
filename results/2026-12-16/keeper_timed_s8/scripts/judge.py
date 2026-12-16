# ---- 재생 결과 세기: judge.py <runs 폴더> > 표. 규칙은 count.py, 기준은 ../plan.md ----
import glob
import json
import math
import re
import sys

import rosbag2_py
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.serialization import deserialize_message

from count import DRIVES, at, back_and_forth, changes
from recorded import hm

CELLS = (("ga", "(가) 지금 시연"), ("na", "(나) 바꿀 것"), ("ref", "(참고) 그날 설정"))
PHASES = ("00", "02", "04", "06", "08")
KEPT, GRID = "/pode3/plan_kept", "/pode3/global_costmap/costmap"


def load(folder):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=glob.glob(folder + "/*.mcap")[0], storage_id="mcap"),
           rosbag2_py.ConverterOptions("", ""))
    kept, grids = [], []
    while r.has_next():
        topic, raw, n = r.read_next()
        if topic == KEPT:
            kept.append((n / 1e9, [(p.pose.position.x, p.pose.position.y)
                                   for p in deserialize_message(raw, Path).poses]))
        elif topic == GRID:
            grids.append((n / 1e9, deserialize_message(raw, OccupancyGrid)))
    return kept, grids


def blocked(grid, way):
    i = grid.info
    for x, y in way[:-1]:
        c = math.floor((x - i.origin.position.x) / i.resolution)
        r = math.floor((y - i.origin.position.y) / i.resolution)
        if 0 <= c < i.width and 0 <= r < i.height and grid.data[r * i.width + c] >= 99:
            return True
    return False


def longest_blocked(kept, grids):
    """돌려준 길이 그때의 costmap에서 막혀 있던 가장 긴 이어짐(s). 첫 막힌 요청부터 막히지 않은 요청까지."""
    worst, since = 0.0, None
    for t, way in kept:
        last = [g for s, g in grids if s <= t]
        if last and blocked(last[-1], way):
            since = t if since is None else since
            worst = max(worst, t - since)
        else:
            worst, since = max(worst, t - since if since else 0.0), None
    return worst


if __name__ == "__main__":
    runs, rows, bad = sys.argv[1], {}, []
    for cell, _ in CELLS:
        for d, *_ in DRIVES:
            for p in PHASES:
                name = f"{runs}/{cell}_d{d}_p{p}"
                info = json.load(open(name + ".json"))
                kept, grids = load(name)
                # 못 쓰는 판: 요청이 빠졌거나, 달리는 동안 costmap이 3 s 넘게 끊겼거나, 입력이 0.2 s 넘게 늦었다
                first, last = next((at(x[1]), at(x[2])) for x in DRIVES if x[0] == d)
                stamps = [first] + [t for t, _ in grids if first < t <= last] + [last]
                want = math.floor(last - first - float(p[0] + "." + p[1])) + 1
                if (not info["valid"] or len(info["asks"]) < want - 1 or info["play_late_max_s"] > 0.2
                        or max(b - a for a, b in zip(stamps, stamps[1:])) > 3.0):
                    bad.append(name.split("/")[-1])
                log = open(name + ".log").read()
                rows[cell, d, p] = dict(
                    found=changes(kept), back=back_and_forth(kept), asks=len(info["asks"]), kept=len(kept),
                    fail=sum(not a["ok"] for a in info["asks"]), gap=info["costmap_gap_p50_s"],
                    late=info["play_late_max_s"], blocked=longest_blocked(kept, grids),
                    why=re.findall(r"changed the route: .*?\((.*)\)", log),
                    held=re.findall(r"kept the route: .*?\((.*)\)", log),
                    detour=len(re.findall(r"aisle_first: detour on", log)))
    print(f"못 쓰는 판 {len(bad)} {bad}\n")
    print("| 칸 | 길 바뀜(판마다 → 합) | 옆 통로(판마다 → 합) | 계획 실패 | 10 s 안에 되돌아감 | 막힌 길 최장 s | 우회 켬 |")
    print("|---|---|---|---|---|---|---|")
    total = {}
    for cell, label in CELLS:
        per = [[rows[cell, d, p] for d, *_ in DRIVES] for p in PHASES]
        n = [sum(len(r["found"]) for r in x) for x in per]
        s = [sum(c[4] for r in x for c in r["found"]) for x in per]
        total[cell] = (sum(n), sum(s))
        every = [r for x in per for r in x]
        print(f"| {label} | {' · '.join(map(str, n))} → **{sum(n)}** | {' · '.join(map(str, s))} → **{sum(s)}** | "
              f"{sum(r['fail'] for r in every)} / {sum(r['asks'] for r in every)} | "
              f"{sum(r['back'] for r in every)} | {max(r['blocked'] for r in every):.1f} | {sum(r['detour'] for r in every)} |")
    print("\n달림별 5판 합(길 바뀜 / 옆 통로)\n\n| 칸 | " + " | ".join(f"달림 {d}" for d, *_ in DRIVES) + " |")
    print("|---|" + "---|" * len(DRIVES))
    for cell, label in CELLS:
        print(f"| {label} | " + " | ".join(
            f"{sum(len(rows[cell, d, p]['found']) for p in PHASES)} / "
            f"{sum(c[4] for p in PHASES for c in rows[cell, d, p]['found'])}" for d, *_ in DRIVES) + " |")
    gaps = [r["gap"] for r in rows.values()]
    print(f"\ncostmap 간격 p50 {min(gaps):.2f} ~ {max(gaps):.2f} s, 입력 늦음 최대 {max(r['late'] for r in rows.values()):.3f} s")
    ga, na, ref = total["ga"], total["na"], total["ref"]
    if bad:
        print("\n못 쓰는 판이 있어 아래 판정을 쓰지 않는다")
    print(f"\n판정: 길 바뀜 (나) {na[0]} ≤ (가) {ga[0]}: {na[0] <= ga[0]} · 옆 통로 (나) {na[1]} ≤ (가) {ga[1]}: "
          f"{na[1] <= ga[1]} · 재생이 그날 일을 만듦((참고) 옆 통로 {ref[1]} > 0): {ref[1] > 0}")
    print("\n## 바뀐 때")
    for (cell, d, p), r in rows.items():
        for t, dist, a, b, side, old, new in r["found"]:
            print(f"- {cell} 달림 {d} 늦춤 {p}: {hm(t)} {old:.2f} → {new:.2f} m, {dist:.2f} m 벗어남, {a} → {b}{' *' if side else ''}")
    print("\n## 키퍼가 남긴 까닭(칸별 횟수)")
    for cell, label in CELLS:
        for kind in ("why", "held"):
            count = {}
            for (c, *_), r in rows.items():
                for w in r[kind] if c == cell else ():
                    w = re.sub(r"\(-?\d.*", "", w)
                    count[w] = count.get(w, 0) + 1
            print(f"- {label} {'바꿈' if kind == 'why' else '지킴'}: {count}")
