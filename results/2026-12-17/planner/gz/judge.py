#!/usr/bin/env python3
"""Gazebo 판 셈(기준 ../README.md). judge.py <판 폴더> <장면 yaml>   표와 legs.csv
judge.py --stop pocket:2|contact:2 <판 폴더> <장면 yaml>   조기 종료할 때면 0, 아니면 1로 끝난다
견줌: judge.py --pair <Smac 폴더> <NavFn 폴더>   (앞에서 만든 legs.csv 둘)
접촉 = 몸 다각형과 장애물 · 벽의 실제 거리 ≤ 0(gz 참 자세). 5 mm 안 사건 수는 따로 적는다.
주머니 통과 = 실제 궤적이 서 있는 로봇 옆(x 1.09 ~ 1.21)을 북쪽 틈으로만 지나 동쪽(x > 1.30)으로 나감."""
import csv
import gzip
import json
import math
import re
import statistics as st
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[4] / "tools/nav_bench"))
import metrics as mt  # noqa: E402
import movers as mv  # noqa: E402

LINE = re.compile(r"\[(\d+\.\d+)\] \[[^\]]*plan_keep\]: (.*)")
SE2 = 2.0


def passed(track, pode):
    (x, y), (lx, ly) = pode["path"][0], pode["size"][:2]
    out = next((i for i, p in enumerate(track) if p[1] > 1.30), None)
    side = [p for p in track[:out] if x - lx / 2 <= p[1] <= x + lx / 2]
    return out is not None and bool(side) and all(p[2] > y + ly / 2 for p in side)


def legs(folder, cfg_path):
    cfg = mv.load(cfg_path)
    raw = __import__("yaml").safe_load(Path(cfg_path).read_text())
    body, statics = mt.footprint(), mt.arena_rects()
    keeper = []
    for f in sorted([*Path(folder).glob("*/launch_*.out"), *Path(folder).glob("launch_*.out")]):
        keeper += [(float(m[1]), m[2]) for m in LINE.finditer(f.read_text(errors="replace"))]
    rows = []
    for f in sorted(Path(folder).glob("legs/*.json*")):
        try:
            rec = json.loads(gzip.decompress(f.read_bytes()) if f.suffix == ".gz" else f.read_bytes())
        except json.JSONDecodeError:  # 아직 쓰는 중
            continue
        m = mt.leg_metrics(rec, cfg, body, statics)
        said = [t for w, t in keeper if rec["wall_t0"] <= w <= rec["wall_t1"]]
        row = dict(repeat=rec["repeat"], status=rec["status"], ok=m["ok"], contact=m["body_min_m"] <= 0.0,
                   near_5mm=m["collisions"], body_min_cm=round(m["body_min_m"] * 100, 2), path_m=round(m["path_m"], 3),
                   time_s=round(m["time_s"], 1), turn_s=round(m["turn_s"], 1), blocked_10s=m["blocked"], rtf=round(m["rtf"], 3),
                   valid=m["rtf"] >= 0.9, lattice=sum(t.startswith("blocked: LatticeOnBlock") for t in said),
                   lattice_none=sum("found no route" in t for t in said), changed=sum(t.startswith("changed") for t in said))
        if "zz_pode" in raw["movers"]:
            track = mt.within(rec["truth"], rec["t_start"], rec["t_end"])
            row["pocket"] = passed(track, raw["movers"]["zz_pode"])
        rows.append(row)
    return rows


def pair(a, b):
    """길 · 거리 견줌: (Smac 폴더, NavFn 폴더)의 legs.csv."""
    def read(d):
        with open(Path(d) / "legs.csv") as f:
            return [r for r in csv.DictReader(f) if r["valid"] == "True"]
    s, n = read(a), read(b)
    def col(rows, k):
        return [float(r[k]) for r in rows]
    ds, dn = col(s, "body_min_cm"), col(n, "body_min_cm")
    diff, se = st.mean(ds) - st.mean(dn), math.sqrt(st.variance(ds) / len(ds) + st.variance(dn) / len(dn))
    fs, fn = (sum(r["ok"] != "True" for r in x) for x in (s, n))
    ratio = st.mean(col(s, "path_m")) / st.mean(col(n, "path_m"))
    hits = sum(r["contact"] == "True" for r in s)
    checks = {"유효 판 5": len(s) >= 5 and len(n) >= 5, "접촉 0": hits == 0, "최소 거리": diff >= -SE2 * se, "실패": fs <= fn + SE2 * math.sqrt(fs + fn), "길이 +20 %": ratio <= 1.2}
    print(f"판 {len(s)} · {len(n)} | 접촉 {hits} | 최소 거리 {st.mean(ds):.2f} - {st.mean(dn):.2f} = {diff:+.2f} cm (2SE {SE2 * se:.2f})"
          f" | 실패 {fs} · {fn} | 길이 비 {ratio:.3f} | 시간 {st.mean(col(s, 'time_s')):.1f} · {st.mean(col(n, 'time_s')):.1f} s"
          f" | 회전 {st.mean(col(s, 'turn_s')):.1f} · {st.mean(col(n, 'turn_s')):.1f} s")
    print(", ".join(f"{k} {'합격' if v else '미달'}" for k, v in checks.items()))


def main():
    args = sys.argv[1:]
    if args[0] == "--pair":
        return pair(*args[1:3])
    stop = args.pop(1) if args[0] == "--stop" else None
    args = args[1:] if stop else args
    rows = legs(*args)
    if stop:
        kind, n = stop.split(":")
        # 같은 까닭끼리 센다: 접촉 / 도착했지만 다른 길 / 못 감
        bad = ["접촉" if r["contact"] else "" if kind == "contact" or r["pocket"] else "다른 길" if r["ok"] else "못 감"
               for r in rows if r["valid"]]
        sys.exit(0 if max((bad.count(b) for b in set(bad) - {""}), default=0) >= int(n) else 1)
    if not rows:
        sys.exit("판 기록 없음")
    with open(Path(args[0]) / "legs.csv", "w", newline="") as f:
        w = csv.DictWriter(f, rows[0].keys())
        w.writeheader()
        w.writerows(rows)
    for r in rows:
        print(" ".join(f"{k}={v}" for k, v in r.items()))


if __name__ == "__main__":
    main()
