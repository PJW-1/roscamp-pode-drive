#!/usr/bin/env python3
"""D2 헤드리스 표: python3 summarize.py <원자료 폴더>  (stdout = summary.md)

<갈래>.<장면>.{csv,paths.jsonl(.gz),rc,start,rss}를 읽어 README 1.3의 열을 계산하고, 1.4 규칙으로 갈래를 고른다.
이 폴더에 per_leg.csv와 chosen_lattice.yaml을 쓴다.
끝 코드: 0 = 고른 갈래가 관문을 채움, 1 = 못 채움(기록만), 2 = 갈래 · 장면 하나라도 끝까지 못 돎.
"""
import csv
import gzip
import json
import math
import statistics
import sys
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import bench_params  # noqa: E402
import body  # noqa: E402

geo = body.geo
VARIANTS = tuple(bench_params.VARIANTS)
LATTICE = ("L1", "L1s", "L1r", "L1g0")
SCENES = ("map", "cart_side", "cart_aisle")
GAP_BAR = 0.015
DLEN_BAR = 0.10
P95_BAR = 250.0
COLS = ("variant", "leg", "calls", "fail", "s_count", "gap_m", "gap_mid_m", "gap_center_m", "gap_at",
        "length_m", "dlen_m", "bend_deg", "rot_deg", "end_err_deg", "end_pos_m", "p50_ms")


def map_of(folder: Path, scene: str) -> Path:
    return bench_params.MAP if scene == "map" else folder / "maps" / f"map_{scene}.yaml"


def leg_key(scene: str, leg: str) -> str:
    return leg if scene == "map" else f"{leg} @{scene}"


def load(folder: Path, tag: str):
    path = folder / f"{tag}.csv"
    if not path.exists():
        return None, None, False
    with open(path, encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    for r in rows:
        r["ok"] = r["ok"] == "True"
    jp, gz = folder / f"{tag}.paths.jsonl", folder / f"{tag}.paths.jsonl.gz"
    text = (jp.read_text(encoding="utf-8") if jp.exists()
            else gzip.decompress(gz.read_bytes()).decode("utf-8") if gz.exists() else "")
    paths = [json.loads(line) for line in text.splitlines() if line.strip()]
    rc = folder / f"{tag}.rc"
    return rows, paths, rc.exists() and rc.read_text().strip() == "0"


def _kv(path: Path) -> dict:
    if not path.exists():
        return {}
    return {k: float(v) for k, v in (line.split() for line in path.read_text().splitlines() if line.strip())}


def shape(p: dict, grid, centers, res, fp, cache: dict) -> dict:
    key = (p["scene"], json.dumps(p["poses"]), tuple(p["start"]), tuple(p["goal"]))
    if key not in cache:
        poses = [tuple(q) for q in p["poses"]]
        xy = [q[:2] for q in poses]
        gap, gap_mid, where = body.body_gaps(grid, fp, poses, p["start"][2], p["goal"][2])
        cache[key] = {"s_count": body.s_count(xy), "gap_m": gap, "gap_mid_m": gap_mid, "gap_at": where,
                      "gap_center_m": geo.min_obstacle_distance(xy, centers, res),
                      "length_m": sum(math.dist(a, b) for a, b in zip(xy, xy[1:])),
                      "bend_deg": geo.bends(xy)[1], "rot_deg": body.in_place_rotation_deg(poses),
                      "end_err_deg": body.end_heading_error_deg(poses, p["goal"][2]),
                      # 기록만(판 뒤 스모크에서 더함, 고르기에 쓰지 않음): 길 끝과 goal 위치 차
                      "end_pos_m": math.dist(xy[-1], p["goal"][:2])}
    return cache[key]


def per_leg(folder: Path):
    fp = body.footprint(bench_params.local_footprint())
    maps = {s: (body.Grid(map_of(folder, s)), *geo.occupied_cells(map_of(folder, s))) for s in SCENES}
    cache, legs, calls, done = {}, {}, {}, True
    for v in VARIANTS:
        calls[v] = []
        for s in SCENES:
            rows, paths, ok = load(folder, f"{v}.{s}")
            done &= ok
            if rows is None:
                continue
            calls[v] += rows
            grid, centers, res = maps[s]
            for leg in dict.fromkeys(r["leg"] for r in rows):
                rr = [r for r in rows if r["leg"] == leg]
                good = [shape(p, grid, centers, res, fp, cache) for p in paths if p["leg"] == leg and p["ok"]]
                row = {"variant": v, "leg": leg_key(s, leg), "calls": len(rr),
                       "fail": sum(not r["ok"] for r in rr),
                       "p50_ms": geo_pct([float(r["plan_ms"]) for r in rr if r["ok"]], 50)}
                for col in ("s_count", "gap_m", "gap_mid_m", "gap_center_m", "length_m", "bend_deg",
                            "rot_deg", "end_err_deg", "end_pos_m"):
                    row[col] = statistics.median([g[col] for g in good]) if good else math.nan
                # 가장 좁은 자세는 가장 좁은 호출의 것
                row["gap_at"] = min(good, key=lambda g: g["gap_m"])["gap_at"] if good else None
                legs[(v, row["leg"])] = row
    for (v, leg), row in legs.items():
        base = legs.get(("navfn", leg))
        row["dlen_m"] = (row["length_m"] - base["length_m"]) if base else math.nan
    return legs, calls, done


def geo_pct(values, q):
    if not values:
        return math.nan
    v = sorted(values)
    k = (len(v) - 1) * q / 100.0
    lo, hi = math.floor(k), math.ceil(k)
    return v[lo] + (v[hi] - v[lo]) * (k - lo)


def totals(v: str, legs: dict, calls: dict, folder: Path) -> dict:
    rows = [r for (vv, _), r in legs.items() if vv == v]
    ok = [r for r in rows if not math.isnan(r["length_m"])]
    ms = [float(c["plan_ms"]) for c in calls[v] if c["ok"]]
    dl = [r["dlen_m"] for r in ok if not math.isnan(r["dlen_m"])]
    start, rss = _kv(folder / f"{v}.map.start"), _kv(folder / f"{v}.map.rss")
    return {"legs": len(rows), "fail": sum(r["fail"] for r in rows),
            "legs_no_path": sum(1 for r in rows if math.isnan(r["length_m"])),
            "s": sum(r["s_count"] for r in ok), "s_legs": sum(1 for r in ok if r["s_count"] > 0),
            "gap_min": min((r["gap_m"] for r in ok), default=math.nan),
            "gap_lt": sum(1 for r in ok if r["gap_m"] < GAP_BAR),
            "length": sum(r["length_m"] for r in ok), "dlen": sum(dl),
            "dlen_gt": sum(1 for d in dl if d > DLEN_BAR),
            "bend": sum(r["bend_deg"] for r in ok), "rot": sum(r["rot_deg"] for r in ok),
            "end_max": max((r["end_err_deg"] for r in ok), default=math.nan),
            "p50": geo_pct(ms, 50), "p95": geo_pct(ms, 95), "max_ms": max(ms) if ms else math.nan,
            "active_s": start.get("active_s", math.nan),
            "rss_mb": rss.get("rss_kb_after", math.nan) / 1024.0}


def choose(tot: dict) -> tuple[str, str]:
    """README 1.4 규칙. (고른 갈래, 메모)."""
    cands = [v for v in LATTICE if v in tot]
    zero = [v for v in cands if tot[v]["fail"] == 0]
    note = "실패 0인 Lattice 갈래 가운데"
    if not zero:
        least = min(tot[v]["fail"] for v in cands)
        zero = [v for v in cands if tot[v]["fail"] == least]
        note = f"실패 0인 Lattice 갈래가 없어 실패 호출이 가장 적은({least}) 갈래 가운데"
    best = min(zero, key=lambda v: (tot[v]["s"], tot[v]["gap_lt"], tot[v]["dlen"], LATTICE.index(v)))
    return best, note


def gate(t: dict) -> list[tuple[str, bool | None, str]]:
    # 길이 없는 다리는 틈 · 길이를 못 잰다: 그 다리가 있으면 "모든 다리" 두 관문은 판정 못 함(None)이다
    some = t["legs"] - t["legs_no_path"]
    every = None if t["legs_no_path"] else True
    return [("실패 0", t["fail"] == 0, str(t["fail"])),
            ("S자 합 0", t["s"] == 0, f"{t['s']:g}"),
            (f"모든 다리 몸 틈 ≥ {GAP_BAR} m", False if t["gap_lt"] else every,
             f"길 있는 {some}다리 가운데 {t['gap_lt']}개 미달, 최소 {t['gap_min']:.4f}, 길 없는 다리 {t['legs_no_path']}"),
            (f"모든 다리 길이 ≤ NavFn + {DLEN_BAR} m", False if t["dlen_gt"] else every,
             f"길 있는 {some}다리 가운데 {t['dlen_gt']}개 넘음, 길 없는 다리 {t['legs_no_path']}"),
            (f"p95 ≤ {P95_BAR:g} ms", t["p95"] <= P95_BAR, f"{t['p95']:.1f} ms")]


def f(x, nd=3):
    return "-" if isinstance(x, float) and math.isnan(x) else f"{x:.{nd}f}"


def main(folder: Path) -> int:
    legs, calls, done = per_leg(folder)
    with open(HERE / "per_leg.csv", "w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=COLS)
        w.writeheader()
        for row in legs.values():
            w.writerow({k: (round(v, 4) if isinstance(v, float) else v) for k, v in row.items()})
    tot = {v: totals(v, legs, calls, folder) for v in VARIANTS if calls.get(v)}
    out = ["# D2 헤드리스 길 비교 요약", "",
           f"원자료 `{folder.name}/`, 끝까지 돈 판: {'예' if done else '아니오(아래 rc 확인)'}. 정의는 README 1.3.", "",
           "## 갈래 합계", "",
           "| 갈래 | 다리 | 실패 호출 | 길 없는 다리 | S자 합 (S 다리) | 몸 틈 최소 m | 틈 < 0.015 다리 | 길이 합 m | "
           "NavFn 대비 길이 차 합 m (> 0.10 다리) | 꺾임 각 합 ° | 제자리 회전 합 ° | 끝 방향 오차 최대 ° | "
           "p50 ms | p95 ms | 최대 ms | 켜는 시간 s | RSS MB |",
           "|---|" + "---|" * 16]
    for v, t in tot.items():
        out.append(f"| {v} | {t['legs']} | {t['fail']} | {t['legs_no_path']} | {t['s']:g} ({t['s_legs']}) | "
                   f"{f(t['gap_min'], 4)} | {t['gap_lt']} | {f(t['length'])} | {f(t['dlen'])} ({t['dlen_gt']}) | "
                   f"{f(t['bend'], 0)} | {f(t['rot'], 0)} | {f(t['end_max'], 1)} | {f(t['p50'], 1)} | "
                   f"{f(t['p95'], 1)} | {f(t['max_ms'], 1)} | {f(t['active_s'], 1)} | {f(t['rss_mb'], 0)} |")
    best, note = choose(tot)
    g = gate(tot[best])
    out += ["", "## 고른 갈래(README 1.4)", "",
            f"{note} S자 합 → 몸 틈 < 0.015 다리 수 → NavFn 대비 길이 차 합 순서로 고른 갈래: **{best}**.", "",
            "| 관문 | 채움 | 값 |", "|---|---|---|"]
    out += [f"| {name} | {'판정 못 함' if ok is None else '예' if ok else '아니오'} | {val} |" for name, ok, val in g]
    leg_names = list(dict.fromkeys(leg for _, leg in legs))
    for title, col, nd in (("S자 수", "s_count", 0), ("몸 최소 틈 m", "gap_m", 4),
                           ("몸 최소 틈(가운데) m", "gap_mid_m", 4), ("길이 m", "length_m", 3),
                           ("NavFn 대비 길이 차 m", "dlen_m", 3), ("꺾임 각 합 °", "bend_deg", 0),
                           ("제자리 회전 합 °", "rot_deg", 0), ("끝 방향 오차 °", "end_err_deg", 1),
                           ("끝 위치 차 m(기록만)", "end_pos_m", 3),
                           ("실패 호출", "fail", 0), ("계획 시간 p50 ms", "p50_ms", 1)):
        out += ["", f"## 다리별: {title}", "", "| 다리 | " + " | ".join(tot) + " |", "|---|" + "---|" * len(tot)]
        for leg in leg_names:
            vals = []
            for v in tot:
                r = legs.get((v, leg))
                x = r[col] if r else math.nan
                vals.append(f(float(x), nd))
            out.append(f"| {leg} | " + " | ".join(vals) + " |")
    out += ["", "## 가장 좁은 자세(갈래마다 몸 틈이 작은 다리 5개)", ""]
    for v in tot:
        rows = sorted((r for (vv, _), r in legs.items() if vv == v and not math.isnan(r["gap_m"])),
                      key=lambda r: r["gap_m"])[:5]
        out.append(f"- {v}: " + "; ".join(f"{r['leg']} {r['gap_m']:.4f} m at {r['gap_at']}" for r in rows))
    print("\n".join(out))
    block = bench_params.chosen_block(best)
    (HERE / "chosen_lattice.yaml").write_text(
        f"# D2 헤드리스(README 1.4 규칙)로 고른 갈래 {best}. goal 방향 규칙: "
        f"{bench_params.VARIANTS[best][1]} (g2 = E-1 · E-2 · E-3만 원래 방향, 그 밖은 출발 → 도착 방향을 보냄)\n"
        "# lattice_filepath는 이 PC WSL 경로다. Gazebo 판에서 쓸 자리로 바꾼다\n"
        + yaml.safe_dump(block, sort_keys=False), encoding="utf-8")
    if not done:
        return 2
    return 0 if all(ok for _, ok, _ in g) else 1


if __name__ == "__main__":
    sys.exit(main(Path(sys.argv[1])))
