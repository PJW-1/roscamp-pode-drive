#!/usr/bin/env python3
"""헤드리스 비교 표(좁은 틈 costmap, NavFn): python3 summarize.py <원자료 폴더>

갈래(old, new)마다 <갈래>.csv(호출마다), <갈래>.paths.jsonl(호출마다 길 점), <갈래>.rc를 읽는다.
끝 코드: 0 = new 실패 다리 0이고 old보다 많지 않음, 1 = 그렇지 않음(멈춤), 2 = 갈래가 끝까지 못 돎.
exp/smac2d-2026-12-10 results/2026-12-10/smac2d/headless/summarize.py를 옮겼다(갈래 이름과 판정만 바꿈).
"""
import csv
import gzip
import json
import math
import statistics
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import bench_params  # noqa: E402
import geometry as geo  # noqa: E402
import plan_compare as pc  # noqa: E402

VARIANTS = ("old", "new")
NAME = {"old": "옛 costmap(2.5 cm, 0.06)", "new": "좁은 틈 costmap(1 cm, 0.056)"}


def load(folder: Path, variant: str):
    """(호출 줄, 길 줄, 끝까지 돌았는지). 없으면 (None, None, False)."""
    path = folder / f"{variant}.csv"
    if not path.exists():
        return None, None, False
    with open(path, encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    for r in rows:
        r["ok"] = r["ok"] == "True"
    paths = []
    jp = folder / f"{variant}.paths.jsonl"
    gz = folder / f"{variant}.paths.jsonl.gz"  # 커밋한 원자료는 압축본이다
    text = (jp.read_text(encoding="utf-8") if jp.exists()
            else gzip.decompress(gz.read_bytes()).decode("utf-8") if gz.exists() else "")
    paths = [json.loads(line) for line in text.splitlines() if line.strip()]
    rc = folder / f"{variant}.rc"
    done = rc.exists() and rc.read_text().strip() == "0"
    return rows, paths, done


def leg_shapes(paths: list[dict], centers, res) -> dict:
    """다리마다 성공한 호출의 길 모양 값 중앙값: 길이, 장애물까지 최소 거리, 꺾임 수, 꺾임 각 합."""
    per = {}
    for p in paths:
        if not p["ok"]:
            continue
        pts = p["points"]
        n, ang = geo.bends(pts)
        per.setdefault(p["leg"], []).append((pc.path_length([tuple(q) for q in pts]),
                                             geo.min_obstacle_distance(pts, centers, res), n, ang,
                                             geo.min_obstacle_distance(geo.interior(pts), centers, res)))
    out = {}
    for leg, vals in per.items():
        cols = list(zip(*vals, strict=True))
        out[leg] = {"length_m": statistics.median(cols[0]), "clear_m": statistics.median(cols[1]),
                    "bends": statistics.median(cols[2]), "bend_deg": statistics.median(cols[3]),
                    "clear_mid_m": statistics.median(cols[4]),
                    "calls": len(vals)}
    return out


def totals(rows: list[dict], shapes: dict) -> dict:
    ok = [r for r in rows if r["ok"]]
    ms = [float(r["plan_ms"]) for r in ok]
    legs = list(dict.fromkeys(r["leg"] for r in rows))
    failed = [leg for leg in legs if not any(r["ok"] for r in rows if r["leg"] == leg)]
    sh = list(shapes.values())
    return {"calls": len(rows), "fail_calls": len(rows) - len(ok), "legs": len(legs),
            "failed_legs": failed,
            "p50_ms": pc.percentile(ms, 50), "p95_ms": pc.percentile(ms, 95),
            "max_ms": max(ms) if ms else math.nan,
            "length_m": sum(s["length_m"] for s in sh),
            "clear_min_m": min((s["clear_m"] for s in sh), default=math.nan),
            "clear_mean_m": statistics.mean([s["clear_m"] for s in sh]) if sh else math.nan,
            "bends": sum(s["bends"] for s in sh), "bend_deg": sum(s["bend_deg"] for s in sh),
            "clear_mid_min_m": min((s["clear_mid_m"] for s in sh if math.isfinite(s["clear_mid_m"])),
                                   default=math.nan),
            "clear_mid_mean_m": (statistics.mean(v) if (v := [s["clear_mid_m"] for s in sh
                                                              if math.isfinite(s["clear_mid_m"])])
                                 else math.nan)}


def _f(x, fmt):
    return "-" if x is None or (isinstance(x, float) and math.isnan(x)) else format(x, fmt)


def report(folder: Path) -> tuple[str, int]:
    centers, res = geo.occupied_cells(bench_params.MAP)
    data, done = {}, {}
    for v in VARIANTS:
        rows, paths, ok = load(folder, v)
        if rows is not None:
            data[v] = (rows, leg_shapes(paths, centers, res))
        done[v] = ok
    lines = ["| 갈래 | 끝까지 | 호출 | 실패 호출 | 실패 다리 | p50 ms | p95 ms | 최대 ms | 길이 합 m | "
             "장애물까지 최소 m(다리 최소 · 평균) | 끝 10 cm 뺀 장애물까지 m(다리 최소 · 평균)* | 꺾임 수 합 | 꺾임 각 합 ° |",
             "|---|---|---|---|---|---|---|---|---|---|---|---|---|"]
    tot = {}
    for v in VARIANTS:
        if v not in data:
            lines.append(f"| {NAME[v]} | 아니오(기록 없음) | - | - | - | - | - | - | - | - | - | - | - |")
            continue
        t = tot[v] = totals(*data[v])
        lines.append(f"| {NAME[v]} | {'예' if done[v] else '아니오'} | {t['calls']} | {t['fail_calls']} | "
                     f"{len(t['failed_legs'])} / {t['legs']} | {_f(t['p50_ms'], '.1f')} | "
                     f"{_f(t['p95_ms'], '.1f')} | {_f(t['max_ms'], '.1f')} | {_f(t['length_m'], '.3f')} | "
                     f"{_f(t['clear_min_m'], '.3f')} · {_f(t['clear_mean_m'], '.3f')} | "
                     f"{_f(t['clear_mid_min_m'], '.3f')} · {_f(t['clear_mid_mean_m'], '.3f')} | "
                     f"{_f(t['bends'], '.0f')} | {_f(t['bend_deg'], '.0f')} |")
    lines += ["", "### 다리마다(성공한 호출의 중앙값, old · new)", "",
              "| 다리 | 실패 호출 | p95 ms | 길이 m | 장애물까지 m | 끝 10 cm 뺀 장애물까지 m* | 꺾임 수 | 꺾임 각 ° |",
              "|---|---|---|---|---|---|---|---|"]
    legs = list(dict.fromkeys(r["leg"] for v in data for r in data[v][0]))
    for leg in legs:
        cells = {k: [] for k in ("fail", "p95", "len", "clear", "mid", "bends", "deg")}
        for v in VARIANTS:
            if v not in data:
                for k in cells:
                    cells[k].append("-")
                continue
            rows, shapes = data[v]
            lr = [r for r in rows if r["leg"] == leg]
            ms = [float(r["plan_ms"]) for r in lr if r["ok"]]
            s = shapes.get(leg, {})
            cells["fail"].append(str(sum(not r["ok"] for r in lr)))
            cells["p95"].append(_f(pc.percentile(ms, 95), ".1f"))
            cells["len"].append(_f(s.get("length_m", math.nan), ".3f"))
            cells["clear"].append(_f(s.get("clear_m", math.nan), ".3f"))
            cells["mid"].append(_f(s.get("clear_mid_m", math.nan), ".3f"))
            cells["bends"].append(_f(s.get("bends", math.nan), ".0f"))
            cells["deg"].append(_f(s.get("bend_deg", math.nan), ".0f"))
        lines.append(f"| {leg} | " + " | ".join(" · ".join(cells[k]) for k in cells) + " |")
    if not all(done.get(v) for v in VARIANTS):
        verdict, code = "갈래가 끝까지 돌지 못함: 판정 불가, 멈춤", 2
    elif tot["new"]["failed_legs"]:
        verdict, code = (f"new 실패 다리 {len(tot['new']['failed_legs'])}개"
                         f"({', '.join(tot['new']['failed_legs'])}): Gazebo 회귀로 가지 않고 멈춤"), 1
    else:
        verdict, code = "new 실패 다리 0: Gazebo 회귀로 감(나머지 값은 기록만)", 0
    lines += ["", "\\* 판 뒤에 더한 기록(판정과 무관): 길 양 끝 10 cm 안의 점을 뺀 최소 거리. "
              "끝점(노드 자리)이 최소 거리를 정해 두 갈래가 같게 나오는 것을 피하려고 더했다.",
              "", f"헤드리스 판정: **{verdict}**"]
    return "\n".join(lines), code


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if len(argv) != 1:
        sys.exit("usage: summarize.py <원자료 폴더>")
    text, code = report(Path(argv[0]))
    print(text)
    return code


if __name__ == "__main__":
    sys.exit(main())
