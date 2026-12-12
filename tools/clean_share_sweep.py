"""clean_share 켬/끔을 같은 seed의 머리 없는 세계에서 돌려 막힘 · 닿음 · 옆 지나감을 잰다.

    python3 tools/clean_share_sweep.py --on clean_share=true                 # off, on 판 seed 1~40
    python3 tools/clean_share_sweep.py --on clean_share=true --on clean_share_width_m=0.5 \\
        --seeds 1 2 3 --jobs 4 --json out.json --md out.md
    python3 tools/clean_share_sweep.py -c off --seeds 1 2 3 4 5 --jobs 4     # 끔 판만
    python3 tools/clean_share_sweep.py --compare-baseline --json before.json # 끔 판 지문
    python3 tools/clean_share_sweep.py --compare-baseline --baseline before.json  # 지문 비교

판: cleaner_defer_sweep의 fleet 판과 같다(v7, 운반 pode1(P-2) · pode2(P-3) + 청소 pode3(P-1)).
주문이 다 끝나고 청소 첫 바퀴가 끝나면 멈춘다. 상한 LIMIT_S, 관제 사건이 STALL_S 동안 없으면 막힘.

끝 코드: 판정 조건(on이 있으면 on, 없으면 off)의 막힘 0, 닿은 걸음 0, 모든 판 끝남이면 0, 아니면 1.
--compare-baseline: --baseline이 주어지면 seed마다 지문이 모두 같을 때 0, 아니면 1.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import sys
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from cleaner_defer_sweep import CLEANER, LIMIT_S, STALL_S, TRANSPORTS, map_line  # noqa: E402

LAYOUT = "v7"
# 몸 사각형(base_footprint 틀, 진행 방향 x): coverage.FOOTPRINT를 감싸는 상자
BODY_X = (-0.076, 0.040)
BODY_HALF_Y = 0.056
# 옆 지나감: 서쪽 빈 바닥 안에서 운반 로봇 중심이 청소 로봇 중심에 이만큼 가까운 거리 극소점
WEST_BOX = (0.0, 0.20, 0.654, 0.754)  # x0, y0, x1, y1
PASS_NEAR_M = 0.40
PASS_CARRIER_MPS = 0.03  # 그때 운반 로봇이 이만큼 이상 움직이고
PASS_CLEANER_MPS = 0.02  # 청소 로봇도 이만큼 이상 움직이며
PASS_YIELD_S = 2.0  # 이 시간 안에 그 운반 로봇을 말한 CLEAN_YIELD가 없다
COUNT_CODES = ("CLEAN_STUCK", "CLEAN_YIELD", "CLEAN_LINE_DEFERRED", "CLEAN_LINE_SKIPPED",
               "ZONE_WAIT")
OFF, ON = "off", "on"


# ---- 순수 계산 ----
def body_corners(x: float, y: float, yaw: float) -> list[tuple[float, float]]:
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * bx - s * by, y + s * bx + c * by)
            for bx, by in ((BODY_X[1], BODY_HALF_Y), (BODY_X[0], BODY_HALF_Y),
                           (BODY_X[0], -BODY_HALF_Y), (BODY_X[1], -BODY_HALF_Y))]


def _seg_point(p, a, b) -> float:
    ax, ay = b[0] - a[0], b[1] - a[1]
    L = ax * ax + ay * ay
    u = 0.0 if L == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * ax + (p[1] - a[1]) * ay) / L))
    return math.dist(p, (a[0] + u * ax, a[1] + u * ay))


def poly_gap(p: list, q: list) -> float:
    """두 볼록 다각형 사이 거리. 겹치면 분리축 위 가장 얕은 겹침의 음수, 맞닿으면 0."""
    least = math.inf
    for poly in (p, q):
        for i in range(len(poly)):
            (x0, y0), (x1, y1) = poly[i], poly[(i + 1) % len(poly)]
            nx, ny = y1 - y0, x0 - x1
            n = math.hypot(nx, ny)
            nx, ny = nx / n, ny / n
            a = [px * nx + py * ny for px, py in p]
            b = [px * nx + py * ny for px, py in q]
            sep = max(min(b) - max(a), min(a) - max(b))
            if sep >= 0:
                break
            least = min(least, -sep)
        else:
            continue
        # 나누는 축이 있다: 꼭짓점과 변 사이 가장 짧은 거리
        return min(min(_seg_point(v, w[i], w[(i + 1) % len(w)]) for i in range(len(w))
                       for v in u) for u, w in ((p, q), (q, p)))
    return -least


def body_gap(a: tuple, b: tuple) -> float:
    """(x, y, yaw) 두 로봇의 몸 사각형 사이 거리(겹치면 음수)."""
    return poly_gap(body_corners(*a), body_corners(*b))


def speeds(xy: list, dt: float) -> list[float]:
    """걸음마다 바로 앞 걸음에서 온 거리 / dt (첫 걸음 0)."""
    return [0.0] + [math.dist(xy[i - 1], xy[i]) / dt for i in range(1, len(xy))]


def in_box(p, box=WEST_BOX) -> bool:
    return box[0] <= p[0] <= box[2] and box[1] <= p[1] <= box[3]


def local_minima(d: list[float]) -> list[int]:
    """거리 극소점의 첫 걸음. 같은 값이 이어지는 평지는 양쪽이 더 클 때 첫 걸음 하나로 센다.
    양 끝 걸음은 극소점으로 보지 않는다."""
    out, i, n = [], 0, len(d)
    while i < n:
        j = i
        while j + 1 < n and d[j + 1] == d[i]:
            j += 1
        if 0 < i and j < n - 1 and d[i - 1] > d[i] < d[j + 1]:
            out.append(i)
        i = j + 1
    return out


def side_passes(ts, cleaner_xy, carrier_xy, yield_ts, dt) -> list[dict]:
    """운반 로봇 한 대의 옆 지나감 사건: 서쪽 빈 바닥 안 중심 거리 극소점이 PASS_NEAR_M 안이고,
    두 로봇 다 움직이며, 그 운반 로봇을 말한 CLEAN_YIELD가 ±PASS_YIELD_S 안에 없다."""
    d = [math.dist(a, b) for a, b in zip(cleaner_xy, carrier_xy, strict=True)]
    vc, vr = speeds(cleaner_xy, dt), speeds(carrier_xy, dt)
    out = []
    for i in local_minima(d):
        if (d[i] <= PASS_NEAR_M and in_box(carrier_xy[i]) and vr[i] >= PASS_CARRIER_MPS
                and vc[i] >= PASS_CLEANER_MPS
                and not any(abs(t - ts[i]) <= PASS_YIELD_S for t in yield_ts)):
            out.append({"t": round(ts[i], 1), "d": round(d[i], 4),
                        "at": [round(v, 3) for v in carrier_xy[i]]})
    return out


def verdict(runs: list[dict], base: list[dict] | None = None) -> bool:
    """판정 조건의 판이 모두 끝났고, 막힘 0, 닿은 걸음 0. base(같은 seed의 꺼짐 판)가 있으면
    세계가 몸이 닿기 직전에 세운 수(guard_stops, 관제 검사가 놓친 것)의 합이 base보다 많지 않다."""
    ok = all(r["finished"] and r["stalled_at"] is None and r["touch_ticks"] == 0 for r in runs)
    if base is not None:
        ok = ok and sum(r["guard_stops"] for r in runs) <= sum(r["guard_stops"] for r in base)
    return ok


def fingerprint(events: list, t_end: float) -> dict:
    """codes: (시각, 로봇, 사건 종류) 줄과 끝 시각. full: 거기에 사건 내용까지."""
    codes = hashlib.sha1()
    full = hashlib.sha1()
    for t, robot, code, detail in events:
        codes.update(f"{t:.1f} {robot} {code}\n".encode())
        full.update(f"{t:.1f} {robot} {code} {detail}\n".encode())
    tail = f"end {t_end:.1f}\n".encode()
    codes.update(tail)
    full.update(tail)
    return {"codes": codes.hexdigest()[:16], "full": full.hexdigest()[:16]}


# ---- 판 하나 ----
def run_one(condition: str, overrides: dict, seed: int) -> dict:
    import time

    from fake_robots.world.world import ZoneWorld

    started = time.monotonic()
    robots = {**TRANSPORTS, CLEANER: "P-1"}
    w = ZoneWorld(layout=LAYOUT, seed=seed, robots=robots, overrides=dict(overrides),
                  cleaners=(CLEANER,))
    carriers = list(TRANSPORTS)
    orders_end, lap_done, seen = None, False, 0
    last_event, stalled = 0.0, None
    ts, track = [], {n: [] for n in robots}
    min_centre = dict.fromkeys(carriers, math.inf)
    min_body = dict.fromkeys(carriers, math.inf)
    touch = Counter()
    while w.t < LIMIT_S:
        n_events = len(w.events)
        w.step()
        if len(w.events) > n_events:
            last_event = w.t
        elif w.t - last_event > STALL_S:
            stalled = last_event
            break
        ts.append(w.t)
        c = w.robots[CLEANER]
        for n, r in w.robots.items():
            track[n].append((r.x, r.y))
        for n in carriers:
            r = w.robots[n]
            if r.removed or c.removed:
                continue
            min_centre[n] = min(min_centre[n], math.dist((c.x, c.y), (r.x, r.y)))
            gap = body_gap((c.x, c.y, c.yaw), (r.x, r.y, r.yaw))
            min_body[n] = min(min_body[n], gap)
            touch[n] += gap <= 0
        if orders_end is None and w.orders_done():
            orders_end = w.t
        if not lap_done:
            lap_done = any(e.code == "CLEAN_LAP_DONE" for _, e in w.events[seen:])
            seen = len(w.events)
        if orders_end is not None and lap_done:
            break

    codes = Counter(e.code for _, e in w.events)
    passes = {}
    for n in carriers:
        yields = [t for t, e in w.events if e.code == "CLEAN_YIELD" and n in e.detail]
        passes[n] = side_passes(ts, track[CLEANER], track[n], yields, w.dt)
    events = [(t, e.robot, e.code, e.detail) for t, e in w.events]

    def rounded(d):
        return {n: (round(v, 4) if math.isfinite(v) else None) for n, v in d.items()}

    return {"condition": condition, "seed": seed, "overrides": overrides,
            "finished": stalled is None and orders_end is not None and lap_done,
            "stalled_at": stalled, "t_end": round(w.t, 1), "orders_end": orders_end,
            "orders_done": w.central.finished, "orders_total": w.central.total,
            "lap_done": lap_done, "counts": {k: codes[k] for k in COUNT_CODES},
            "min_centre": rounded(min_centre), "min_body_gap": rounded(min_body),
            "touch_ticks": sum(touch.values()), "touch_by": dict(touch),
            "side_passes": sum(len(v) for v in passes.values()), "side_pass_events": passes,
            "guard_stops": w.guard_stops, "fingerprint": fingerprint(events, w.t),
            "wall_s": round(time.monotonic() - started, 1)}


def _run(args):
    return run_one(*args)


# ---- 표 ----
def _min(values):
    values = [v for v in values if v is not None]
    return min(values) if values else None


def _f(v, digits=3) -> str:
    return "-" if v is None else f"{v:.{digits}f}"


def summary(runs: list[dict], base: list[dict] | None = None) -> dict:
    return {"runs": len(runs), "finished": sum(r["finished"] for r in runs),
            "stalled": [r["seed"] for r in runs if r["stalled_at"] is not None],
            "orders_done": sum(r["orders_done"] for r in runs),
            "orders_total": sum(r["orders_total"] for r in runs),
            "laps_done": sum(r["lap_done"] for r in runs),
            "counts": {k: sum(r["counts"][k] for r in runs) for k in COUNT_CODES},
            "min_centre": _min(v for r in runs for v in r["min_centre"].values()),
            "min_body_gap": _min(v for r in runs for v in r["min_body_gap"].values()),
            "touch_ticks": sum(r["touch_ticks"] for r in runs),
            "side_passes": sum(r["side_passes"] for r in runs),
            "guard_stops": sum(r["guard_stops"] for r in runs),
            "t_end_max": max(r["t_end"] for r in runs),
            "wall_s_mean": round(sum(r["wall_s"] for r in runs) / len(runs), 1),
            "pass": verdict(runs, base)}


def markdown(name: str, overrides: dict, runs: list[dict], base: list[dict] | None = None) -> str:
    s = summary(runs, base)
    changed = ", ".join(f"{k}={v}" for k, v in overrides.items()) or "-"
    lines = [f"### {name} ({changed})", "",
             "| 판 | 끝남 | 막힘 seed | 주문 | 바퀴 | " + " | ".join(COUNT_CODES)
             + " | 최소 중심 m | 최소 몸 틈 m | 닿은 걸음 | 옆 지나감 | 끝 s 최대 | 판당 실행 s |",
             "|" + "---|" * (15),
             f"| {s['runs']} | {s['finished']} | {s['stalled'] or '-'} "
             f"| {s['orders_done']}/{s['orders_total']} | {s['laps_done']} | "
             + " | ".join(str(s["counts"][k]) for k in COUNT_CODES)
             + f" | {_f(s['min_centre'])} | {_f(s['min_body_gap'])} | {s['touch_ticks']} "
             f"| {s['side_passes']} | {s['t_end_max']:.1f} | {s['wall_s_mean']:.1f} |"]
    bad = [r for r in runs if not r["finished"] or r["touch_ticks"]]
    if bad:
        lines += ["", "| seed | 끝남 | 막힌 시각 | 끝 s | 주문 | 바퀴 | 닿은 걸음 | 최소 몸 틈 m "
                  "| STUCK | 옆 지나감 |", "|" + "---|" * 10]
        for r in bad:
            lines.append(
                f"| {r['seed']} | {r['finished']} | {_f(r['stalled_at'], 1)} | {r['t_end']:.1f} "
                f"| {r['orders_done']}/{r['orders_total']} | {r['lap_done']} "
                f"| {r['touch_ticks']} | {_f(_min(r['min_body_gap'].values()))} "
                f"| {r['counts']['CLEAN_STUCK']} | {r['side_passes']} |")
    lines += ["", "판정: " + ("통과" if s["pass"] else "불합격")]
    return "\n".join(lines)


def compare(runs: list[dict], baseline: dict) -> list[str]:
    """seed마다 지금 지문과 기준 지문이 다른 줄. 한쪽에만 있는 seed도 다른 줄로 센다."""
    old = {r["seed"]: r["fingerprint"] for r in baseline["runs"]}
    now = {r["seed"]: r["fingerprint"] for r in runs}
    out = []
    for seed in sorted(set(old) | set(now)):
        before, after = old.get(seed), now.get(seed)
        if before != after:
            out.append(f"seed {seed}: {before} -> {after}")
    return out


def parse_sets(pairs: list[str]) -> dict:
    import yaml
    return {k: yaml.safe_load(v) for k, v in (p.split("=", 1) for p in pairs)}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--seeds", nargs="+", type=int, default=list(range(1, 41)))
    ap.add_argument("--jobs", type=int, default=0, help="프로세스 수(0: CPU 수)")
    ap.add_argument("-c", "--conditions", nargs="+", choices=[OFF, ON], default=[OFF, ON])
    ap.add_argument("--on", action="append", default=[], metavar="KEY=VALUE",
                    help="on 판에만 더할 관제 파라미터(예: clean_share=true). 여러 번 줄 수 있다")
    ap.add_argument("--compare-baseline", action="store_true",
                    help="off 판만 돌려 seed마다 지문을 찍는다")
    ap.add_argument("--baseline", type=Path, help="--compare-baseline: 비교할 앞선 json")
    ap.add_argument("--json", type=Path)
    ap.add_argument("--md", type=Path)
    args = ap.parse_args(argv)
    conditions = [OFF] if args.compare_baseline else args.conditions
    sets = {OFF: {}, ON: parse_sets(args.on)}
    if ON in conditions and sets[ON].get("clean_share") is not True:
        ap.error("on 판에는 --on clean_share=true가 있어야 한다(-c off로 끔 판만 돌릴 수 있다)")
    if ON in conditions and OFF not in conditions:
        ap.error("on 판은 같은 seed의 off 판과 함께 돌린다(guard_stops를 견준다)")
    tasks = [(c, sets[c], seed) for c in conditions for seed in args.seeds]
    with ProcessPoolExecutor(max_workers=args.jobs or None) as pool:
        runs = list(pool.map(_run, tasks))
    by = {c: [r for r in runs if r["condition"] == c] for c in conditions}
    base = {ON: by[OFF]} if ON in conditions else {}  # 켬 판정이 견줄 같은 seed 꺼짐 판
    text = [map_line({LAYOUT}, {}), ""]
    code = 0
    if args.compare_baseline:
        text += ["| seed | 끝 s | 사건 수 | 지문 codes | 지문 full |", "|---|---|---|---|---|"]
        text += [f"| {r['seed']} | {r['t_end']:.1f} | {sum(r['counts'].values())} "
                 f"| {r['fingerprint']['codes']} | {r['fingerprint']['full']} |" for r in runs]
        if args.baseline:
            diff = compare(runs, json.loads(args.baseline.read_text(encoding="utf-8")))
            text += ["", f"기준 {args.baseline}과 다른 seed: {len(diff)}", *diff]
            code = 1 if diff else 0
    else:
        for c in conditions:
            text += [markdown(c, sets[c], by[c], base.get(c)), ""]
        judged = ON if ON in conditions else OFF
        code = 0 if verdict(by[judged], base.get(judged)) else 1
        text.append(f"판정 조건 {judged}: 끝 코드 {code}")
    table = "\n".join(text)
    print(table)
    if args.md:
        args.md.write_text(table + "\n", encoding="utf-8")
    if args.json:
        args.json.write_text(json.dumps({"runs": runs,
                                         "summary": {c: summary(by[c], base.get(c)) for c in conditions}},
                                        ensure_ascii=False, indent=1), encoding="utf-8")
    return code


if __name__ == "__main__":
    sys.exit(main())
