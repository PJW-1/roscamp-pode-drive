#!/usr/bin/env python3
"""Gazebo 주문 판 셈(기준 ../README.md B). 접촉 · 주문 · 격리 · 유효 판정은 계획기 주문 판의 judge.py 그대로 쓴다.
judge.py <판 폴더>                verdict.json을 쓰고 한 줄로 찍는다
judge.py --valid <판 폴더>        유효하면 0, 아니면 1
judge.py --stopped <묶음> <칸>    그 칸에 같은 실패가 두 번이면 0(무효 판의 접촉도 센다)
judge.py --table <묶음>           표와 판정"""
from __future__ import annotations

import importlib.util
import json
import math
import statistics as st
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ORDERS = HERE.parents[2] / "2026-12-17/planner/orders/judge.py"
spec = importlib.util.spec_from_file_location("orders_judge", ORDERS)
oj = importlib.util.module_from_spec(spec)
spec.loader.exec_module(oj)
sys.path.insert(0, str(HERE))
import stand  # noqa: E402

CELLS, RUNS, STEP = ("off", "on"), 3, 0.1


def read_events(folder) -> list:
    """bag의 /central/events: (때, 로봇, 코드, 글). 때는 참 자세와 같은 시계다."""
    import rosbag2_py as rb
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    reader = rb.SequentialCompressionReader()
    reader.open(rb.StorageOptions(uri=str(folder / "bag"), storage_id="mcap"), rb.ConverterOptions("", ""))
    kind = {t.name: t.type for t in reader.get_all_topics_and_types()}["/central/events"]
    reader.set_filter(rb.StorageFilter(topics=["/central/events"]))
    out = []
    while reader.has_next():
        _, raw, ns = reader.read_next()
        msg = deserialize_message(raw, get_message(kind))
        out.append((ns * 1e-9, msg.source, msg.code, msg.detail))
    return out


def cleaner_side(truth, events) -> dict:
    """청소 로봇이 운반 로봇 때문에 선 시간과, 운반 로봇이 청소 로봇 옆을 지난 때들(자세는 0.1 s마다 이음)."""
    fine = {r: {p[0]: p for p in oj.dense(truth[r], STEP)} for r in oj.ROBOTS}
    ticks = sorted(set.intersection(*(set(f) for f in fine.values())))
    track = {r: [(n * STEP, *fine[r][n][1:]) for n in ticks] for r in oj.ROBOTS}
    stood, idle = stand.stand_s(track[stand.CLEANER], events, [track[r] for r in oj.CARRIERS])
    body, near = oj.mt.footprint(), []
    for r in oj.CARRIERS:
        gaps, speeds = [], [math.inf]
        for (_, *p), (_, *q) in zip(track[r], track[stand.CLEANER], strict=True):
            gaps.append(oj.mv.poly_dist(oj.mv.to_world(body, *p), oj.mv.to_world(body, *q)) if math.dist(p[:2], q[:2]) <= 0.4 else math.inf)
        speeds += [math.dist(a[1:3], b[1:3]) / STEP for a, b in zip(track[r], track[r][1:], strict=False)]
        near += [{"robot": r, **p} for p in stand.passes([p[0] for p in track[r]], gaps, speeds)]
    return {"cleaner_stood_s": stood, "cleaner_idle_s": idle, "passes": sorted(near, key=lambda p: p["t"])}


def touches(folder) -> list:
    """무효 판의 접촉. 유효 판은 oj.judge가 같은 식으로 센다. 기록을 못 읽으면 그렇게 적는다."""
    try:
        truth, _ = oj.read_bag(folder)
        body, things = oj.mt.footprint(), {"walls": oj.mt.arena_rects(), **{n: [r] for n, r in oj.boxes(folder).items()}}
    except Exception as e:  # noqa: BLE001  기록이 깨진 판
        return [f"기록 못 읽음: {type(e).__name__}"]
    names = [r for r in oj.ROBOTS if truth.get(r)]
    fine = {r: oj.dense(truth[r], 0.005) for r in names}
    low = {f"{r}:{n}": oj.clearance(truth[r] + oj.dense(truth[r]), body, rects) for r in names for n, rects in things.items()}
    low |= {f"{a}:{b}": oj.between(fine[a], fine[b], body) for i, a in enumerate(names) for b in names[i + 1:]}
    return sorted(k for k, d in low.items() if d <= 0.0)


def judge(folder) -> dict:
    verdict, _ = oj.judge(folder)
    if not verdict["valid"]:
        return {**verdict, "contacts": touches(folder)}
    truth, _ = oj.read_bag(folder)
    return {**verdict, **cleaner_side(truth, read_events(folder))}


def table(root) -> str:
    q = {c: oj.runs(root, c) for c in CELLS}
    rows = ["| 판 | 실시간 비 | 접촉 | 출고 | 격리 | 주문 시간(s) | 끝난 때(s) | 청소 로봇이 운반 로봇 때문에 선 시간(s) | 그중 0.30 m 밖(s) "
            "| 운반 로봇이 옆을 지난 횟수 | 그때 최소 몸 틈(cm) | 그때 운반 로봇이 선 시간(s) | 서 있는 운반 로봇 옆에 청소 로봇이 온 횟수 · 최소 몸 틈(cm) |",
            "|" + "---|" * 13]
    for c in CELLS:
        for k, v in enumerate(q[c], 1):
            went, sat = ([p for p in v["passes"] if p["moved"] == m] for m in (True, False))
            gap, near = (min((p["min_gap"] for p in ps), default=math.nan) for ps in (went, sat))
            rows.append(f"| {c} {k} | {v['rtf']} | {', '.join(v['contacts']) or 0} | {v['shipped']}/6 | {v['isolated']} | {v['order_s']} | {v['duration_s']:.0f} "
                        f"| {v['cleaner_stood_s']} | {v['cleaner_idle_s']} | {len(went)} | {gap * 100:.1f} | {sum(p['stood_s'] for p in went):.1f} | {len(sat)} · {near * 100:.1f} |")
    if any(len(q[c]) < RUNS for c in CELLS):
        return "\n".join([*rows, "", f"유효 판 끔 {len(q['off'])} · 켬 {len(q['on'])}: {RUNS}판씩 있어야 판정한다. 판정 못 함(통과 아님)"])
    stood = {c: st.mean(v["cleaner_stood_s"] for v in q[c]) for c in CELLS}
    ratio = oj.mean_order_s(q["on"]) / oj.mean_order_s(q["off"])
    checks = [("켬 접촉 0", not any(v["contacts"] for v in q["on"])),
              (f"주문 시간 평균 끔의 {ratio:.3f}배(1.2배 안)", all(v["all_shipped"] for v in q["on"]) and ratio <= 1.2),
              (f"청소 로봇이 운반 로봇 때문에 선 시간 평균 {stood['off']:.1f} -> {stood['on']:.1f} s(짧아야 함)", stood["on"] < stood["off"])]
    return "\n".join([*rows, "", f"판정: {'통과' if all(ok for _, ok in checks) else '미달'}",
                      *(f"- {name}: {'통과' if ok else '미달'}" for name, ok in checks)])


def main():
    args = sys.argv[1:]
    if args[0] == "--table":
        return print(table(args[1]))
    if args[0] == "--valid":
        f = Path(args[1]) / "verdict.json"
        sys.exit(0 if f.exists() and json.loads(f.read_text())["valid"] else 1)
    if args[0] == "--stopped":
        said = [json.loads(f.read_text()) for f in Path(args[1]).glob(f"{args[2]}_[0-9]*/verdict.json")]
        kinds = [k for v in said for k in (v["fails"] if v["valid"] else ["접촉"] * any(":" in c and "기록" not in c for c in v["contacts"]))]
        sys.exit(0 if any(kinds.count(k) >= 2 for k in kinds) else 1)
    verdict = judge(Path(args[0]))
    (Path(args[0]) / "verdict.json").write_text(json.dumps(verdict, ensure_ascii=False, indent=1))
    print(json.dumps(verdict, ensure_ascii=False))


if __name__ == "__main__":
    main()
