#!/usr/bin/env python3
"""주문 판 셈(기준 ../README.md 6절).
judge.py <판 폴더>                 verdict.json, legs.csv를 쓰고 한 판 요약을 찍는다
judge.py --valid <판 폴더>         유효하면 0, 아니면 1
judge.py --stopped <묶음> <칸>     그 칸에 같은 실패가 두 번이거나 3판까지 돌았으면 0
judge.py --table <묶음>            칸끼리 견준 표
접촉 = 몸 다각형과 상자 · 진열대 · 벽 · 다른 로봇의 실제 거리 ≤ 0(gz 참 자세)."""
import csv
import gzip
import json
import math
import re
import statistics as st
import sys
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]
sys.path.insert(0, str(ROOT / "tools/nav_bench"))
import metrics as mt  # noqa: E402
import movers as mv  # noqa: E402

ROBOTS, CLEANER = ("pode1", "pode2", "pode3"), "pode3"
CARRIERS = tuple(r for r in ROBOTS if r != CLEANER)
LOG = re.compile(r"\[(\d+\.\d+)\] \[(pode\d)\.(plan_keep|planner_server)\]: (.*)")
AISLES = {"middle": (0.404, 0.754), "south": (0.0, 0.364), "express": (0.794, 0.98)}
AISLE_X = (0.704, 1.574)  # 진열대 옆 구간. 틈으로 건너가면 "south+middle"처럼 둘이 적힌다
CELLS = ("navfn", "smac4", "lattice")
RUNS = 3  # 칸마다 판 수(사용자 12-17 19:41, 5판에서 줄임)


# ---- 읽기 ----
def boxes(folder):
    data = yaml.safe_load((folder / "obstacles.yaml").read_text())  # 그 판이 놓은 자리(run.sh가 베껴 둠)
    lx, ly = data["size_m"][:2]
    return {n: mv.rect(x - lx / 2, y - ly / 2, x + lx / 2, y + ly / 2) for n, (x, y) in data["boxes"].items()}


def read_bag(folder):
    import rosbag2_py as rb
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    reader = rb.SequentialCompressionReader()
    reader.open(rb.StorageOptions(uri=str(folder / "bag"), storage_id="mcap"), rb.ConverterOptions("", ""))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
    truth, plans = {r: [] for r in ROBOTS}, {r: [] for r in ROBOTS}
    while reader.has_next():
        topic, raw, ns = reader.read_next()
        robot, _, kind = topic[1:].partition("/")
        # 길 유지를 끈 청소 로봇은 계획기가 낸 길을 그대로 쓴다
        if robot not in truth or kind not in ("sim/truth", "plan" if robot == CLEANER else "plan_kept"):
            continue
        msg = deserialize_message(raw, types[topic])
        if kind != "sim/truth":
            plans[robot].append((ns * 1e-9, [(p.pose.position.x, p.pose.position.y) for p in msg.poses]))
        else:
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            truth[robot].append((ns * 1e-9, p.x, p.y, 2.0 * math.atan2(q.z, q.w)))
    return truth, plans


def aisles_of(points):
    """길이나 궤적이 동쪽 진열대 옆 구간을 지나간 통로들(지난 차례)."""
    out = []
    for x, y in points:
        name = next((n for n, (a, b) in AISLES.items() if a <= y <= b), None)
        if name and AISLE_X[0] <= x <= AISLE_X[1] and (not out or out[-1] != name):
            out.append(name)
    return "+".join(out) or "-"


# ---- 다리: 끝 점이 같은 길이 이어지는 동안 ----
def legs_of(plans):
    legs = []
    for t, pts in plans:
        if not pts:
            continue
        if not legs or math.dist(legs[-1]["goal"], pts[-1]) > 0.05 or t - legs[-1]["t1"] > 10.0:
            legs.append({"t0": t, "goal": pts[-1], "first": pts, "t1": t, "plans": []})
        legs[-1]["t1"] = t
        legs[-1]["plans"].append((t, aisles_of(pts)))
    for leg, after in zip(legs, [*legs[1:], None], strict=True):
        leg["t1"] = min(leg["t1"] + 5.0, after["t0"] if after else math.inf)
    return legs


def swaps_of(leg, now):
    """앞 길에 없던 통로로 길이 옮겨 간 때와 까닭(키퍼가 바꿈, 계획 실패 뒤 다시 냄, 그 밖)."""
    out = []
    for (_, old), (t, new) in zip(leg["plans"], leg["plans"][1:], strict=False):
        if not set(new.split("+")) - {"-"} - set(old.split("+")):
            continue
        near = [s for at, _, s in now if t - 5.0 <= at <= t + 0.1]
        why = next((s[s.rfind("("):] for s in near if s.startswith("changed the route")),
                   "(plan failed, sent again)" if any("plugin failed" in s for s in near) else "(new request)")
        out.append(f"+{t - leg['t0']:.1f}s {old}->{new} {why}")
    return " | ".join(out)


def clearance(track, body, rects):
    return min((mv.poly_dist(mv.to_world(body, x, y, yaw), r) for _, x, y, yaw in track for r in rects), default=math.inf)


def dense(track, step=0.02):
    """표본 사이를 step(s)마다 이은 자세. 시각을 step의 배수에 맞춰 로봇끼리 같은 때를 견준다."""
    out, k = [], 0
    for n in range(math.ceil(track[0][0] / step), math.floor(track[-1][0] / step) + 1):
        t = n * step
        while k + 2 < len(track) and track[k + 1][0] < t:
            k += 1
        a, b = track[k], track[k + 1]
        u = (t - a[0]) / (b[0] - a[0]) if b[0] > a[0] else 0.0
        turn = math.remainder(b[3] - a[3], math.tau)
        out.append((n, a[1] + u * (b[1] - a[1]), a[2] + u * (b[2] - a[2]), a[3] + u * turn))
    return out


def between(a, b, body):
    """두 로봇 몸 사이의 최소 거리(dense로 이은 자세). 중심이 0.3 m 넘게 떨어진 때는 건너뛴다."""
    other, low = {p[0]: p for p in b}, math.inf
    for n, x, y, yaw in a:
        q = other.get(n)
        if q and math.dist((x, y), q[1:3]) <= 0.3:
            low = min(low, mv.poly_dist(mv.to_world(body, x, y, yaw), mv.to_world(body, *q[1:])))
    return low


def log_text(folder):
    """launch.log. 저장소에 둔 기록은 .gz다."""
    f = folder / "launch.log"
    return f.read_text(errors="replace") if f.exists() else gzip.open(f"{f}.gz", "rt", errors="replace").read()


def unproven(folder, truth, placed, end):
    """접촉을 셀 수 없는 판의 까닭: 참 자세 기록이 비거나 1 s 넘게 끊김, 상자를 다 놓기 전에 로봇이 움직임, 판이 끝나기 전에 기록이 끝남."""
    for robot, track in truth.items():
        if not track:
            return f"no truth of {robot}"
        hole = max((b[0] - a[0] for a, b in zip(track, track[1:], strict=False)), default=math.inf)
        if track[-1][0] < end:
            return f"truth of {robot} ends {end - track[-1][0]:.1f} s before the run"
        if hole > 1.0:
            return f"truth of {robot} stops for {hole:.1f} s"
        moved = next((p[0] for p in track if math.dist(p[1:3], track[0][1:3]) > 0.02), math.inf)
        if len(placed) < len(boxes(folder)) or max(placed) > moved or track[0][0] > moved - 1.0:
            return f"{robot} moved before the boxes were placed or the recording began"
    return ""


# ---- 한 판 ----
def judge(folder):
    read = lambda n: json.loads((folder / n).read_text()) if (folder / n).exists() else {}  # noqa: E731
    summary, check = read("summary.json"), read("fleet_check.json")
    rtf = check.get("real_time_factor")
    if not summary or rtf is None or rtf < 0.9:
        return {"valid": False, "why": f"summary {bool(summary)}, real time factor {rtf}"}, []
    said = [(float(m[1]), m[2], m[3], m[4]) for m in LOG.finditer(log_text(folder))]
    truth, plans = read_bag(folder)
    why = unproven(folder, truth, [float(t) for t in re.findall(r"^placed .* t (\d+\.\d+)$", (folder / "place.txt").read_text(), re.M)],
                   float(re.search(r"\[(\d+\.\d+)\] \[scenario_monitor\]: scenario (?:PASS|FAIL)", log_text(folder))[1]))
    if why:
        return {"valid": False, "why": why}, []
    body, statics, box = mt.footprint(), mt.arena_rects(), boxes(folder)
    low, fine = {}, {r: dense(truth[r], 0.005) for r in ROBOTS}  # 로봇끼리는 5 ms
    for r in ROBOTS:
        seen = truth[r] + dense(truth[r])  # 움직이지 않는 것은 기록된 자세와 그 사이 20 ms 자세 모두
        low[f"{r}:walls"] = clearance(seen, body, statics)
        for name, rect in box.items():
            low[f"{r}:{name}"] = clearance(seen, body, [rect])
    for i, a in enumerate(ROBOTS):
        for b in ROBOTS[i + 1:]:
            low[f"{a}:{b}"] = between(fine[a], fine[b], body)
    asked = {o["id"]: o["at_s"] for o in yaml.safe_load(
        (HERE / "gz_v7_6.yaml").read_text())["orders"]}
    with open(folder / "events.csv") as f:
        shipped = {e["detail"].split()[0]: float(e["time_s"]) for e in csv.DictReader(f) if e["code"] == "ORDER_SHIPPED"}
    took = [shipped[i] - asked[i] for i in asked if i in shipped]
    rows = []
    for r in ROBOTS:
        mine = [(t, node, text) for t, who, node, text in said if who == r]
        for leg in legs_of(plans[r]):
            track = [p for p in truth[r] if leg["t0"] <= p[0] <= leg["t1"]]
            now = [(t, n, s) for t, n, s in mine if leg["t0"] - 1.0 <= t <= leg["t1"]]
            changes = [(t, s) for t, n, s in now if n == "plan_keep" and s.startswith("changed the route")]
            rows.append(dict(
                robot=r, t0=round(leg["t0"], 1), t_s=round(leg["t1"] - leg["t0"], 1), goal="({:.2f}, {:.2f})".format(*leg["goal"]),
                first_plan=aisles_of(leg["first"]), drove=aisles_of([p[1:3] for p in track]), changes=len(changes),
                why=" | ".join(f"+{t - leg['t0']:.1f}s {s}" for t, s in changes), aisle_swaps=swaps_of(leg, now),
                lattice=sum(s.startswith("blocked: LatticeOnBlock") for _, n, s in now if n == "plan_keep"),
                plan_fail=sum("GridBased plugin failed" in s for _, _, s in now),
                **{f"min_{n}_cm": round(clearance(track, body, [rect]) * 100, 1) if track else "" for n, rect in box.items()}))
    def count(text, robots=CARRIERS):
        return sum(text in s for _, who, _, s in said if who in robots)
    checks = summary.get("checks", {})
    v = dict(valid=True, rtf=round(rtf, 3), contacts=sorted(k for k, d in low.items() if d <= 0.0),
             shipped=summary.get("orders_shipped"), all_shipped=len(took) == len(asked) == summary.get("orders_shipped"),
             isolated=checks.get("robots_isolated", {}).get("value"), duration_s=summary.get("duration_s"),
             order_s=round(st.mean(took), 1) if took else None,
             plan_fail=count("GridBased plugin failed", ROBOTS), changed=count("changed the route"),
             carrier_plan_fail=count("GridBased plugin failed"),
             cleaner_plan_fail=count("GridBased plugin failed", [CLEANER]),
             lattice_called=sum(node == "plan_keep" and s.startswith("blocked: LatticeOnBlock") for _, who, node, s in said if who in CARRIERS), lattice_fail=count("LatticeOnBlock plugin failed"),
             min_cm={k: round(d * 100, 1) for k, d in low.items() if math.isfinite(d)})
    v["fails"] = [n for n, bad in (("접촉", v["contacts"]), ("출고", not v["all_shipped"]), ("격리", v["isolated"] != 0)) if bad]
    return v, rows


# ---- 칸끼리 ----
def runs(root, cell):
    out = []
    for f in sorted(Path(root).glob(f"{cell}_[0-9]*/verdict.json")):
        v = json.loads(f.read_text())
        if v["valid"]:
            out.append(v)
    return out


def mean_order_s(rows):
    """출고가 하나도 없는 칸은 nan(주문 시간 미달)."""
    took = [v["order_s"] for v in rows if v["order_s"]]
    return st.mean(took) if took else math.nan


def table(root):
    base = runs(root, "navfn")
    print("| 칸 | 판 | 접촉 판 | 출고 못 한 판 | 격리 판 | 주문 시간 평균 | 끝난 시각 | 길 못 만듦 | 키퍼 길 바꿈 | 라티스 부름/실패 |\n|" + "---|" * 10)
    for cell in CELLS:
        got = runs(root, cell)
        if not got:
            continue
        def total(k, rows=got):
            return sum(v[k] for v in rows)
        time_s = mean_order_s(got)
        print(f"| {cell} | {len(got)} | {sum(bool(v['contacts']) for v in got)} | {sum(not v['all_shipped'] for v in got)}"
              f" | {sum(v['isolated'] != 0 for v in got)} | {time_s:.1f} s | {st.mean(v['duration_s'] for v in got):.0f} s"
              f" | {total('plan_fail')} | {total('changed')} | {total('lattice_called')}/{total('lattice_fail')} |")
        if cell == "navfn" or not base:
            continue
        ratio = time_s / mean_order_s(base)
        bars = {"접촉 0": not any(v["contacts"] for v in got), "출고": all(v["all_shipped"] for v in got),
                "격리 0": all(v["isolated"] == 0 for v in got), f"주문 시간 {ratio:.3f}배": ratio <= 1.2}
        for key, name in (("plan_fail", "길 못 만듦"), ("changed", "키퍼 길 바꿈")):
            a, b = total(key) / len(got) * len(base), total(key, base)  # 판 수가 다르면 NavFn 판 수로 맞춘다
            bars[f"{name} {a:.0f} 대 {b}"] = a <= b + 2 * math.sqrt(a + b)
        print(f"<!-- {cell}: " + ", ".join(f"{k} {'합격' if ok else '미달'}" for k, ok in bars.items()) + " -->")


def main():
    args = sys.argv[1:]
    if args[0] == "--table":
        return table(args[1])
    if args[0] == "--valid":
        f = Path(args[1]) / "verdict.json"
        sys.exit(0 if f.exists() and json.loads(f.read_text())["valid"] else 1)
    if args[0] == "--stopped":
        kinds = [k for v in runs(*args[1:3]) for k in v["fails"]]
        done = any(Path(args[1]).glob(f"{args[2]}_{RUNS}*/verdict.json"))
        sys.exit(0 if done or any(kinds.count(k) >= 2 for k in kinds) else 1)
    folder = Path(args[0])
    verdict, rows = judge(folder)
    (folder / "verdict.json").write_text(json.dumps(verdict, ensure_ascii=False, indent=1))
    if rows:
        with open(folder / "legs.csv", "w", newline="") as f:
            w = csv.DictWriter(f, rows[0].keys())
            w.writeheader()
            w.writerows(rows)
        for r in rows:
            print(" ".join(f"{k}={v}" for k, v in r.items()))
    print(json.dumps(verdict, ensure_ascii=False))


if __name__ == "__main__":
    main()
