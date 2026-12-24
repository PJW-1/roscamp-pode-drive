#!/usr/bin/env python3
"""사람 비키기(person_dodge) 주문 판 한 판의 셈. 바탕은 results/2026-12-23/closing_guard/gz/order/judge.py
(접촉 · 출고 · 격리 · 위반 · 모니터 · 청소 바퀴 · 다리 기록)이고, person_sums.py로 사람과 닿음 · 가장 가까운 거리 · 스스로
비킨 구간 · 관제에 넘긴 보고 · 지점 쥐기를 기록만 하고, 켠 값이 실제로 떴는지와 사람 · 검출 기록이 끝까지 있는지(틀리면 무효)를 본다.
judge.py <판 폴더>     verdict.json, legs.csv를 쓰고 한 판 요약을 찍는다
접촉 = 몸 다각형과 상자 · 진열대 · 벽 · 다른 로봇의 실제 거리 ≤ 0(gz 참 자세)."""
import csv
import gzip
import json
import math
import re
import statistics as st
import sys
from bisect import bisect_right
from datetime import datetime
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(ROOT / "tools/nav_bench"))
import metrics as mt  # noqa: E402
import movers as mv  # noqa: E402

sys.path.insert(0, str(HERE))
import person_sums as ps  # noqa: E402

ROBOTS, CLEANER = ("pode1", "pode2", "pode3"), "pode3"
CARRIERS = tuple(r for r in ROBOTS if r != CLEANER)
LOG = re.compile(r"\[(\d+\.\d+)\] \[(pode\d)\.(plan_keep|planner_server)\]: (.*)")
AISLES = {"middle": (0.404, 0.754), "south": (0.0, 0.364), "express": (0.794, 0.98)}
AISLE_X = (0.704, 1.574)  # 진열대 옆 구간. 틈으로 건너가면 "south+middle"처럼 둘이 적힌다
ORDERS = 6  # gz_v7_6.yaml의 주문 수
LAPS = 2  # 청소 바퀴(hosts.conf CLEAN_MAX_LAPS)


# ---- 읽기 ----
def boxes(folder):
    data = yaml.safe_load((folder / "obstacles.yaml").read_text(encoding="utf-8"))  # 그 판이 놓은 자리(run.sh가 베껴 둠)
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
    seen, fsm = {r: [] for r in ROBOTS}, {r: [] for r in ROBOTS}  # 검출 대역이 낸 때 · pode_fsm RobotState
    clock = []
    while reader.has_next():
        topic, raw, ns = reader.read_next()
        robot, _, kind = topic[1:].partition("/")
        if robot in fsm and kind == "vision/detections":
            seen[robot].append(ns * 1e-9)
            continue
        if robot in fsm and kind == "state":
            msg = deserialize_message(raw, types[topic])
            fsm[robot].append((ns * 1e-9, msg.state, msg.local_yield, msg.obstacle_kind))
            continue
        # 길 유지를 끈 청소 로봇은 계획기가 낸 길을 그대로 쓴다
        if robot not in truth or kind not in ("sim/truth", "plan" if robot == CLEANER else "plan_kept"):
            continue
        msg = deserialize_message(raw, types[topic])
        if kind != "sim/truth":
            plans[robot].append((ns * 1e-9, [(p.pose.position.x, p.pose.position.y) for p in msg.poses]))
        else:
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            truth[robot].append((ns * 1e-9, p.x, p.y, 2.0 * math.atan2(q.z, q.w)))
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            clock.append((ns * 1e-9, stamp))  # 수신 벽시계 -> Gazebo 시각(길이는 sim 초로 잰다)
    read_bag.extra = seen, fsm, sorted(clock)  # 바탕 judge의 두 값 돌려주기를 그대로 두려고 함수에 붙인다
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
    """몸과 물체의 최소 거리. 몸 중심에서 물체 테두리 상자까지의 거리로 볼 때 지금 최솟값보다 가까울 수 없는 자세는 건너뛴다(값은 같다)."""
    reach, low = max(math.hypot(*q) for q in body), math.inf
    frames = [(r, *(f(q[i] for q in r) for f in (min, max) for i in (0, 1))) for r in rects]
    for _, x, y, yaw in track:
        for r, x0, y0, x1, y1 in frames:
            if math.hypot(max(x0 - x, 0.0, x - x1), max(y0 - y, 0.0, y - y1)) - reach < low:
                low = min(low, mv.poly_dist(mv.to_world(body, x, y, yaw), r))
    return low


def dense(track, step=0.02):
    """표본 사이를 step(s)마다 이은 자세. 시각을 step의 배수에 맞춰 로봇끼리 같은 때를 견준다."""
    out, k = [], 0
    if len(track) < 2:
        return out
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
    other, low, reach = {p[0]: p for p in b}, math.inf, 2.0 * max(math.hypot(*q) for q in body)
    for n, x, y, yaw in a:
        q = other.get(n)
        if q and (far := math.dist((x, y), q[1:3])) <= 0.3 and far - reach < low:
            low = min(low, mv.poly_dist(mv.to_world(body, x, y, yaw), mv.to_world(body, *q[1:])))
    return low


def log_text(folder):
    """launch.log와 따로 띄운 모니터의 monitor.log. 저장소에 둔 기록은 .gz다."""
    def one(name):
        f = folder / name
        return f.read_text(errors="replace") if f.exists() else gzip.open(f"{f}.gz", "rt", errors="replace").read()
    return one("launch.log") + one("monitor.log")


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


def placed_at(folder):
    return [float(t) for t in re.findall(r"^placed .* t (\d+\.\d+)$", (folder / "place.txt").read_text(encoding="utf-8"), re.M)]


def distances(folder, truth):
    """로봇마다 벽 · 진열대, 상자, 다른 로봇까지 몸의 최소 거리(m)."""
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
    return low


def isolated(folder):
    """관제가 낸 격리 사건 수. 모니터 요약이 없는 판에서도 센다."""
    with open(folder / "fleet_record.jsonl", encoding="utf-8") as f:
        return sum('"ROBOT_ISOLATED"' in line for line in f)


def ended(folder):
    """판이 끝난 벽시계 시각: 모니터의 판정 줄, 없으면 run.sh가 남긴 end 줄(상한에 걸린 판). 둘 다 없으면 None."""
    done = re.search(r"\[(\d+\.\d+)\] \[scenario_monitor\]: scenario (?:PASS|FAIL)", log_text(folder))
    if done:
        return float(done[1])
    line = re.search(r"^end: .*?(\d{4}-\d\d-\d\dT\S+)$", (folder / "meta.txt").read_text(encoding="utf-8"), re.M)
    return datetime.fromisoformat(line[1]).timestamp() if line else None


def late_monitor(folder):
    """따로 띄운 모니터가 관제의 첫 이동 명령보다 늦게 구역을 듣기 시작했으면 그 까닭(그 사이의 위반을 놓친다)."""
    with open(folder / "fleet_record.jsonl", encoding="utf-8") as f:
        first = next((r["t"] for r in map(json.loads, f) if r.get("out") in ("MoveCmd", "MoveOrderCmd")), math.inf)
    with open(folder / "robots.csv", encoding="utf-8") as f:
        seen = {}
        for r in csv.DictReader(f):
            seen.setdefault(r["robot"], float(r["time_s"]))
    heard = max((seen.get(r, math.inf) for r in ROBOTS))  # 세 대를 모두 듣기 시작한 때
    return f"monitor heard all robots only at {heard:.1f} s, after the first move command at {first:.1f} s" if heard > first else ""


# ---- 사람 · 스스로 비키기 ----
def first_move(truth):
    """로봇 가운데 하나라도 5 mm 넘게 옮기거나 3도 넘게 돈 첫 벽시계 시각. 아무도 안 움직였으면 None."""
    return min((p[0] for track in truth.values() for p in track
                if math.dist(p[1:3], track[0][1:3]) > 0.005 or abs(math.remainder(p[3] - track[0][3], math.tau)) > math.radians(3.0)), default=None)


def person_part(folder, truth):
    """사람과의 거리, 스스로 비킨 구간, 관제에 넘긴 보고, 지점 쥐기(모두 기록만)와 판을 무효로 만드는 까닭(problems).
    시각은 sim 초: bag 수신 벽시계를 참 자세 머리글 시각으로 옮긴다(ps.SimClock). fleet_record.jsonl의 t는 이미 sim 초다."""
    seen, fsm, pairs = read_bag.extra
    sim = ps.SimClock(pairs)
    fsm = {r: [(sim(t), *rest) for t, *rest in rows] for r, rows in fsm.items()}
    seen = {r: [sim(t) for t in ts] for r, ts in seen.items()}
    file = next((f for f in (folder / "person.csv", folder / "person.csv.gz") if f.exists()), None)  # 저장소 사본은 .gz
    track, missed = ps.person_track(file) if file else ([], 0)
    near = {r: ps.person_near([(sim(t), *rest) for t, *rest in truth[r]], track) for r in ROBOTS}
    events = ps.fleet_events(folder / "fleet_record.jsonl")
    spots = {"person": [p[:3] for p in track], **{r: [(sim(t), *rest[:2]) for t, *rest in truth[r]] for r in ROBOTS}}
    times = {name: [p[0] for p in rows] for name, rows in spots.items()}

    def spot(name, t):  # 그 시각까지의 마지막 참 자리. 0.5초보다 오래됐으면 없는 것
        k = bisect_right(times[name], t) - 1
        return spots[name][k][1:3] if k >= 0 and t - times[name][k] <= 0.5 else None

    def who(t):
        return spot("person", t)

    def bots(t):
        return {r: spot(r, t) for r in ROBOTS}

    live = folder / "live_params.txt"
    meta = (folder / "meta.txt").read_text(encoding="utf-8")
    dodge, movers = (re.search(rf" {name} ([01]) ", meta) for name in ("person_dodge", "movers"))
    problems = ps.live_problems(live.read_text(encoding="utf-8") if live.exists() else "", dodge and dodge[1] == "1",
                                movers and movers[1] == "1",
                                *(m and m[1] for m in (re.search(r" loc_watch ([01]) ", meta), re.search(r" pass_margin (\S+) ", meta))))
    # 모니터가 판을 끝낸 때까지 사람과 검출이 이어졌는지(정리하며 끈 뒤의 빈 기록은 보지 않는다)
    done = ended(folder)
    # 로봇이 처음 움직이기 전부터 있어야 한다: 늦게 시작한 기록은 그전의 접촉을 놓친다
    moved = first_move(truth)
    start = None if moved is None else sim(moved)
    if done and not ps.covers([p[0] for p in track], sim(done), start=start):
        problems.append("person track missing or stops")
    problems += [f"vision/detections of {r} missing or stops" for r in ROBOTS if done and not ps.covers(seen[r], sim(done), start=start)]
    if missed > 0.01 * max(1, len(track) + missed):
        problems.append(f"person pose requests failed {missed} times")
    return {"person_dodge": bool(dodge and dodge[1] == "1"), "person_near": near, "person_pose_failed": missed,
            "dodges": {r: ps.dodges(log_text(folder), r) for r in ROBOTS},
            "movers": {r: ps.movers(log_text(folder), r, who, bots, sim) for r in ROBOTS},
            "yields": {r: ps.yield_spans(fsm[r]) for r in ROBOTS},
            "handovers": {r: ps.handovers(fsm[r], [e for e in events if e[1] == r]) for r in ROBOTS},
            "node_holds": {r: ps.node_holds([e for e in events if e[1] == r]) for r in ROBOTS}, "problems": problems}


def contact_events(folder, truth, hits):
    """접촉한 짝마다 닿기 시작한 횟수(판 전체 최솟값이 0 이하인 짝만 본다). 벽 · 상자는 20 ms, 로봇끼리는 5 ms 자세."""
    body, statics, box = mt.footprint(), mt.arena_rects(), boxes(folder)
    out = {}
    for pair in hits:
        a, b = pair.split(":")
        if b in ROBOTS:
            other = {p[0]: p for p in dense(truth[b], 0.005)}
            series = [mv.poly_dist(mv.to_world(body, *p[1:]), mv.to_world(body, *other[p[0]][1:]))
                      for p in dense(truth[a], 0.005) if p[0] in other and math.dist(p[1:3], other[p[0]][1:3]) <= 0.3]
        else:
            rects = statics if b == "walls" else [box[b]]
            series = [min(mv.poly_dist(mv.to_world(body, *p[1:]), r) for r in rects) for p in dense(truth[a])]
        out[pair] = sum(d <= 0.0 and (k == 0 or series[k - 1] > 0.0) for k, d in enumerate(series))
    return out


# ---- 한 판 ----
def judge(folder):
    read = lambda n: json.loads((folder / n).read_text(encoding="utf-8")) if (folder / n).exists() else {}  # noqa: E731
    summary, check = read("summary.json"), read("fleet_check.json")
    rtf = check.get("real_time_factor")
    # 무효여도 끝까지 센다: 무효 판의 접촉 · 격리도 "같은 실패 두 번"에 넣는다
    why = [f"real time factor {rtf}"] if rtf is None or rtf < 0.9 else []
    said = [(float(m[1]), m[2], m[3], m[4]) for m in LOG.finditer(log_text(folder))]
    truth, plans = read_bag(folder)
    if not summary or not all(truth.values()):  # 끝을 못 낸 판 · 참 자세가 빈 판: 남은 기록으로 접촉과 격리만 센다
        low, lost = distances(folder, truth), [r for r in ROBOTS if not truth[r]]
        why += (["no summary"] if not summary else []) + ([f"no truth of {lost}"] if lost else [])
        hits, alone = sorted(k for k, d in low.items() if d <= 0.0), isolated(folder)
        cg, end = person_part(folder, truth), ended(folder)
        hole = unproven(folder, truth, placed_at(folder), end) if end and not lost else "no end time"
        why += [hole] * bool(hole) + cg["problems"]
        return {"valid": False, "why": why, "shipped_s": ps.shipped(folder / "fleet_record.jsonl"), "contacts": hits, "isolated": alone, **cg,
                "contact_events": contact_events(folder, truth, hits),
                "fails": ["접촉"] * bool(hits) + ["격리"] * bool(alone),
                "min_cm": {k: round(d * 100, 1) for k, d in low.items() if math.isfinite(d)}}, []
    hole = unproven(folder, truth, placed_at(folder), ended(folder))
    why += [w for w in (hole, late_monitor(folder)) if w]
    cg = person_part(folder, truth)
    why += cg["problems"]
    body, box = mt.footprint(), boxes(folder)
    low = distances(folder, truth)
    asked = {o["id"]: o["at_s"] for o in yaml.safe_load(
        (HERE / "gz_v7_6.yaml").read_text(encoding="utf-8"))["orders"]}
    with open(folder / "events.csv", encoding="utf-8") as f:
        events = list(csv.DictReader(f))
    shipped = {e["detail"].split()[0]: float(e["time_s"]) for e in events if e["code"] == "ORDER_SHIPPED"}
    lap_s = [float(e["time_s"]) for e in events if e["code"] == "CLEAN_LAP_DONE"]
    laps = len(lap_s)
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
    v = dict(valid=not why, why=why, rtf=rtf and round(rtf, 3), contacts=sorted(k for k, d in low.items() if d <= 0.0),
             shipped=summary.get("orders_shipped"), all_shipped=len(took) == len(asked) == summary.get("orders_shipped"),
             isolated=checks.get("robots_isolated", {}).get("value"), violations=summary.get("violations"), laps=laps, lap_s=lap_s, shipped_s=shipped, monitor_failed=sorted(k for k, c in checks.items() if not c["ok"]), duration_s=summary.get("duration_s"),
             order_s=round(st.mean(took), 1) if took else None,
             plan_fail=count("GridBased plugin failed", ROBOTS), changed=count("changed the route"),
             carrier_plan_fail=count("GridBased plugin failed"),
             cleaner_plan_fail=count("GridBased plugin failed", [CLEANER]),
             lattice_called=sum(node == "plan_keep" and s.startswith("blocked: LatticeOnBlock") for _, who, node, s in said if who in CARRIERS), lattice_fail=count("LatticeOnBlock plugin failed"),
             min_cm={k: round(d * 100, 1) for k, d in low.items() if math.isfinite(d)})
    v["fails"] = [n for n, bad in (("접촉", v["contacts"]), ("출고", not v["all_shipped"]), ("격리", v["isolated"] != 0),
                                 ("위반", v["violations"] != []), ("모니터", not summary.get("pass")), ("청소 2바퀴", laps < LAPS)) if bad]
    v.update(cg)
    v["contact_events"] = contact_events(folder, truth, v["contacts"])
    v["valid"] = not why  # cg를 본 뒤의 무효 까닭까지
    return v, rows


def rerun(v):
    """README의 dock_1 표로 한 판을 판정한다. 상한에 걸려 요약만 없는 판은 주문이 모두 출고됐을 때만 판정한다."""
    done = len(v["shipped_s"]) == ORDERS
    broke = [n for n, bad in (("주문", not done), ("사람과 닿음", any(p["touches"] for p in v["person_near"].values())),
                              ("물건 · 로봇끼리 닿음", v["contacts"])) if bad]
    limit = re.match(r"MEMSTOP \d+ MB$|\d+ s limit$", v["ended_by"])
    judged = v["valid"] or bool(v["why"] == ["no summary"] and done and limit)
    return {"judged": judged, "passed": judged and not broke, "broke": broke}


def main():
    args = sys.argv[1:]
    folder = Path(args[0])
    verdict, rows = judge(folder)
    line = re.search(r"^end: (.*) \d{4}-\S+$", (folder / "meta.txt").read_text(encoding="utf-8"), re.M)
    verdict["ended_by"] = line[1] if line else ""
    verdict["rerun"] = rerun(verdict)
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
