#!/usr/bin/env python3
"""세 스위치 비교 주문 판 한 판의 셈. judge.py <판 폴더>  verdict.json을 쓰고 마지막 줄에 그대로 찍는다.
시각은 모두 시뮬 초: gz 참 자세(/podeN/sim/truth)의 머리글 시각, 관제 기록(fleet_record.jsonl)의 t.
- 접촉: 몸 다각형과 다른 로봇 · 상자 · 진열대 · 벽의 실제 거리가 0 이하. 1초 안에 다시 닿은 것은 한 번으로 센다
- 다리: 앞 Dock 명령 뒤 첫 이동 주문부터 다음 Dock 명령까지. 대기 · 급행 · 되돌아가는 통로는 모두 다리 안에서만 잰다"""
import json
import math
import re
import statistics as st
import sys
from bisect import bisect_left, bisect_right
from datetime import datetime
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[4]
ROBOTS, CLEANER = ("pode1", "pode2", "pode3"), "pode3"
CARRIERS = tuple(r for r in ROBOTS if r != CLEANER)
ORDERS = 6  # gz_v7_6.yaml의 주문 수
SWITCHES = ("merge_slowdown", "outbound_express", "return_aisle")
STOPPED = 0.01  # m/s. 이보다 느리면 선 것
STALL_S = 180.0  # 주문이 남았는데 운반 로봇 명령이 이만큼 없으면 멈춘 판(정상 판에서 가장 긴 사이는 21 s)
STOP_MIN_S = 0.5  # 이보다 짧은 멈춤은 횟수로 세지 않는다(시간에는 넣는다)
SPEED_SPAN_S = 0.3  # 속도는 앞뒤 이만큼의 이동 거리로 잰다
WAIT_NODES = {"Q1": (1.8291, 0.26), "Q2": (1.66, 0.15), "O_IN": (0.46, 0.62), "O_X": (0.66, 0.882)}  # fleet_map_v7.yaml
CAP_HOLD_S = 3.0  # 로봇이 상한 하나를 붙드는 시간(pode_fsm FLEET_LIMIT_HOLD_S). 관제는 켜 있는 동안 1초마다 다시 보낸다
STATION_OF = {**dict.fromkeys(("Q1", "Q2", "W_F", "W"), "WORK"), **dict.fromkeys(("O_X", "O_IN", "O_F", "O"), "OUTBOUND")}


# ---- 도형(볼록 다각형) ----
def rect(x0, y0, x1, y1):
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


def to_world(body, x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * a - s * b, y + s * a + c * b) for a, b in body]


def _edges(poly):
    return zip(poly, [*poly[1:], poly[0]], strict=True)


def _apart(a, b):
    """a의 변 가운데 두 도형을 가르는 것이 있는지."""
    for (x0, y0), (x1, y1) in _edges(a):
        nx, ny = y1 - y0, x0 - x1
        pa, pb = [nx * x + ny * y for x, y in a], [nx * x + ny * y for x, y in b]
        if max(pa) < min(pb) or max(pb) < min(pa):
            return True
    return False


def _point_edge(p, a, b):
    ax, ay = b[0] - a[0], b[1] - a[1]
    n = ax * ax + ay * ay
    k = max(0.0, min(1.0, ((p[0] - a[0]) * ax + (p[1] - a[1]) * ay) / n)) if n else 0.0
    return math.hypot(p[0] - a[0] - k * ax, p[1] - a[1] - k * ay)


def poly_dist(a, b):
    """두 볼록 다각형의 거리(m). 닿거나 겹치면 0."""
    if not _apart(a, b) and not _apart(b, a):
        return 0.0
    return min(min(_point_edge(p, *e) for p in s for e in _edges(o)) for s, o in ((a, b), (b, a)))


def site():
    """(몸 다각형, 진열대 · 칸막이, 벽)을 저장소의 설정에서."""
    nav = yaml.safe_load((ROOT / "pode/pode_nav_config/params/nav2_params.yaml").read_text(encoding="utf-8"))
    body = yaml.safe_load(nav["local_costmap"]["local_costmap"]["ros__parameters"]["footprint"])
    fleet = yaml.safe_load((ROOT / "pc/fleet_core/fleet_core/data/fleet_map_v7.yaml").read_text(encoding="utf-8"))
    x0, y0, x1, y1 = fleet["bounds"]
    walls = [rect(x0 - 1, y0 - 1, x1 + 1, y0), rect(x0 - 1, y1, x1 + 1, y1 + 1), rect(x0 - 1, y0, x0, y1), rect(x1, y0, x1 + 1, y1)]
    return [tuple(p) for p in body], [rect(*r) for r in fleet["sim_shelves"]], walls


def boxes(folder):
    data = yaml.safe_load((folder / "obstacles.yaml").read_text(encoding="utf-8"))
    lx, ly = data["size_m"][:2]
    return {n: rect(x - lx / 2, y - ly / 2, x + lx / 2, y + ly / 2) for n, (x, y) in data["boxes"].items()}


# ---- 접촉 ----
def dense(track, step):
    """표본 사이를 step(s)마다 이은 자세 [(번호, x, y, yaw)]. 로봇끼리 같은 번호가 같은 때다."""
    out, k = [], 0
    if len(track) < 2:
        return out
    for n in range(math.ceil(track[0][0] / step), math.floor(track[-1][0] / step) + 1):
        t = n * step
        while k + 2 < len(track) and track[k + 1][0] < t:
            k += 1
        a, b = track[k], track[k + 1]
        u = (t - a[0]) / (b[0] - a[0]) if b[0] > a[0] else 0.0
        out.append((n, a[1] + u * (b[1] - a[1]), a[2] + u * (b[2] - a[2]), a[3] + u * math.remainder(b[3] - a[3], math.tau)))
    return out


def spans(times, gap):
    """이어진 때를 묶은 [시작, 끝]. gap보다 짧은 틈은 잇는다."""
    out = []
    for t in times:
        if out and t - out[-1][1] <= gap:
            out[-1][1] = t
        else:
            out.append([t, t])
    return out


def touch(body, track, others, step=0.02):
    """몸과 멈춘 도형들의 (최소 거리, 닿은 구간)."""
    reach, low, hits = max(math.hypot(*q) for q in body), math.inf, []
    frames = [(r, min(p[0] for p in r), min(p[1] for p in r), max(p[0] for p in r), max(p[1] for p in r)) for r in others]
    for n, x, y, yaw in dense(track, step):
        d = math.inf
        for r, x0, y0, x1, y1 in frames:
            if math.hypot(max(x0 - x, 0.0, x - x1), max(y0 - y, 0.0, y - y1)) - reach < max(min(low, d), 1e-9):
                d = min(d, poly_dist(to_world(body, x, y, yaw), r))
        low = min(low, d)
        if d <= 0.0:
            hits.append(n * step)
    return low, spans(hits, 1.0)


def touch_pair(body, a, b, step=0.01):
    """두 로봇의 (최소 거리, 닿은 구간)."""
    other, reach, low, hits = {p[0]: p for p in dense(b, step)}, 2.0 * max(math.hypot(*q) for q in body), math.inf, []
    for n, x, y, yaw in dense(a, step):
        q = other.get(n)
        if q and math.dist((x, y), q[1:3]) - reach < max(low, 1e-9):
            d = poly_dist(to_world(body, x, y, yaw), to_world(body, *q[1:]))
            low = min(low, d)
            if d <= 0.0:
                hits.append(n * step)
    return low, spans(hits, 1.0)


# ---- 속도와 멈춤 ----
def speeds(track):
    """[(t, m/s, rad/s)]: 앞뒤 SPEED_SPAN_S 창의 변위로."""
    times, out = [p[0] for p in track], []
    for t, *_ in track:
        i, j = bisect_left(times, t - SPEED_SPAN_S / 2), bisect_right(times, t + SPEED_SPAN_S / 2) - 1
        if j > i:
            a, b, dt = track[i], track[j], times[j] - times[i]
            out.append((t, math.dist(a[1:3], b[1:3]) / dt, abs(math.remainder(b[3] - a[3], math.tau)) / dt))
    return out


def held(rows, t0, t1, still):
    """[t0, t1] 안에서 still(행)인 표본이 이어진 구간들."""
    out, last = [], None
    for row in rows:
        if t0 <= row[0] <= t1 and still(row):
            if last is None:
                out.append([row[0], row[0]])
            out[-1][1] = last = row[0]
        else:
            last = None
    return out


def total(parts):
    return sum(b - a for a, b in parts)


# ---- 관제 기록 ----
def records(folder):
    with open(folder / "fleet_record.jsonl", encoding="utf-8") as f:
        for text in f:
            try:
                yield json.loads(text)
            except json.JSONDecodeError:  # 강제로 끝난 판의 마지막 줄
                return


def trips_of(rows, end):
    """로봇마다 다리 [{robot, frm, to, t0, t1, done}]. Dock 없이 끝난 다리는 마지막 주문이 가던 역으로 본다."""
    out, live, at = [], {}, {}
    for r in rows:
        robot = r.get("robot")
        if robot not in CARRIERS:
            continue
        if r.get("out") in ("MoveOrderCmd", "MoveCmd"):
            leg = live.setdefault(robot, {"robot": robot, "frm": at.get(robot, "start"), "to": "", "t0": r["t"], "t1": end, "done": False})
            ends = [s["end_node"] for s in [*r.get("base", []), *r.get("horizon", [])]]
            leg["to"] = STATION_OF.get(ends[-1], "") if ends else leg["to"]
            leg["t1"] = end
        elif r.get("code") == "ROBOT_ISOLATED" and robot in live:  # 격리된 뒤 선 시간은 기다림이 아니다(다시 떠나면 위에서 되돌린다)
            live[robot]["t1"] = r["t"]
        elif r.get("out") == "DockCmd":
            leg = live.pop(robot, None)
            if leg:
                out.append({**leg, "to": r["dock_id"], "t1": r["t"], "done": True})
            at[robot] = r["dock_id"]
    return sorted([*out, *live.values()], key=lambda leg: leg["t0"])


def stalled(rows):
    """멈춘 판이면 운반 로봇에 마지막으로 명령한 때, 아니면 None."""
    last, now, sold = None, 0.0, set()
    for r in rows:
        now = r.get("t", now)
        if r.get("robot") in CARRIERS and r.get("out") in ("MoveOrderCmd", "MoveCmd", "DockCmd", "RetreatCmd"):
            last = now
        elif r.get("out") == "ReportOrderCmd" and r.get("status") == "SHIPPED":
            sold.add(r["order_id"])
    return last if last is not None and now - last >= STALL_S and len(sold) < ORDERS else None


def order_times(rows):
    """(주문이 관제에 처음 온 때, 출고한 때)."""
    came, shipped = {}, {}
    for r in rows:
        if r.get("in") == "on_order_board":
            for o in r["args"][1]:
                came.setdefault(o["order_id"], r["t"])
        elif r.get("out") == "ReportOrderCmd" and r.get("status") == "SHIPPED":
            shipped.setdefault(r["order_id"], r["t"])
    return came, shipped


# ---- 다리마다 ----
def within(track, t0, t1):
    return [p for p in track if t0 <= p[0] <= t1]


def used_express(track):
    """급행(x 0.7 ~ 1.5, y > 0.80)을 실제로 지나갔는지: 그 안에서 x로 절반 넘게 움직였다."""
    xs = [x for _, x, y, *_ in track if 0.7 <= x <= 1.5 and y > 0.80]
    return bool(xs) and max(xs) - min(xs) >= 0.4


def aisle_of(x, y):
    if 0.75 <= x <= 0.98:
        return "middle" if 0.40 <= y <= 0.76 else "south" if y < 0.37 else ""
    return ""


def return_drive(track):
    """줄 입구(Q2)로 되돌아가는 다리의 (탄 통로, 그 통로에 마지막으로 있던 때, 진열대 사이 틈을 건넜는지, 들어간 통로 차례)."""
    seen, last, gap, side = [], None, False, ""
    for t, x, y, *_ in track:
        name = aisle_of(x, y)
        if name:
            last = t
            if not seen or seen[-1] != name:
                seen.append(name)
        if 1.014 <= x <= 1.264:
            now = "n" if y > 0.404 else "s" if y < 0.364 else side
            gap, side = gap or bool(side and now != side), now
        else:
            side = ""
    return (seen[-1] if seen else ""), last, gap, seen


def chosen(events, robot, t0, t1):
    """[t0, t1]에 관제가 마지막으로 고른 통로와 바꾼 횟수."""
    mine = [(code, detail) for t, who, code, detail in events if who == robot and t0 <= t <= t1 and code in ("AISLE_CHOSEN", "AISLE_CHANGED")]
    name = next((n for n in ("middle", "south") if mine and mine[-1][1].startswith(n)), "")
    return name, sum(code == "AISLE_CHANGED" for code, _ in mine)


# ---- 속도 상한 ----
def caps_of(points, trips, robot):
    """상한 [(t, m/s, 0이면 풀기)]을 구간 [{t0, t1, steps}]로. 다리가 끝나거나 다시 오지 않은 채 CAP_HOLD_S가 지나도 끝난다."""
    ends = [leg["t1"] for leg in trips if leg["robot"] == robot]
    out, live = [], None

    def close(t):
        last = live["steps"][-1][0]
        out.append({**live, "t1": min([t, last + CAP_HOLD_S, *(e for e in ends if e > last)])})

    for t, cap in sorted(points):
        if live and (cap <= 0.0 or t - live["steps"][-1][0] > CAP_HOLD_S or any(live["steps"][-1][0] < e <= t for e in ends)):
            close(t)
            live = None
        if cap > 0.0:
            live = live or {"t0": t, "steps": []}
            live["steps"].append((t, cap))
    if live:
        close(math.inf)
    return out


def follow(cap, rows):
    """상한 구간 하나의 (평균 상한, 평균 참 속도, 상한보다 0.01 m/s 넘게 빠른 시간의 몫). 줄이는 데 드는 첫 1초는 뺀다."""
    times = [s[0] for s in cap["steps"]]
    got = [(v, cap["steps"][bisect_right(times, t) - 1][1]) for t, v, _ in rows if cap["t0"] + 1.0 <= t <= cap["t1"]]
    if not got:
        return None
    return st.mean(c for _, c in got), st.mean(v for v, _ in got), sum(v > c + 0.01 for v, c in got) / len(got)


# ---- 읽기 ----
def read_bag(folder):
    """참 자세 {로봇: [(sim, x, y, yaw)]}, 관제 상한과 pode_fsm이 Nav2에 보낸 상한 {로봇: [(sim, m/s)]}, 벽시계 → sim 짝."""
    import rosbag2_py as rb
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    reader = rb.SequentialCompressionReader()
    reader.open(rb.StorageOptions(uri=str(folder / "bag"), storage_id="mcap"), rb.ConverterOptions("", ""))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
    truth, clock = {r: [] for r in ROBOTS}, []
    caps = {kind: {r: [] for r in ROBOTS} for kind in ("fleet_speed_limit", "speed_limit")}
    while reader.has_next():
        topic, raw, ns = reader.read_next()
        robot, _, kind = topic[1:].partition("/")
        if robot not in truth or kind not in ("sim/truth", *caps):
            continue
        msg = deserialize_message(raw, types[topic])
        if kind in caps:  # TwistStamped(관제) · nav2 SpeedLimit(pode_fsm, 비율 아님)
            caps[kind][robot].append((ns * 1e-9, msg.speed_limit if kind == "speed_limit" else msg.twist.linear.x))
            continue
        p, q, s = msg.pose.pose.position, msg.pose.pose.orientation, msg.header.stamp
        t = s.sec + s.nanosec * 1e-9
        truth[robot].append((t, p.x, p.y, 2.0 * math.atan2(q.z, q.w)))
        clock.append((ns * 1e-9, t))
    clock.sort()
    truth = {r: sorted(rows) for r, rows in truth.items()}
    fleet, nav = ({r: [(to_sim(clock, t), c) for t, c in rows] for r, rows in one.items()} for one in caps.values())
    return truth, fleet, nav, clock


def to_sim(clock, wall):
    """수신 벽시계를 시뮬 시각으로(앞 짝에서 1:1)."""
    k = max(0, bisect_right(clock, (wall, math.inf)) - 1)
    return clock[k][1] + wall - clock[k][0]


def text_of(folder, name):
    f = folder / name
    return f.read_text(encoding="utf-8", errors="replace") if f.exists() else ""


def ended(folder):
    """판이 끝난 벽시계 시각: 모니터의 판정 줄, 없으면 run.sh의 end 줄."""
    done = re.search(r"\[(\d+\.\d+)\] \[scenario_monitor\]: scenario (?:PASS|FAIL)", text_of(folder, "monitor.log"))
    line = re.search(r"^end: .*?(\d{4}-\d\d-\d\dT\S+)$", text_of(folder, "meta.txt"), re.M)
    return float(done[1]) if done else datetime.fromisoformat(line[1]).timestamp() if line else None


# ---- 유효한 판인지 ----
def live_problems(text, on):
    """로봇마다 실제로 뜬 값이 칸 · 프로필과 다르면 그 까닭."""
    got = {tuple(m[:2]): m[2].strip() for m in re.findall(r"^(pode\d) (\S+) .*? value is: (.*)$", text, re.M)}
    smac, navfn = "nav2_smac_planner::SmacPlanner2D", "nav2_navfn_planner::NavfnPlanner"
    out = []
    for r in ROBOTS:
        want = {"pode_fsm:fleet_speed_limit": str(on), "pode_fsm:early_yield": "True", "pode_fsm:amcl_refresh": "True",
                "planner_server:GridBased.plugin": navfn if r == CLEANER else smac}
        if r != CLEANER:
            want |= {"controller_server:progress_checker.plugin": "nav2_controller::PoseProgressChecker",
                     "controller_server:progress_checker.movement_time_allowance": "3.0"}
        out += [f"{r} {k} is {got.get((r, k), 'not read')}, not {v}" for k, v in want.items() if got.get((r, k)) != v]
    return out


def problems(folder, truth, clock, params, rtf):
    """접촉과 시간을 셀 수 없는 판의 까닭들."""
    out = [f"real time factor {rtf}"] if rtf is None or rtf < 0.9 else []
    end, cell = ended(folder), re.search(r" cell (on|off) ", text_of(folder, "meta.txt"))
    if cell is None:
        out.append("no cell in meta.txt")
    else:
        on = cell[1] == "on"
        out += [f"fleet {k} is {params.get(k)}, not {on}" for k in SWITCHES if params.get(k) is not on]
        out += live_problems(text_of(folder, "live_params.txt"), on)
    if end is None:
        out.append("no end time")
    out += re.findall(r"^end: (MEMSTOP \d+ MB)", text_of(folder, "meta.txt"), re.M)
    placed = [float(t) for t in re.findall(r"^placed .* t (\d+\.\d+)$", text_of(folder, "place.txt"), re.M)]
    for robot, track in truth.items():
        if not track:
            out.append(f"no truth of {robot}")
            continue
        if end is not None and track[-1][0] < to_sim(clock, end) - 1.0:
            out.append(f"truth of {robot} ends {to_sim(clock, end) - track[-1][0]:.1f} s before the run")
        hole = max((b[0] - a[0] for a, b in zip(track, track[1:], strict=False)), default=math.inf)
        if hole > 1.0:
            out.append(f"truth of {robot} stops for {hole:.1f} s")
        moved = next((p[0] for p in track if math.dist(p[1:3], track[0][1:3]) > 0.02), math.inf)
        if len(placed) < len(boxes(folder)) or to_sim(clock, max(placed)) > moved or track[0][0] > moved - 1.0:
            out.append(f"{robot} moved before the boxes were placed or the recording began")
    return out


# ---- 한 판 ----
def contacts(folder, truth):
    body, shelves, walls = site()
    robots, things, low = {}, {}, {}
    for r in ROBOTS:
        for name, shapes in {"shelves": shelves, "walls": walls, **{n: [b] for n, b in boxes(folder).items()}}.items():
            low[f"{r}:{name}"], hits = touch(body, truth[r], shapes)
            if hits:
                things[f"{r}:{name}"] = [round(a, 1) for a, _ in hits]
    for i, a in enumerate(ROBOTS):
        for b in ROBOTS[i + 1:]:
            low[f"{a}:{b}"], hits = touch_pair(body, truth[a], truth[b])
            if hits:
                robots[f"{a}:{b}"] = [round(t, 1) for t, _ in hits]
    return robots, things, {k: round(d * 100, 1) for k, d in low.items() if math.isfinite(d)}


def waits(trips, rows):
    """WORK · OUTBOUND로 가는 다리마다 선 시간. still은 제자리 돌기도 빼고 완전히 선 시간, node는 그중 대기 지점 15 cm 안."""
    for leg in trips:
        if leg["to"] not in ("WORK", "OUTBOUND"):
            continue
        slow = held(rows[leg["robot"]], leg["t0"], leg["t1"], lambda r: r[1] < STOPPED)
        leg["wait_s"], leg["stops"] = round(total(slow), 1), sum(b - a >= STOP_MIN_S for a, b in slow)
        leg["still_s"] = round(total(held(rows[leg["robot"]], leg["t0"], leg["t1"], lambda r: r[1] < STOPPED and r[2] < 0.1)), 1)
        leg["wait_near_node_s"] = round(total(held(rows[leg["robot"]], leg["t0"], leg["t1"], lambda r: r[1] < STOPPED and any(
            math.dist(r[3:5], at) <= 0.15 for at in WAIT_NODES.values()))), 1)


def judge(folder):
    rows = list(records(folder))
    summary, check = (json.loads(text_of(folder, n) or "{}") for n in ("summary.json", "fleet_check.json"))
    truth, fleet_caps, nav_caps, clock = read_bag(folder)
    params = rows[0].get("params", {}) if rows else {}
    why = problems(folder, truth, clock, params, check.get("real_time_factor"))
    events = [(r["t"], r["robot"], r["code"], r["detail"]) for r in rows if r.get("out") == "EventOut"]
    came, shipped = order_times(rows)
    took = {o: round(shipped[o] - came[o], 1) for o in shipped if o in came}
    span = max(shipped.values()) - min(came.values()) if took else None

    trips = trips_of(rows, rows[-1]["t"] if rows else 0.0)
    at = {r: {p[0]: p[1:3] for p in truth[r]} for r in CARRIERS}
    pace = {r: [(t, v, w, *at[r][t]) for t, v, w in speeds(truth[r])] for r in CARRIERS}
    waits(trips, pace)
    out_trips = [leg for leg in trips if leg["frm"] == "WORK" and leg["to"] == "OUTBOUND" and leg["done"]]
    for leg in out_trips:
        leg["express"] = used_express(within(truth[leg["robot"]], leg["t0"], leg["t1"]))
    backs = [leg for leg in trips if leg["to"] == "WORK" and leg["done"]]
    for leg in backs:
        drove, last, gap, seen = return_drive(within(truth[leg["robot"]], leg["t0"], leg["t1"]))
        # 고른 통로는 다리 직전(도크에서 정할 수 있다)부터 통로를 벗어난 때까지만 견준다
        before = max((o["t1"] for o in trips if o["robot"] == leg["robot"] and o["t1"] <= leg["t0"]), default=0.0)
        name, changed = chosen(events, leg["robot"], before, last if last is not None else leg["t1"])
        leg.update(drove=drove, seen=seen, gap=gap, chose=name, changed=changed, agree=(name == drove) if name and drove else None)

    caps = []
    for r in CARRIERS:
        for cap in caps_of(fleet_caps[r], trips, r):
            got = follow(cap, [p[:3] for p in pace[r]])
            sent = [v for t, v in nav_caps[r] if cap["t0"] <= t <= cap["t1"] and v > 0.0]
            caps.append({"robot": r, "t0": round(cap["t0"], 1), "s": round(cap["t1"] - cap["t0"], 1), "nav_min": round(min(sent), 3) if sent else None,
                         **(dict(zip(("cap", "speed", "over"), (round(v, 3) for v in got), strict=True)) if got else {})})
    paced = sum(r.get("out") == "PaceCmd" and r["speed_mps"] > 0.0 for r in rows)
    if paced and not any(fleet_caps.values()):  # 관제는 냈는데 녹화에 없으면 상한 셈이 비어 버린다
        why.append(f"{paced} PaceCmd in the record but no fleet_speed_limit in the bag")

    docks = [f"{who} at {t:.0f} s" for t, who, code, detail in events
             if code == "ROBOT_ISOLATED" and who in CARRIERS and detail.startswith("DOCK_FAILED")]
    if docks:
        why.append(f"dock stop: {', '.join(docks)}")
    laps = [[t for t, _, code, _ in events if code == c] for c in ("CLEAN_LAP_START", "CLEAN_LAP_DONE")]
    robots, things, low = contacts(folder, truth) if all(truth.values()) else ({}, {}, {})
    go = [leg for leg in trips if "wait_s" in leg]
    agreed = [leg["agree"] for leg in backs if leg["agree"] is not None]
    for leg in trips:
        leg.update(t0=round(leg["t0"], 1), t1=round(leg["t1"], 1))
    ends = re.search(r"^end: (.*) \d{4}-\S+$", text_of(folder, "meta.txt"), re.M)
    return dict(
        valid=not why, why=why, ended_by=ends[1] if ends else "", rtf=check.get("real_time_factor"),
        shipped=len(shipped), all_shipped=len(shipped) == ORDERS,
        robot_contacts=sum(map(len, robots.values())), thing_contacts=sum(map(len, things.values())), robot_contact_at=robots, thing_contact_at=things,
        dock_stop=bool(docks), isolated=sorted({who for _, who, code, _ in events if code == "ROBOT_ISOLATED"}),
        orders_per_min=round(len(shipped) / span * 60.0, 3) if span else 0.0,
        order_s=took, order_mean_s=round(st.mean(took.values()), 1) if took else None,
        wait_s=round(sum(leg["wait_s"] for leg in go), 1), stops=sum(leg["stops"] for leg in go),
        still_s=round(sum(leg["still_s"] for leg in go), 1), wait_near_node_s=round(sum(leg["wait_near_node_s"] for leg in go), 1),
        wait_work_s=round(sum(leg["wait_s"] for leg in go if leg["to"] == "WORK"), 1),
        wait_outbound_s=round(sum(leg["wait_s"] for leg in go if leg["to"] == "OUTBOUND"), 1),
        out_trips=len(out_trips), express_share=round(st.mean(leg["express"] for leg in out_trips), 3) if out_trips else None,
        back_trips=len(backs), back_middle=sum(leg["drove"] == "middle" for leg in backs), back_south=sum(leg["drove"] == "south" for leg in backs),
        back_gap=sum(leg["gap"] for leg in backs), aisle_changes=sum(code == "AISLE_CHANGED" for _, _, code, _ in events),
        aisle_agree=f"{sum(agreed)}/{len(agreed)}",
        cap_count=len(caps), cap_s=round(sum(c["s"] for c in caps), 1), caps=caps,
        first_lap_s=round(laps[1][0] - laps[0][0], 1) if all(laps) else None,
        violations=summary.get("violations"), min_cm=low, trips=trips)


if __name__ == "__main__":
    if sys.argv[1] == "--stalled":  # run.sh가 판이 도는 동안 묻는다: 멈췄으면 그때를 찍는다
        since = stalled(records(Path(sys.argv[2])))
        print("" if since is None else f"{since:.0f}")
        sys.exit()
    folder = Path(sys.argv[1])
    verdict = judge(folder)
    (folder / "verdict.json").write_text(json.dumps(verdict, ensure_ascii=False, indent=1), encoding="utf-8")
    for leg in verdict["trips"]:
        print(" ".join(f"{k}={v}" for k, v in leg.items()))
    print(json.dumps({k: v for k, v in verdict.items() if k != "trips"}, ensure_ascii=False))
