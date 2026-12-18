#!/usr/bin/env python3
"""early_yield 기록 재생(README 2.2절): 이미 돈 Gazebo 판 기록에 로봇 쪽 판정 함수 approaching_peer를 대어 본다.

사용법(WSL, ROS 환경 필요: rosbag2_py로 bag을 읽는다)
    source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh
    export PYTHONPATH=$PYTHONPATH:<이 worktree>/pode/pode_fsm
    python3 replay_check.py <판 폴더> <판 이름> <출력 폴더>
      판 폴더: fleet_record.jsonl(.gz)와 bag/(mcap)가 있는 곳(예: ~/gz_runs/real1217_1218/box3_1)
    출력: <출력 폴더>/<판 이름>.txt(시각표), <출력 폴더>/<판 이름>.json(summary용 숫자).
    판 넷을 다 돌린 뒤 summarize.py가 summary.md를 만든다.

무엇을 흉내 내나(pode_fsm peer_moves.py)
- 로봇마다 0.1 s마다 approaching_peer를 FsmParams() 기본 early_yield_* 값으로 부른다.
- 시작할 수 있는 때: 다리를 달리는 중(보낸 뒤 결과 · 취소 · 다른 명령 전)이고 마지막 보고 상태가 MOVING.
- 앞길: 고정 경로 다리는 관제가 보낸 path, Nav2 목표 다리는 그 시각 직전 bag Nav2 길(plan_kept, 없으면 plan).
  길 끝이 다리 목표에서 arrival_tolerance_m 밖이거나 내 자리가 길에서 connect_tolerance_m 밖이면 판단 안 함.
- 내 자리 · 상대 자리: fleet_record on_robot_state. 상대 earlier는 _track_peers처럼 창(early_yield_window_s) 안 가장 오래된 것.
- 우선순위: 그 로봇에 마지막으로 보낸 MoveCmd/MoveOrderCmd의 priority, 없으면 -1. 청소 로봇은 pode3만.
"""
import gzip
import json
import math
import sys
from bisect import bisect_right
from collections import deque
from pathlib import Path

from pode_fsm.geometry import Polyline
from pode_fsm.local_yield import NO_PRIORITY, Peer, approaching_peer, yields_to_role
from pode_fsm.params import FsmParams

P = FsmParams()
CLEANER = "pode3"
DT = 0.1
NEAR_IN, NEAR_OUT, LOOK_BACK_S, OWN_CLOSE_M = 0.30, 0.40, 3.0, 0.02  # 마주 온 경우 정의(2.2절)
WINDOW_S = 10.0  # 서기 시작을 찾는 창: 가장 가까운 때(또는 접촉) 전 10 s
RESTART_GAP_S = 2.0  # 같은 상대를 2 s 넘게 안 고르다 다시 고르면 새 서기로 셈
CONTACT = {"box3_1": ("pode2", "pode3", 198.7)}


def load_record(folder: Path):
    f = folder / "fleet_record.jsonl"
    op = open if f.exists() else gzip.open
    f = f if f.exists() else folder / "fleet_record.jsonl.gz"
    rows = []
    with op(f, "rt") as fh:
        for line in fh:
            d = json.loads(line)
            if "t" in d:
                rows.append(d)
    rows.sort(key=lambda d: d["t"])  # 안정 정렬: 같은 시각은 기록 차례
    return rows


def read_bag(folder: Path, robots):
    import rosbag2_py as rb
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    reader = rb.SequentialCompressionReader()
    reader.open(rb.StorageOptions(uri=str(folder / "bag"), storage_id="mcap"), rb.ConverterOptions("", ""))
    all_types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    plan_topic = {r: (f"/{r}/plan_kept" if f"/{r}/plan_kept" in all_types else f"/{r}/plan") for r in robots}
    want = {f"/{r}/sim/truth" for r in robots} | set(plan_topic.values())
    reader.set_filter(rb.StorageFilter(topics=sorted(want)))
    types = {t: get_message(all_types[t]) for t in want if t in all_types}
    truth = {r: [] for r in robots}
    plans_raw = {r: [] for r in robots}
    clock = []
    while reader.has_next():
        topic, raw, ns = reader.read_next()
        r = topic.strip("/").split("/", 1)[0]
        m = deserialize_message(raw, types[topic])
        if topic.endswith("/sim/truth"):
            p, s = m.pose.pose.position, m.header.stamp
            t = s.sec + s.nanosec * 1e-9
            truth[r].append((t, p.x, p.y))
            clock.append((ns, t))
        else:
            pts = [(q.pose.position.x, q.pose.position.y) for q in m.poses]
            s = m.header.stamp
            plans_raw[r].append((ns, s.sec + s.nanosec * 1e-9, pts))
    clock.sort()
    keys = [c[0] for c in clock]

    def sim_at(ns):
        return clock[max(0, bisect_right(keys, ns) - 1)][1]

    plans = {}
    for r in robots:
        # 로봇이 그 길을 가진 때 = bag 수신 시각(시뮬 시계로 바꿈). header stamp는 길을 만든 때라 참고로만 남긴다.
        rows = sorted((sim_at(ns), stamp, pts) for ns, stamp, pts in plans_raw[r])
        plans[r] = rows
        truth[r].sort()
    return truth, plans, plan_topic


def at(series, t):
    """시각 t 직전 값(없으면 None). series는 (t, ...) 정렬 목록."""
    i = bisect_right([s[0] for s in series], t) if not hasattr(series, "_k") else bisect_right(series._k, t)
    return series[i - 1] if i else None


class Series(list):
    def freeze(self):
        self._k = [s[0] for s in self]
        return self


class Leg:
    def __init__(self, mode, path, x, y):
        self.mode, self.x, self.y = mode, x, y
        self.line = Polyline([(q[0], q[1]) for q in path]) if mode == "follow_path" and path else None


class Robot:
    def __init__(self, name):
        self.name = name
        self.pose = None
        self.state = ""
        self.priority = NO_PRIORITY
        self.order = None  # dict: goal_id, legs{seq: Leg}, done, single
        self.track = deque()

    def leg(self):
        o = self.order
        if o is None:
            return None
        if o["single"]:
            return o["legs"][1]
        return o["legs"].get(o["done"] + 1)


def legs_of(d):
    return {x["seq_id"]: Leg(x["mode"], x.get("path") or [], x["x"], x["y"]) for x in d.get("base", [])}


def replay(folder: Path, run: str, out: Path):
    rows = load_record(folder)
    head = next((d for d in rows if d.get("recorded")), None)
    robots = sorted({d["robot"] for d in rows if d.get("out") in ("MoveCmd", "MoveOrderCmd")})
    truth, plans, plan_topic = read_bag(folder, robots)
    truth = {r: Series(v).freeze() for r, v in truth.items()}
    plans = {r: Series(v).freeze() for r, v in plans.items()}
    R = {r: Robot(r) for r in robots}
    t_end = rows[-1]["t"]
    picks = {r: [] for r in robots}  # (t, peer, gap, along) 고른 때마다
    unknown = {r: 0.0 for r in robots}  # 앞길을 몰라 판단 안 한 시간
    unknown_why = {r: {"no_plan": 0.0, "plan_end_off": 0.0, "pose_off_plan": 0.0} for r in robots}
    can_time = {r: 0.0 for r in robots}
    legs_log = []
    diag = {}  # (로봇, 상대) -> [(t, 안 고른 까닭 ...)]
    i, tick = 0, math.ceil(rows[0]["t"] / DT) * DT

    def on_row(d):
        t = d["t"]
        kind = d.get("in") or d.get("out")
        if kind == "on_robot_state":
            a = d["args"]
            r = R.get(a[0])
            if r is None:
                return
            r.pose, r.state = (float(a[1]), float(a[2])), a[4]
            r.track.append((t, r.pose[0], r.pose[1]))
            while len(r.track) > 1 and t - r.track[1][0] >= P.early_yield_window_s:
                r.track.popleft()
            return
        rb = d.get("robot") or (d["args"][0] if d.get("args") else None)
        r = R.get(rb) if isinstance(rb, str) else None
        if r is None:
            return
        if kind == "MoveCmd":
            r.priority = int(d.get("priority", NO_PRIORITY))
            mode = "nav_goal" if d.get("mode") == "nav_goal" else "follow_path"
            r.order = {"goal_id": d["goal_id"], "legs": {1: Leg(mode, d.get("path") or [], d["x"], d["y"])},
                       "done": 0, "single": True, "oid": None}
            legs_log.append((t, r.name, f"MoveCmd goal {d['goal_id']} {mode} -> {d.get('target_id')} pri {r.priority}"))
        elif kind == "MoveOrderCmd":
            r.priority = int(d.get("priority", NO_PRIORITY))
            if d.get("update_id", 0) > 0 and r.order is not None and r.order.get("oid") == d["order_id"]:
                r.order["legs"].update(legs_of(d))
                r.order["goal_id"] = d["goal_id"]
            else:
                r.order = {"goal_id": d["goal_id"], "legs": legs_of(d), "done": 0, "single": False,
                           "oid": d["order_id"]}
            legs_log.append((t, r.name, f"MoveOrderCmd goal {d['goal_id']} {d['order_id']} u{d.get('update_id')} "
                                        f"base {[(x['seq_id'], x['mode']) for x in d.get('base', [])]} pri {r.priority}"))
        elif kind in ("DockCmd", "RetreatCmd", "FillCmd", "SwapCmd"):
            if kind in ("DockCmd", "RetreatCmd"):
                if r.order is not None:
                    legs_log.append((t, r.name, f"{kind}: leg off"))
                r.order = None
        elif kind == "CancelCmd":
            if r.order is not None and d.get("goal_id") == r.order["goal_id"]:
                r.order = None
                legs_log.append((t, r.name, f"CancelCmd goal {d.get('goal_id')}"))
        elif kind == "on_move_result":
            a = d["args"]
            if r.order is not None and a[1] == r.order["goal_id"] and a[3] != "SUPERSEDED":
                r.order = None
                legs_log.append((t, r.name, f"result goal {a[1]} ok={a[2]} {a[3]}"))
        elif kind == "on_move_feedback":
            a = d["args"]
            if r.order is not None and a[1] == r.order["goal_id"] and not r.order["single"]:
                r.order["done"] = max(r.order["done"], int(a[2]))
        elif kind == "EventOut" and d.get("code") == "SEGMENT_DONE" and r.order is not None and not r.order["single"]:
            det = d.get("detail", "")
            if det.startswith(f"{r.order['oid']} seq "):
                r.order["done"] = max(r.order["done"], int(det.split()[2]))

    while tick <= t_end:
        while i < len(rows) and rows[i]["t"] <= tick + 1e-9:
            on_row(rows[i])
            i += 1
        for r in R.values():
            leg = r.leg()
            def mark(code):  # 왜 안 골랐나(진단용, 판정에는 안 쓴다)
                for o in R.values():
                    if o.name != r.name:
                        diag.setdefault((r.name, o.name), []).append((round(tick, 1), code))
            if leg is None:
                mark("no_leg")
                continue
            if r.state != "MOVING" or r.pose is None:
                mark("not_moving")
                continue
            can_time[r.name] += DT
            if leg.mode == "follow_path":
                line = leg.line
                if line is None:
                    mark("no_line")
                    continue
                here_s, _ = line.project(r.pose)
            else:
                pl = at(plans[r.name], tick)
                why = None
                if pl is None or len(pl[2]) == 0:
                    why = "no_plan"
                else:
                    line = Polyline(pl[2])
                    if math.dist(line.points[-1], (leg.x, leg.y)) > P.arrival_tolerance_m:
                        why = "plan_end_off"
                    else:
                        here_s, off = line.project(r.pose)
                        if off > P.connect_tolerance_m:
                            why = "pose_off_plan"
                if why:
                    unknown[r.name] += DT
                    unknown_why[r.name][why] += DT
                    mark("no_line")
                    continue
            others = [Peer(o.name, o.pose[0], o.pose[1], o.priority, o.name == CLEANER)
                      for o in R.values() if o.name != r.name and o.pose is not None]
            earlier = {o.name: (o.track[0][1], o.track[0][2]) for o in R.values()
                       if o.name != r.name and o.track}
            peer = approaching_peer(line, here_s, r.pose, r.name, r.priority, r.name == CLEANER, others,
                                    earlier, P.early_yield_corridor_m, P.early_yield_ahead_m,
                                    P.early_yield_close_m)
            for o in others:  # approaching_peer와 같은 차례로 걸린 조건
                so, oo = line.project((o.x, o.y), s_min=here_s)
                al = so - here_s
                if o.name not in earlier:
                    code = "no_track"
                elif al <= 1e-3 or al > P.early_yield_ahead_m:
                    code = "not_ahead"
                elif oo > P.early_yield_corridor_m:
                    code = "off_corridor"
                elif math.dist(earlier[o.name], r.pose) - math.dist((o.x, o.y), r.pose) <= P.early_yield_close_m:
                    code = "not_closing"
                elif not yields_to_role(r.name, r.priority, r.name == CLEANER, o):
                    code = "higher"
                else:
                    code = "pick"
                diag.setdefault((r.name, o.name), []).append((round(tick, 1), code, round(al, 3), round(oo, 3)))
            if peer is not None:
                s, _ = line.project((peer.x, peer.y), s_min=here_s)
                picks[r.name].append((round(tick, 1), peer.name, math.dist((peer.x, peer.y), r.pose),
                                      s - here_s, leg.mode, r.priority, peer.priority))
        tick = round(tick + DT, 6)

    # ---- 서기 시작: 로봇 · 상대별, 2 s 넘게 안 고르다 다시 고르면 새로 ----
    starts = []
    for rn, lst in picks.items():
        last = {}
        for t, pn, gap, along, mode, mp, pp in lst:
            if pn not in last or t - last[pn] > RESTART_GAP_S + 1e-6:
                starts.append({"t": t, "robot": rn, "peer": pn, "gap": gap, "along": along, "mode": mode,
                               "my_pri": mp, "peer_pri": pp})
            last[pn] = t
    starts.sort(key=lambda s: s["t"])

    # ---- 마주 온 경우: 참 자세 중심 거리 ----
    def tpos(r, t):
        s = at(truth[r], t)
        return None if s is None else (s[1], s[2])

    episodes = []
    t_lo = max(v[0][0] for v in truth.values() if v)
    t_hi = min(v[-1][0] for v in truth.values() if v)
    pairs = [(a, b) for k, a in enumerate(robots) for b in robots[k + 1:]]
    for a, b in pairs:
        inside, ep = False, None
        t = t_lo
        while t <= t_hi:
            pa, pb = tpos(a, t), tpos(b, t)
            d = math.dist(pa, pb)
            if not inside and d < NEAR_IN:
                inside = True
                ep = {"a": a, "b": b, "t_in": round(t, 2), "t_min": round(t, 2), "d_min": d}
            elif inside:
                if d < ep["d_min"]:
                    ep["t_min"], ep["d_min"] = round(t, 2), d
                if d > NEAR_OUT:
                    inside = False
                    ep["t_out"] = round(t, 2)
                    episodes.append(ep)
            t = round(t + 0.05, 6)
        if inside:
            ep["t_out"] = None
            episodes.append(ep)
    for ep in episodes:
        a, b, t = ep["a"], ep["b"], ep["t_in"]
        t0 = t - LOOK_BACK_S
        a0, a1, b0, b1 = tpos(a, t0), tpos(a, t), tpos(b, t0), tpos(b, t)
        if a0 is None or b0 is None:
            ep["head_on"] = False
            continue
        # 자기 움직임으로 다가온 양: 상대를 그 끝(t) 자리에 두고 내 자리만 t0 -> t로 옮긴 거리 줄어듦
        ep["own_a"] = math.dist(a0, b1) - math.dist(a1, b1)
        ep["own_b"] = math.dist(b0, a1) - math.dist(b1, a1)
        # 참고: 상대를 시작(t0) 자리에 둔 경우
        ep["own_a_t0"] = math.dist(a0, b0) - math.dist(a1, b0)
        ep["own_b_t0"] = math.dist(b0, a0) - math.dist(b1, a0)
        ep["head_on"] = ep["own_a"] > OWN_CLOSE_M and ep["own_b"] > OWN_CLOSE_M
        ep["head_on_t0"] = ep["own_a_t0"] > OWN_CLOSE_M and ep["own_b_t0"] > OWN_CLOSE_M

    def role_at(name, t):
        """시각 t에 그 로봇에 마지막으로 보낸 이동 명령 priority."""
        pri = NO_PRIORITY
        for d in rows:
            if d["t"] > t:
                break
            if d.get("out") in ("MoveCmd", "MoveOrderCmd") and d.get("robot") == name:
                pri = int(d.get("priority", NO_PRIORITY))
        return pri

    def first_pick(rn, pn, t_lo_, t_hi_):
        for t, p, gap, along, mode, mp, pp in picks[rn]:
            if p == pn and t_lo_ - 1e-6 <= t <= t_hi_ + 1e-6:
                return {"t": t, "gap": gap, "along": along, "mode": mode}
        return None

    def judge(a, b, t_ref):
        pa, pb = role_at(a, t_ref), role_at(b, t_ref)
        a_low = yields_to_role(a, pa, a == CLEANER, Peer(b, 0, 0, pb, b == CLEANER))
        low, high = (a, b) if a_low else (b, a)
        return low, high, {a: pa, b: pb}

    def why_not(rn, pn, t0_, t1_):
        """창 안에서 낮은 쪽이 그 상대를 안 고른 까닭별 시간(s)과, 앞(0 ~ ahead_m)에 있던 때 가장 작은 옆 거리."""
        cnt, lat = {}, None
        for row in diag.get((rn, pn), []):
            if t0_ - 1e-6 <= row[0] <= t1_ + 1e-6:
                cnt[row[1]] = round(cnt.get(row[1], 0.0) + DT, 1)
                if len(row) > 2 and 1e-3 < row[2] <= P.early_yield_ahead_m:
                    lat = row[3] if lat is None else min(lat, row[3])
        return {"time_s": cnt, "min_lateral_ahead_m": lat}

    cases = []
    for ep in episodes:
        if not ep.get("head_on"):
            continue
        low, high, pri = judge(ep["a"], ep["b"], ep["t_in"])
        lo_pick = first_pick(low, high, ep["t_min"] - WINDOW_S, ep["t_min"])
        hi_pick = first_pick(high, low, ep["t_min"] - WINDOW_S, ep["t_min"])
        ep["why_not"] = why_not(low, high, ep["t_min"] - WINDOW_S, ep["t_min"])
        cases.append({**ep, "low": low, "high": high, "pri": pri, "low_pick": lo_pick, "high_pick": hi_pick,
                      "lead_s": None if lo_pick is None else round(ep["t_min"] - lo_pick["t"], 2),
                      "pass_b": lo_pick is not None and lo_pick["t"] < ep["t_min"],
                      "pass_c": hi_pick is None})
    contact = None
    if run in CONTACT:
        a, b, tc = CONTACT[run]
        low, high, pri = judge(a, b, tc)
        lo_pick = first_pick(low, high, tc - WINDOW_S, tc)
        hi_pick = first_pick(high, low, tc - WINDOW_S, tc)
        contact = {"why_not": why_not(low, high, tc - WINDOW_S, tc), "a": a, "b": b, "t": tc, "low": low, "high": high, "pri": pri, "low_pick": lo_pick,
                   "high_pick": hi_pick, "lead_s": None if lo_pick is None else round(tc - lo_pick["t"], 2),
                   "pass_a": lo_pick is not None and tc - lo_pick["t"] > 1.0, "pass_c": hi_pick is None,
                   "d_truth": math.dist(tpos(a, tc), tpos(b, tc))}
    for s in starts:
        s["in_case"] = any({s["robot"], s["peer"]} == {c["a"], c["b"]} and
                           c["t_min"] - WINDOW_S - 1e-6 <= s["t"] <= c["t_min"] + 1e-6 for c in cases)

    res = {"run": run, "robots": robots, "plan_topic": plan_topic, "episodes": episodes, "cases": cases,
           "contact": contact, "starts": starts, "unknown_s": {k: round(v, 1) for k, v in unknown.items()},
           "unknown_why_s": {k: {w: round(x, 1) for w, x in v.items()} for k, v in unknown_why.items()},
           "can_start_s": {k: round(v, 1) for k, v in can_time.items()}, "params": {
               "ahead_m": P.early_yield_ahead_m, "corridor_m": P.early_yield_corridor_m,
               "window_s": P.early_yield_window_s, "close_m": P.early_yield_close_m,
               "arrival_tolerance_m": P.arrival_tolerance_m, "connect_tolerance_m": P.connect_tolerance_m},
           "head": bool(head)}
    (out / f"{run}.json").write_text(json.dumps(res, indent=1, ensure_ascii=False), encoding="utf-8")

    # ---- 시각표 ----
    L = [f"# {run} 기록 재생 시각표 (replay_check.py)", f"앞길 토픽: {plan_topic}",
         f"판단할 수 있던 시간(다리 달림 + MOVING) s: {res['can_start_s']}",
         f"앞길을 몰라 판단 안 한 시간 s: {res['unknown_s']} 까닭별 {res['unknown_why_s']}", "",
         "## 참 자세 0.30 m 아래로 든 경우(마주 옴 판정 포함)"]
    for ep in episodes:
        L.append(f"{ep['a']}:{ep['b']} in {ep['t_in']} min {ep['t_min']} ({ep['d_min']:.3f} m) out {ep['t_out']} "
                 f"own_a {ep.get('own_a', float('nan')):+.3f} own_b {ep.get('own_b', float('nan')):+.3f} "
                 f"(t0 기준 {ep.get('own_a_t0', float('nan')):+.3f} {ep.get('own_b_t0', float('nan')):+.3f}) "
                 f"마주 옴={ep.get('head_on')}")
    L += ["", "## 서기 시작(로봇 -> 상대, 그때 기록 자세 중심 거리, 길 따라 거리, 다리 종류, 내 · 상대 우선순위, 마주 온 경우 창 안)"]
    for s in starts:
        L.append(f"{s['t']:7.1f} {s['robot']} -> {s['peer']} gap {s['gap']:.3f} along {s['along']:.3f} "
                 f"{s['mode']} pri {s['my_pri']}/{s['peer_pri']} in_case={s['in_case']}")
    L += ["", "## 마주 온 경우 · 접촉: 창(10 s) 안에서 낮은 쪽이 그 상대를 안 고른 까닭별 시간 s, 앞에 있을 때 가장 작은 옆 거리 m"]
    for c in cases + ([contact] if contact else []):
        tt = c.get("t_min", c.get("t"))
        L.append(f"{c['low']} -> {c['high']} (가장 가까운 때/접촉 {tt}): {c['why_not']['time_s']} "
                 f"min_lateral_ahead {c['why_not']['min_lateral_ahead_m']}")
    L += ["", "## 다리 바뀜"]
    L += [f"{t:7.2f} {r} {txt}" for t, r, txt in legs_log]
    # 경우 · 접촉 앞 자세한 시각표
    windows = [(c["t_min"] - WINDOW_S, c["t_min"] + 1.0, f"마주 온 경우 {c['a']}:{c['b']} min {c['t_min']}")
               for c in cases]
    if contact:
        windows.append((contact["t"] - WINDOW_S, contact["t"] + 1.0, f"접촉 {contact['a']}:{contact['b']} {contact['t']}"))
    for w0, w1, title in windows:
        L += ["", f"## {title}: {w0:.1f} ~ {w1:.1f} s, 0.5 s마다",
              "t | 참 중심 거리 | 로봇별: 기록 자세 · 상태 · 다리 · 그 시각 고른 상대"]
        names = [n for n in robots]
        t = round(math.ceil(w0 * 2) / 2, 2)
        # 이 창만 다시 돌린다(상태 · 다리 재현)
        st = {n: Robot(n) for n in names}
        Rsave = dict(R)
        R.clear()
        R.update(st)
        rows_i = 0
        while t <= w1:
            while rows_i < len(rows) and rows[rows_i]["t"] <= t + 1e-9:
                on_row(rows[rows_i])
                rows_i += 1
            parts = []
            for n in names:
                r = R[n]
                leg = r.leg()
                lg = "-" if leg is None else (f"{leg.mode}->({leg.x:.2f},{leg.y:.2f})")
                pk = [p for (tt, p, *_r) in picks[n] if abs(tt - t) < 0.051]
                pz = "-" if r.pose is None else f"({r.pose[0]:.2f},{r.pose[1]:.2f})"
                parts.append(f"{n} {pz} {r.state} {lg} pick={pk[0] if pk else '-'}")
            dd = []
            for a, b in pairs:
                pa, pb = tpos(a, t), tpos(b, t)
                dd.append(f"{a[-1]}{b[-1]}={math.dist(pa, pb):.2f}")
            L.append(f"{t:7.2f} | {' '.join(dd)} | " + " | ".join(parts))
            t = round(t + 0.5, 2)
        R.clear()
        R.update(Rsave)
        legs_log.clear()
    (out / f"{run}.txt").write_text("\n".join(L) + "\n", encoding="utf-8")
    print(f"{run}: episodes {len(episodes)} head-on {len(cases)} starts {len(starts)} "
          f"contact {contact and (contact['low_pick'], contact['lead_s'], contact['pass_a'])}")


if __name__ == "__main__":
    replay(Path(sys.argv[1]).expanduser(), sys.argv[2], Path(sys.argv[3]))
