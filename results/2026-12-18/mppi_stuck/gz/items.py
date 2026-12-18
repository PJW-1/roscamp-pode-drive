#!/usr/bin/env python3
"""기록 항목(판정 안 함): 켠 것마다 실제로 돌았는지와 값. items.py <판 폴더> → items.json과 요약 글.
시각은 모두 시뮬 시간. 자리는 gz 참 자세(/podeN/sim/truth), 관제가 한 일은 fleet_record.jsonl에서 읽는다."""
import json
import math
import re
import sys
from bisect import bisect_left
from collections import Counter
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]
sys.path[:0] = [str(HERE), str(ROOT / "results/2026-12-17/real_3robot/scripts")]
import judge as jd  # noqa: E402
import metrics as mt  # noqa: E402
import movers as mv  # noqa: E402
import watch_items as wi  # noqa: E402
from fleet_core.common.params import load_params  # noqa: E402
from fleet_core.fleet_map import SHARED, load_fleet_map  # noqa: E402
from fleet_core.fleet_map.keepout import in_keepout  # noqa: E402
from fleet_core.traffic.zone.clean_share import is_wide, solid_rects  # noqa: E402

CLEANER = jd.CLEANER
wi.CLEANER = CLEANER
XY = re.compile(r"lethal ahead at \((-?[\d.]+), (-?[\d.]+)\)")
PAST_TOUCH = (0.74, 0.29)  # 계획기 주문 판 lattice_2의 접촉 자리


def read(folder):
    """참 자세 · AMCL 자세를 머리글 시각(시뮬 시간)으로."""
    import rosbag2_py as rb
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    # 압축 안 된 bag(녹화기가 끝맺지 못해 reindex로 메타데이터만 다시 만든 판)은 압축 읽개가 받지 않는다
    reader = rb.SequentialCompressionReader() if "compression_mode: FILE" in (folder / "bag/metadata.yaml").read_text() else rb.SequentialReader()
    reader.open(rb.StorageOptions(uri=str(folder / "bag"), storage_id="mcap"), rb.ConverterOptions("", ""))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
    got = {k: {r: [] for r in jd.ROBOTS} for k in ("truth", "amcl")}
    names = {f"/{r}/{topic}": (k, r) for r in jd.ROBOTS for k, topic in (("truth", "sim/truth"), ("amcl", "amcl_pose"))}
    while reader.has_next():
        topic, raw, _ = reader.read_next()
        if topic in names:
            k, r = names[topic]
            m = deserialize_message(raw, types[topic])
            p, q, s = m.pose.pose.position, m.pose.pose.orientation, m.header.stamp
            got[k][r].append((s.sec + s.nanosec * 1e-9, p.x, p.y, 2.0 * math.atan2(q.z, q.w)))
    for k in got:
        for r in got[k]:
            got[k][r].sort()
    return got


def at(track, t):
    """시각 t의 자세(앞뒤 기록을 이음)."""
    i = bisect_left(track, (t,))
    if i <= 0 or i >= len(track):
        return None
    a, b = track[i - 1], track[i]
    u = (t - a[0]) / (b[0] - a[0]) if b[0] > a[0] else 0.0
    return (a[1] + u * (b[1] - a[1]), a[2] + u * (b[2] - a[2]), a[3] + u * math.remainder(b[3] - a[3], math.tau))


def point_gap(x, y, rects):
    return min((mv.poly_dist([(x, y), (x, y)], r) for r in rects), default=math.inf)


def legs_of(records):
    """청소 로봇 다리: [(이름, 방식, 시작, 끝, 목표)]. 끝은 결과나 취소, 다음 다리가 먼저면 그때."""
    out, now = [], {}
    for r in records:
        if r.get("out") in ("MoveCmd", "MoveOrderCmd") and r["robot"] == CLEANER:
            for leg in now.values():
                out.append((*leg, r["t"]))
            now = {}
            if r["out"] == "MoveCmd":
                now[r["goal_id"]] = (r["target_id"], r.get("mode", "follow_path"), (r["x"], r["y"]), r["t"])
            else:
                base = r["base"][-1]
                modes = "+".join(sorted({b["mode"] for b in r["base"]}))
                now[r["goal_id"]] = (f"order to {base['end_node']}", modes, (base["x"], base["y"]), r["t"])
        elif (r.get("in") == "on_move_result" and r["args"][0] == CLEANER and r["args"][1] in now
              or r.get("out") == "CancelCmd" and r["robot"] == CLEANER and r["goal_id"] in now):
            gid = r["args"][1] if r.get("in") else r["goal_id"]
            out.append((*now.pop(gid), r["t"]))
    return out + [(*leg, records[-1]["t"]) for leg in now.values()]


def main():
    folder = Path(sys.argv[1])
    records = [json.loads(line) for line in open(folder / "fleet_record.jsonl", encoding="utf-8") if line.strip()]
    records = [r for r in records if "t" in r]
    site, body = load_fleet_map("v7"), mt.footprint()
    rects, boxes = mt.arena_rects(), jd.boxes(folder)
    walls, shelves = rects[:4], rects[4:]
    log, pos = jd.log_text(folder), read(folder)
    truth, amcl = pos["truth"], pos["amcl"]
    events = [(r["t"], r["robot"], r["code"], r["detail"], r["level"]) for r in records if r.get("out") == "EventOut"]
    clean = Counter(c for _, who, c, _, _ in events if who == CLEANER)
    out, say = {}, []

    def body_at(robot, t):
        p = at(truth[robot], t)
        return None if p is None else mv.to_world(body, *p)

    legs = legs_of(records)

    # ---- 청소: 물체 앞 멈춤 · 잘못 막음 ----
    stops = []
    for t, who, code, detail, _ in events:
        if code != "CLEAN_AVOID_STOP" or who != CLEANER:
            continue
        hit = XY.search(detail)
        x, y = float(hit[1]), float(hit[2])
        box = min((point_gap(x, y, [r]), n) for n, r in boxes.items())
        others = [(point_gap(x, y, [b]), r) for r in jd.CARRIERS if (b := body_at(r, t))]
        robot, shelf = min(others, default=(math.inf, "-")), point_gap(x, y, shelves)
        # 비용 지도 한 칸(1 cm)과 라이다 · AMCL 어긋남을 더해 5 cm 안이면 그것을 본 것으로 친다
        kind = ("상자" if box[0] <= 0.05 else "다른 로봇" if robot[0] <= 0.05 else "진열대 · 벽" if
                min(shelf, point_gap(x, y, walls)) <= 0.05 else "잘못 막음")
        stops.append(dict(t=round(t, 1), what=detail.split(":")[0], at=(x, y), kind=kind, box=f"{box[1]} {box[0] * 100:.1f}",
                          robot=f"{robot[1]} {robot[0] * 100:.1f}", shelf=round(shelf * 100, 1)))
    out["avoid_stops"] = stops
    out["avoid_codes"] = {k: clean[k] for k in ("CLEAN_AVOID_STOP", "CLEAN_AVOID_AROUND", "CLEAN_AVOID_GAP", "CLEAN_AVOID_RETRY",
                                                "CLEAN_AVOID_REMEMBER", "CLEAN_DETOUR", "CLEAN_DETOUR_FAILED", "CLEAN_LINE_SKIPPED")}
    kinds = Counter(s["kind"] for s in stops)
    say.append(f"물체 앞 멈춤 {len(stops)}번({dict(kinds)}), 잘못 막음 {kinds['잘못 막음']}번 · 그 밖 {out['avoid_codes']}")

    # ---- 2 cm 안까지 붙은 때(접촉은 아님). 도킹한 벽 앞처럼 원래 붙는 곳도 나온다 ----
    close = []
    things = [("벽 · 진열대", rects), *((n, [r]) for n, r in boxes.items())]
    for r in jd.ROBOTS:
        track = jd.dense(truth[r], 0.1)
        other = {q: {p[0]: p for p in jd.dense(truth[q], 0.1)} for q in jd.ROBOTS if q > r}
        for name, gap_of in ([(n, lambda p, q=q: jd.clearance([p], body, q)) for n, q in things]
                             + [(q, lambda p, o=o: jd.between([p], [o[p[0]]], body) if p[0] in o else math.inf) for q, o in other.items()]):
            spell = None  # 2 cm 안에 있는 동안을 한 번으로 묶는다
            for p in [*track, None]:
                d = math.inf if p is None else gap_of(p)
                if d <= 0.02:
                    if spell is None or d < spell[0]:
                        spell = (d, p[0] * 0.1, tuple(round(v, 3) for v in p[1:3]), spell[3] if spell else p[0] * 0.1)
                    last = p[0] * 0.1
                elif spell:
                    leg = next((g for g in reversed(legs) if r == CLEANER and g[3] <= spell[1] <= g[4]), None)
                    close.append(dict(robot=r, to=name, cm=round(spell[0] * 100, 2), t=round(spell[1], 1), at=spell[2], s=round(last - spell[3], 1),
                                      state=leg[0] if leg else ""))
                    spell = None
    out["close"] = sorted(close, key=lambda c: c["cm"])
    say.append(f"2 cm 안까지 붙은 때 {len(close)}번: " + "; ".join(
        f"{c['robot']}-{c['to']} {c['cm']} cm({c['t']} s, {c['at']}, {c['s']} s 동안{', ' + c['state'] if c['state'] else ''})" for c in out["close"][:12]))

    # ---- 가장자리 다리 ----
    edge_ev = [(round(t, 1), c, d[:140]) for t, who, c, d, _ in events if who == CLEANER and (c.startswith("CLEAN_EDGE") or d.startswith("edge "))]
    edge_gap = []
    for name, _, _, t0, t1 in legs:
        if name.startswith("clean_edge"):
            track = [p for p in truth[CLEANER] if t0 <= p[0] <= t1]
            if track:
                w, s = (jd.clearance(track, body, q) * 100 for q in (walls, shelves))
                b = min((jd.clearance(track, body, [q]) * 100, n) for n, q in boxes.items())
                edge_gap.append(dict(leg=name, t0=round(t0, 1), t1=round(t1, 1), wall_cm=round(w, 2), shelf_cm=round(s, 2), box=f"{b[1]} {b[0]:.1f}"))
    out["edge"] = dict(done=clean["CLEAN_EDGE_LEG_DONE"], lap=clean["CLEAN_EDGE_DONE"], back=clean["CLEAN_EDGE_BACK"],
                       deferred=sum(c == "CLEAN_LINE_DEFERRED" for _, c, _ in edge_ev), skipped=sum(c == "CLEAN_LINE_SKIPPED" for _, c, _ in edge_ev),
                       legs=edge_gap, events=edge_ev)
    low = min((g["wall_cm"] for g in edge_gap), default=None)
    say.append(f"가장자리 다리 끝냄/미룸/포기 {out['edge']['done']}/{out['edge']['deferred']}/{out['edge']['skipped']}, "
               f"보낸 다리 {len(edge_gap)}, 벽 최소 틈 {low} cm, 진열대 최소 틈 {min((g['shelf_cm'] for g in edge_gap), default=None)} cm")

    # ---- 청소 로봇이 Nav2 다리에서 돌아설 때 진열대 틈 ----
    turns = []
    for name, mode, goal, t0, t1 in legs:
        if "nav" not in mode:
            continue
        track = [p for p in truth[CLEANER] if t0 <= p[0] <= t1]
        turning = []
        for a, b in zip(track, track[1:], strict=False):
            dt = b[0] - a[0]
            if dt > 0 and abs(math.remainder(b[3] - a[3], math.tau)) / dt > 0.4 and math.dist(a[1:3], b[1:3]) / dt < 0.05:
                turning.append(b)
        near = [p for p in track if math.dist(p[1:3], PAST_TOUCH) <= 0.12]
        def low_of(points):
            g = min(((jd.clearance([p], body, shelves) * 100, p) for p in points), default=None)
            return None if g is None else dict(cm=round(g[0], 2), at=(round(g[1][1], 3), round(g[1][2], 3)), t=round(g[1][0], 1))
        turns.append(dict(leg=name, mode=mode, goal=tuple(round(v, 3) for v in goal), t0=round(t0, 1), t1=round(t1, 1),
                          whole=low_of(track), turning=low_of(turning), near_past_touch=low_of(near)))
    out["nav2_legs"] = turns
    for key, text in (("turning", "제자리 돌 때"), ("near_past_touch", "(0.74, 0.29) 12 cm 안"), ("whole", "Nav2 다리 전체")):
        got = [(g[key]["cm"], g["leg"], g[key]["at"], g[key]["t"]) for g in turns if g[key]]
        say.append(f"청소 로봇 Nav2 다리 {len(turns)}개, {text}: 진열대 최소 틈 {min(got) if got else '해당 없음'}")

    # ---- 운반 로봇: 금지 구역 안 출발 · 길 못 만듦 ----
    starts, seen = [], set()
    for r in records:
        if r.get("out") == "MoveOrderCmd" and r["robot"] in jd.CARRIERS:
            for b in r["base"]:
                key = (r["robot"], r["order_id"], b["seq_id"])
                if b["mode"] == "nav_goal" and key not in seen:
                    seen.add(key)
    done_at = {}
    for t, who, code, detail, _ in events:
        if code == "SEGMENT_DONE" and (m := re.match(r"(\S+) seq (\d+) \((\w+)\) to (\S+)", detail)):
            done_at[who, m[1], int(m[2])] = t
    unstarted = []  # 앞 조각이 끝나지 않아 시작하지 않은 goal(주문이 바뀌거나 끊김)
    for who, oid, seq in sorted(seen):
        sent, first = next((r["t"], r["base"][0]["seq_id"]) for r in records if r.get("out") == "MoveOrderCmd" and r["order_id"] == oid)
        t = sent if seq == first else done_at.get((who, oid, seq - 1))
        if t is None:
            unstarted.append((who, oid, seq))
        p = at(truth[who], t) if t else None
        if p and in_keepout(site, p[0], p[1]):
            starts.append((round(t, 1), who, oid, seq, tuple(round(v, 3) for v in p[:2])))
    fails = [(float(m[1]), m[2], m[4][:150]) for m in jd.LOG.finditer(log) if "GridBased plugin failed" in m[4]]
    plans = [r for r in records if r.get("in") == "on_move_plan" and len(r["args"][3]) > 1]
    cross = [(round(r["t"], 1), r["args"][0], round(c, 3)) for r in plans
             if (c := wi.inside_after_leaving(r["args"][3], lambda x, y: in_keepout(site, x, y))) > wi.CROSS_M]
    retries = re.findall(r"\[(pode\d)\.pode_fsm\]: (.*plan.*(?:retry|again|back).*)", log)
    seen -= set(unstarted)
    out["keepout"] = dict(nav_goals=len(seen), unstarted=unstarted, started_inside=starts, plan_failed=fails, cross=cross, retries=retries[:20])
    say.append(f"운반 Nav2 goal {len(seen)}개 가운데 금지 구역 안 출발 {len(starts)}번 {starts[:4]}, 길 못 만듦(세 대) {len(fails)}번 "
               f"{dict(Counter(f[1] for f in fails))}, 금지 구역을 가로지르는 길 {len(cross)}/{len(plans)}, 길 만들기 재시도 {len(retries)}번")

    # ---- 소리 없는 멈춤 ----
    private = [site.node_pose(n) for n, q in site.nodes.items() if n not in getattr(site, "front_only", ())
               and (q.zone is None or site.zones[q.zone].kind != SHARED)]
    silent = [(round(t, 1), round(s, 1), tuple(round(v, 3) for v in p)) for t, s, p in wi.silent_stops(records, private)]
    out["silent"] = silent
    say.append(f"청소 로봇 소리 없는 멈춤(쥘 수 없는 지점 18 cm 안, 사건 없이 10 s 넘게) {len(silent)}번 {silent}")

    # ---- 넓은 곳 나눠 쓰기 ----
    params = load_params(str(folder / "fleet_params.yaml"))
    # 기록기는 빈 path를 적지 않는다(Nav2 goal 다리)
    paths = {r["goal_id"]: [p[:2] for p in r["path"]] for r in records if r.get("out") == "MoveCmd" and r["robot"] == CLEANER and r.get("path")}
    wide, hollow, passed = 0, [], []
    finished = {r["args"][1] for r in records if r.get("in") == "on_move_result" and r["args"][0] == CLEANER and r["args"][2]}
    sent = {(r["target_id"], r["t"]): r["goal_id"] for r in records if r.get("out") == "MoveCmd" and r["robot"] == CLEANER}
    for name, _, _, t0, t1 in legs:
        gid = sent.get((name, t0))
        if not name.startswith("clean_line") or len(paths.get(gid, ())) < 2:
            continue
        if not is_wide(tuple(tuple(p) for p in paths[gid]), solid_rects(site), site.bounds(), params):
            continue
        wide += 1
        track = [p for p in truth[CLEANER] if t0 <= p[0] <= t1]
        gaps = [(math.dist(p[1:3], q[:2]), r) for p in track[::5] for r in jd.CARRIERS if (q := at(truth[r], p[0]))]
        if gaps and min(gaps)[0] <= 0.40:
            passed.append((name, round(t0, 1), min(gaps)[1], round(min(gaps)[0], 3)))
        # 헛멈춤: 넓은 줄에서 운반 로봇 때문에 세웠는데 그 뒤 10 s 동안 어느 운반 로봇도 0.40 m 안에 오지 않음
        why = next(((c, d) for t, who, c, d, _ in events if who == CLEANER and abs(t - t1) <= 0.6
                    and c in ("CLEAN_YIELD", "CLEAN_LINE_WAIT", "CLEAN_HOME", "CLEAN_LINE_DEFERRED", "CLEAN_STUCK")
                    and re.search(r"pode[12]", d)), None)
        if why and gid not in finished:  # 다 닦고 끝난 다리 뒤의 기다림은 세움이 아니다
            p0 = at(truth[CLEANER], t1)
            later = [math.dist(p0[:2], q[:2]) for k in range(21) for r in jd.CARRIERS if (q := at(truth[r], t1 + k * 0.5))] if p0 else []
            hollow.append(dict(leg=name, t=round(t1, 1), why=f"{why[0]} {why[1][:100]}", nearest_m=round(min(later), 3) if later else None,
                               hollow=bool(later) and min(later) > 0.40))
    out["share"] = dict(wide_legs=wide, passed_within_40cm=passed, stopped=hollow)
    say.append(f"넓은 줄 다리 {wide}개, 그 가운데 운반 로봇이 40 cm 안을 지난 다리 {len(passed)}개, 운반 로봇 때문에 세움 {len(hollow)}번, "
               f"헛멈춤 {sum(h['hollow'] for h in hollow)}번")

    # ---- (0, 0) 자세 보고 · AMCL 오차 ----
    n, zero, rep = Counter(), Counter(), {r: [] for r in jd.ROBOTS}
    for r in records:
        if r.get("in") == "on_robot_state":
            name, x, y, yaw = r["args"][:4]
            n[name] += 1
            zero[name] += x == 0 and y == 0
            if (p := at(truth[name], r["t"])) and not (x == 0 and y == 0):
                rep[name].append(math.dist((x, y), p[:2]) * 100)
    out["zero_pose"] = {r: f"{zero[r]}/{n[r]}" for r in jd.ROBOTS}
    say.append("(0, 0) 자세 보고 " + " · ".join(f"{r} {v}" for r, v in out["zero_pose"].items()))

    def stat(v):
        v = sorted(v)
        return dict(n=len(v), mean=round(sum(v) / len(v), 2), p95=round(v[int(0.95 * (len(v) - 1))], 2), max=round(v[-1], 2)) if v else None
    out["amcl"] = {}
    for r in jd.ROBOTS:
        pairs = [(a, p) for a in amcl[r] if (p := at(truth[r], a[0]))]
        out["amcl"][r] = dict(pos_cm=stat([math.dist(a[1:3], p[:2]) * 100 for a, p in pairs]),
                              yaw_deg=stat([abs(math.degrees(math.remainder(a[3] - p[2], math.tau))) for a, p in pairs]),
                              reported_cm=stat(rep[r]))
        say.append(f"AMCL {r}: 자리 {out['amcl'][r]['pos_cm']} cm, 방향 {out['amcl'][r]['yaw_deg']} 도")

    # ---- 관제 멈춤: tick(0.1 s마다)이 벌어진 때 · 로봇이 관제 신호를 잃은 때 ----
    ticks = [r["t"] for r in records if r.get("in") == "tick"]
    stall = sorted(((round(b - a, 2), round(a, 1)) for a, b in zip(ticks, ticks[1:], strict=False) if b - a > 0.5), reverse=True)
    lost = [(round(r["t"], 1), r["args"][0]) for r in records if r.get("in") == "on_move_result" and "HEARTBEAT_LOST" in str(r["args"][3])]
    out["stall"] = dict(over_half_s=stall, heartbeat_lost=lost)
    say.append(f"관제 멈춤 0.5 s 넘게 {len(stall)}번 (길이 s, 시각) {stall}, 그 때문에 관제 신호를 잃고 선 로봇 {lost}")

    # ---- 시간 ----
    out["laps"] = [(round(t, 1), c, d[:150]) for t, who, c, d, _ in events if who == CLEANER and c in ("CLEAN_LAP_START", "CLEAN_LAP_DONE", "CLEAN_LAPS_END")]
    out["bad"] = [(round(t, 1), who, c, d[:150]) for t, who, c, d, lv in events if c in wi_bad or lv == "ERROR"]
    out["cleaner_codes"] = dict(clean)
    say += [f"청소 바퀴 {x}" for x in out["laps"]] + [f"볼 것 {x}" for x in out["bad"]]
    (folder / "items.json").write_text(json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")
    print("\n".join(f"- {s}" for s in say))


wi_bad = ("CLEAN_STUCK", "ROBOT_ISOLATED", "COMM_LOST", "GOAL_FAILED", "ROBOT_FAULT", "CLEAN_DETOUR_FAILED")

if __name__ == "__main__":
    main()
