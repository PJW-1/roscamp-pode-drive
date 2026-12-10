"""관제 코드 없이 fleet_record.jsonl만으로 조각마다 남은 거리 표본을 뽑는다(실물 기록용).

조각의 끝 점과 꺾은선은 기록된 MoveOrderCmd의 SegmentOut에서, 로봇 자리는 on_robot_state 입력에서,
Nav2가 잰 남은 거리는 on_move_feedback의 distance_remaining에서 읽는다. 조각 끝은 SEGMENT_DONE 사건 시각.
"""
from __future__ import annotations

import json
import math

from eta_err import SEG_DONE

FEEDBACK_STALE_S = 1.0  # 관제 _reported_end의 LEFT_STALE_S와 같은 값


def _project_left(pts, here):
    """꺾은선 위 가장 가까운 점부터 끝까지의 길이."""
    best, gap_best, start, total = 0.0, math.inf, 0.0, 0.0
    spans = []
    for a, b in zip(pts, pts[1:]):
        span = math.dist(a, b)
        spans.append(span)
        if span > 0.0:
            t = ((here[0] - a[0]) * (b[0] - a[0]) + (here[1] - a[1]) * (b[1] - a[1])) / span ** 2
            t = min(max(t, 0.0), 1.0)
            gap = math.dist(here, (a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])))
            if gap < gap_best - 1e-12:
                best, gap_best = start + t * span, gap
        start += span
    total = sum(spans)
    return total - best


def eta_speeds(params):
    nav = params["nav_speed_mps"] * params.get("nav_eta_speed_ratio", 1.0)
    return {"nav_goal": nav, "follow_path": params["follow_speed_mps"],
            "retreat": params.get("retreat_speed_mps", params["follow_speed_mps"])}


def legs_from_record(path, run, every=0.5):
    """(표본 목록, 조각 끝 시각 {(order, seq): t}, 받은 자세 {로봇: [(t, x, y)]}, 파라미터)."""
    lines = [json.loads(x) for x in open(path, encoding="utf-8") if x.strip()]
    head, rest = lines[0], lines[1:]
    speeds = eta_speeds(head["params"])
    spec, based, order_of, goal_of, done, feedback = {}, {}, {}, {}, {}, {}
    poses = {r: [] for r in head["robots"]}
    ends, samples, last_sample = {}, [], {}
    for e in rest:
        t = e["t"]
        if e.get("out") == "MoveOrderCmd":
            r, oid = e["robot"], e["order_id"]
            order_of[r], goal_of[r] = oid, e["goal_id"]
            for part in ("base", "horizon"):
                for s in e[part]:
                    pts = [(p[0], p[1]) for p in s["path"]]
                    spec[(oid, s["seq_id"])] = (s["mode"], (s["x"], s["y"]), pts)
                    if part == "base":
                        based.setdefault(oid, set()).add(s["seq_id"])
        elif e.get("out") == "EventOut" and e["code"] == "SEGMENT_DONE":
            m = SEG_DONE.match(e["detail"])
            if m:
                oid, seq = m[1], int(m[2])
                ends.setdefault((oid, seq), t)
                done[oid] = max(done.get(oid, 0), seq)
        elif e.get("in") == "on_move_feedback":
            a = e["args"]
            feedback[a[0]] = (t, a[1], a[2], bool(a[3]), a[5] if len(a) > 5 else None)
        elif e.get("in") == "on_robot_state":
            r, x, y = e["args"][0], e["args"][1], e["args"][2]
            if r not in poses:
                continue
            poses[r].append((t, x, y))
            oid = order_of.get(r)
            if oid is None or t - last_sample.get(r, -math.inf) < every:
                continue
            seqs = sorted(based.get(oid, ()))
            if not seqs:
                continue
            seq = done[oid] + 1 if oid in done else seqs[0]
            if seq not in based[oid] or (oid, seq) not in spec:
                continue
            last_sample[r] = t
            mode, end, pts = spec[(oid, seq)]
            here = (x, y)
            straight = math.dist(here, end)
            edge = _project_left(pts, here) if mode != "nav_goal" and len(pts) >= 2 else None
            nav2 = None
            fb = feedback.get(r)
            if (mode == "nav_goal" and fb is not None and t - fb[0] <= FEEDBACK_STALE_S
                    and fb[1] == goal_of[r] and fb[2] + 1 == seq and not fb[3]
                    and isinstance(fb[4], (int, float)) and 0.0 <= fb[4] < math.inf):
                nav2 = float(fb[4])
            samples.append({"run": run, "robot": r, "order_id": oid, "seq": seq, "mode": mode,
                            "t": t, "x": x, "y": y, "end": end,
                            "straight_m": straight, "edge_m": edge,
                            "nav2_m": nav2, "speed": speeds.get(mode, speeds["follow_path"])})
    return samples, ends, poses, head["params"]


def finish(samples, ends, tracks, end_of=None):
    """조각이 끝난 표본에 달린 거리와 남은 시간을 붙인다. tracks: {로봇: Track}.

    조각 끝 점(표본의 end 또는 end_of)을 알면, 조각이 끝난 순간 그 점까지 남은 거리(end_gap_m)와
    달린 거리 + 그 거리(driven_end_m)도 붙인다.
    """
    out = []
    for s in samples:
        key = (s["order_id"], s["seq"])
        t1 = ends.get(key)
        tr = tracks.get(s["robot"])
        if t1 is None or t1 < s["t"] or tr is None or not tr.covers(s["t"], t1):
            continue
        s = dict(s, driven_m=tr.driven(s["t"], t1), left_t=t1 - s["t"])
        end = s.get("end") or (end_of or {}).get(key)
        if end is not None:
            s["end"] = list(end)
            s["end_gap_m"] = math.dist(tr.pose(t1), end)
            s["driven_end_m"] = s["driven_m"] + s["end_gap_m"]
        for key in ("straight", "edge", "nav2", "path", "plan", "left"):
            if s.get(f"{key}_m") is not None and f"{key}_s" not in s:
                s[f"{key}_s"] = s[f"{key}_m"] / s["speed"]
        out.append(s)
    return out
