#!/usr/bin/env python3
"""청소 로봇의 우회(clean_detour_*)를 보낼 때 관제가 가진 정보로 줄 앞이 막힌 걸 알 수 있었는지 본다.
쓰는 법(WSL): python3 detours.py <판 폴더>... -> 판 폴더마다 detours_<판>.json을 이 파일 곁에 쓴다.
관제 기록(fleet_record.jsonl)을 ROS 없이 다시 넣고(tools/replay.py), DETOUR 다리를 보낼 때마다
  - 줄 앞 검사(clean_avoid.py _avoid_ahead, 도착 뒤 _avoid_before_line과 같은 검사)를 복귀점에 선 것으로 쳐 미리 돌린 결과
  - 그 줄이 바퀴 끝 다시 시도(avoid_retry)인지, 기억한 막힘(_kept_hits)이 있는지
  - 보낸 뒤 처음 나온 CLEAN_AVOID_STOP의 치명 칸이 보낼 때의 비용 지도(on_costmap)에 이미 있었는지
를 적는다. 저장소 코드는 고치지 않는다(인스턴스 메서드만 감싼다)."""
import json
import math
import re
import sys
from pathlib import Path

REPO = Path("/mnt/c/Users/pjw/ros2camp/wt/real1217-gz-1218")
sys.path.insert(0, str(REPO / "tools"))
import replay as rp  # noqa: E402
from fleet_core.traffic.zone.cleaning import DETOUR  # noqa: E402

HERE = Path(__file__).resolve().parent
STOP = re.compile(r"line (\d+): lethal ahead at \(([-\d.]+), ([-\d.]+)\)")


def r3(p):
    return [round(float(v), 3) for v in p]


def probe(tr, m, job, leg, t):
    p, k = tr.params, leg.line
    seg, back = job.segs[k], tuple(leg.points[-1])
    lmap = tr._avoid_map(m)
    d = job.detour
    out = dict(t=round(t, 2), k=k, line=tr._avoid_line_no(job, k), here=r3((m.x, m.y)), back=r3(back),
               seg=[r3(seg[0]), r3(seg[1])], retry=k in job.avoid_retry,
               kept=[r3(c) for c in tr._kept_hits(job, seg)], transit=bool(d and d.avoid and d.s0 == 0.0 and d.hit is not None),
               lmap=lmap is not None)
    # (a) 관제 안에 남은 막힘 표시: job.avoid_seen(줄 앞 멈춤마다 _seen_note가 모은 물체 칸)에서
    # 복귀점부터 줄 끝 쪽 look 안 몸 자리에 걸리는 칸
    found = tr._kept_place((back, seg[1]))
    out["seen_cells"] = len(job.avoid_seen.get(found[0], ())) if found else None
    if found:
        a, b = back, seg[1]
        span = math.dist(a, b)
        hit = None
        for n in range(int(min(p.clean_avoid_look_m, span) / 0.01) + 1):
            t_ = n * 0.01 / span if span > 1e-9 else 0.0
            q = (a[0] + (b[0] - a[0]) * t_, a[1] + (b[1] - a[1]) * t_)
            hit = next((c for c, half in job.avoid_seen.get(found[0], ())
                        if math.dist(c, q) <= p.footprint_radius_m + half), None)
            if hit:
                break
        out["seen_hit"] = r3(hit) if hit else None
    if lmap is not None:
        x, y = m.x, m.y
        m.x, m.y = back
        try:
            near = tr._avoid_ahead(m, lmap, [back, seg[1]], p.clean_avoid_look_m)
            far = tr._avoid_ahead(m, lmap, [back, seg[1]])
        finally:
            m.x, m.y = x, y
        out["pre_hit"] = r3(near) if near else None
        out["first_hit"] = r3(far) if far else None
        out["line_left_m"] = round(math.dist(back, seg[1]), 3)
        if far:
            a, b = back, seg[1]
            span = math.dist(a, b) or 1.0
            u = ((b[0] - a[0]) / span, (b[1] - a[1]) / span)
            out["free_before_hit_m"] = round((far[0] - a[0]) * u[0] + (far[1] - a[1]) * u[1], 3)
    return out, lmap


def run(path):
    lines, (head, *rest), _ = rp._read(path)
    now = [0.0]
    core = rp.start_core(head, lambda: now[0])
    core.record_to(lambda line: None)
    tr = core.traffic
    sends = []
    orig = tr._clean_send

    def send(m, job, leg):
        if leg.kind == DETOUR and m.name in tr._cleaners:
            sends.append(probe(tr, m, job, leg, now[0]))
        return orig(m, job, leg)
    tr._clean_send = send
    for entry in rest:
        if "in" not in entry:
            continue
        now[0] = entry["t"]
        getattr(core, entry["in"])(*rp._arguments(entry))
    events = [e for e in rest if e.get("out") == "EventOut" and e.get("robot") in tr._cleaners]
    out = []
    for i, (rec, lmap) in enumerate(sends):
        until = sends[i + 1][0]["t"] if i + 1 < len(sends) else math.inf
        # 이 우회 뒤(다음 우회 전까지, 40 s 안) 처음 나온 같은 줄의 줄 앞 멈춤
        stop = next((e for e in events if rec["t"] < e["t"] <= min(until + 0.3, rec["t"] + 40)
                     and e["code"] == "CLEAN_AVOID_STOP" and (h := STOP.search(e["detail"]))
                     and int(h[1]) == rec["line"]), None)
        if stop:
            h = STOP.search(stop["detail"])
            q = (float(h[2]), float(h[3]))
            rec["stop"] = dict(t=stop["t"], hit=r3(q), detail=stop["detail"][:120])
            rec["stop_cell_in_map_at_send"] = bool(lmap and any(math.dist(c, q) <= 0.011 for c in lmap.near(q, 0.02)))
            rec["stop_cell_object_at_send"] = bool(lmap and any(math.dist(c, q) <= 0.011 and tr._avoid_new(lmap, c)
                                                                for c in lmap.near(q, 0.02)))
        # 같은 판 앞서 같은 줄에서 멈춘 기록(보내기 전)
        rec["earlier_stops"] = [(e["t"], e["detail"][:90]) for e in events if e["t"] < rec["t"] - 0.05
                                and e["code"] == "CLEAN_AVOID_STOP" and (h := STOP.search(e["detail"]))
                                and int(h[1]) == rec["line"]][-3:]
        out.append(rec)
    return out


for name in sys.argv[1:]:
    folder = Path(name)
    res = run(folder / "fleet_record.jsonl")
    (HERE / f"detours_{folder.name}.json").write_text(json.dumps(res, ensure_ascii=False, indent=1), encoding="utf-8")
    print(folder.name, len(res), "detours")
