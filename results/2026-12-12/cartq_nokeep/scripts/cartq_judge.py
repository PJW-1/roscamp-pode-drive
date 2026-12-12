#!/usr/bin/env python3
"""cartq 옛 길 확인 판정(README 1절, 사용자 12-12 20:10 지시). 읽기만.

    cartq_judge.py <판 폴더> [...] [--json <파일>] [--want N]
        판마다 (1) ~ (4)와 기록만 하는 값을 JSON 한 줄로 찍고, 끝에 종합을 찍는다. 끝 코드 0 합격, 4 불합격, 3 판정 못 함.
        종합: 불합격 판이 하나라도 있으면 불합격, 합격 판이 N개(기본 3)면 합격, 그 밖은 판정 못 함.

(1) kept_0      launch.log에서 [pode3.plan_keep] 줄 가운데 "kept the route"가 0줄
(2) gap_over_0  /pode3/sim/truth 표본마다 몸 발자국(fleet_core.coverage.FOOTPRINT) 둘레와 시뮬 진열대(site.sim_shelves) · 바깥 벽 최소 틈 > 0
                (창 2 cleaner_judge.contact() 그대로, 이 폴더의 사본 = 6e19ba134). 동쪽 진열대(x 1.264 ~ 1.574, y 0.364 ~ 0.404)만 따로도 적는다
(3) loop_0      pode3 CLEAN_SENT 설명의 첫 쉼표 앞(다리 이름, 예 "back to E-1")마다 보낸 수 - 1이 10을 넘는 다리가 없음
(4) home        pode3 CLEAN_LAPS_END(설명이 "1 laps done"으로 시작)가 있음. cartq 장면은 주문이 없어 "주문이 다 끝나 닫힌 판"은 나오지 않는다
                (판 끝은 CLEAN_LAPS_END 뒤 3 s 또는 시뮬 900 s, end_watch.py). 기록만: 마지막 참 자세와 P-1 (0.12, 0.10) 거리, 마지막 보고 상태
기록만: 보고 자세(/pode3/state, AMCL) 방향 - 참 방향 최대(시뮬 10 s 뒤), 7번 줄 Nav2 재시도(CLEAN_LINE_RETRY "line 7:" 사건) 뒤
        끝점이 7번 줄 시작 (1.663, 0.537) 0.05 m 안인 첫 /pode3/plan의 시작점과 그 plan 시각 참 자세 거리 · plan 길이, 판 시간
판정 못 함: 참 자세 표본 < 10, fleet_record.jsonl 또는 launch.log 없음.
"""
from __future__ import annotations

import json
import math
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import cleaner_judge as cj  # noqa: E402

NS = "pode3"
EAST = (1.264, 0.364, 1.574, 0.404)
LINE7 = (1.663, 0.537)
P1 = (0.12, 0.10)
LOOP_MAX = 10


def yaw_q(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def records(run: Path):
    rows = []
    for line in open(run / "fleet_record.jsonl", encoding="utf-8"):
        try:
            d = json.loads(line)
        except ValueError:
            continue
        code = d.get("code")
        if code and str(code).startswith("CLEAN_") and d.get("robot", NS) == NS:
            rows.append((float(d.get("t", 0.0)), code, str(d.get("detail") or d.get("msg") or "")))
    return rows


def bag_series(bag: Path):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    want = [f"/{NS}/state", f"/{NS}/plan"]
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id="mcap"), rosbag2_py.ConverterOptions("cdr", "cdr"))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    have = [t for t in want if t in types]
    out = {t: [] for t in want}
    if not have:
        return out
    r.set_filter(rosbag2_py.StorageFilter(topics=have))
    cls = {t: get_message(types[t]) for t in have}
    while r.has_next():
        topic, data, _ = r.read_next()
        out[topic].append(deserialize_message(data, cls[topic]))
    return out


def at(ts, rows, t):
    import bisect
    k = min(max(bisect.bisect_left(ts, t), 0), len(rows) - 1)
    return rows[k]


def judge(run: Path) -> dict:
    res = {"run": str(run)}
    if not (run / "fleet_record.jsonl").is_file() or not (run / "launch.log").is_file():
        res["verdict"] = "판정 못 함"; res["why"] = "fleet_record.jsonl 또는 launch.log 없음"
        return res
    # (1) 길 유지 노드
    plk = [l for l in open(run / "launch.log", encoding="utf-8", errors="replace") if f"[{NS}.plan_keep]" in l]
    kept = [l.strip()[-120:] for l in plk if "kept the route" in l]
    res["c1_kept_0"] = len(kept) == 0
    res["pode3_plan_keep_lines"] = len(plk)
    res["kept_count"] = len(kept)
    res["kept_lines"] = kept[:5]
    # (2) 진열대 · 벽 틈(참 자세)
    truth = [(r[1], r[2], r[3], r[4]) for r in cj.truth_from_bag(run / "bag")]
    if len(truth) < cj.MIN_TRUTH:
        res["verdict"] = "판정 못 함"; res["why"] = f"참 자세 표본 {len(truth)}개"
        return res
    geom = cj.default_geom()
    c = cj.contact(truth, geom)
    east = dict(geom, shelves=[list(EAST)])
    ce = cj.contact(truth, east)
    res["east_shelf_in_geom"] = any(all(abs(a - b) < 1e-6 for a, b in zip(r, EAST)) for r in geom["shelves"])
    res["min_gap_shelf_m"] = c["min_gap_shelf_m"]; res["shelf_at"] = c["shelf_at"]
    res["min_gap_wall_m"] = c["min_gap_outer_wall_m"]; res["wall_at"] = c["wall_at"]
    res["min_gap_east_shelf_m"] = ce["min_gap_shelf_m"]; res["east_at"] = ce["shelf_at"]
    res["c2_gap_over_0"] = (c["min_gap_shelf_m"] is not None and c["min_gap_shelf_m"] > 0
                            and c["min_gap_outer_wall_m"] is not None and c["min_gap_outer_wall_m"] > 0)
    # (3) 같은 다리 다시 보냄
    ev = records(run)
    sent = {}
    for t, code, msg in ev:
        if code == "CLEAN_SENT":
            leg = msg.split(",")[0].strip()
            sent[leg] = sent.get(leg, 0) + 1
    worst = max(sent.items(), key=lambda kv: kv[1]) if sent else ("", 0)
    res["most_sent_leg"] = [worst[0], worst[1]]
    res["resent_over_10"] = {k: v - 1 for k, v in sent.items() if v - 1 > LOOP_MAX}
    res["c3_loop_0"] = not res["resent_over_10"]
    # (4) 바퀴 끝
    laps = [(t, m) for t, code, m in ev if code == "CLEAN_LAPS_END" and m.startswith(cj.LAPS_PREFIX)]
    res["laps_end_t"] = laps[0][0] if laps else None
    res["c4_home"] = bool(laps)
    res["last_clean_event"] = list(ev[-1]) if ev else None
    lt = truth[-1]
    res["last_truth"] = [round(v, 3) for v in lt[1:]]
    res["last_truth_from_p1_m"] = round(math.hypot(lt[1] - P1[0], lt[2] - P1[1]), 4)
    res["clean_stuck"] = sum(1 for _, code, _ in ev if code == "CLEAN_STUCK")
    # 기록: 보고 자세 방향 어긋남, 7번 줄 재시도 때 받은 plan
    b = bag_series(run / "bag")
    tt = [r[0] for r in truth]
    errs = []
    for m in b[f"/{NS}/state"]:
        ts = m.stamp.sec + m.stamp.nanosec * 1e-9
        if ts <= 10.0:
            continue
        _, x, y, th = at(tt, truth, ts)
        errs.append((ts, abs(math.degrees(wrap(m.pose.theta - th))), math.hypot(m.pose.x - x, m.pose.y - y)))
    if errs:
        e = max(errs, key=lambda r: r[1])
        res["amcl_yaw_err_max_deg"] = round(e[1], 1); res["amcl_yaw_err_at"] = round(e[0], 1)
        res["amcl_pos_err_max_m"] = round(max(r[2] for r in errs), 3)
    if b[f"/{NS}/state"]:
        res["last_state"] = b[f"/{NS}/state"][-1].state
    res["line_nav_7_sent_t"] = [t for t, code, m in ev if code == "CLEAN_SENT" and m.startswith("line_nav 7")]
    l7 = [t for t, code, m in ev if code == "CLEAN_LINE_RETRY" and m.startswith("line 7:")]
    res["line_7_retry_t"] = l7
    if l7:
        t_r = l7[0]
        for m in b[f"/{NS}/plan"]:
            ts = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            p = [(q.pose.position.x, q.pose.position.y) for q in m.poses]
            if ts < t_r or not p or math.hypot(p[-1][0] - LINE7[0], p[-1][1] - LINE7[1]) > 0.05:
                continue
            _, x, y, _ = at(tt, truth, ts)
            res["retry_plan"] = {"stamp": round(ts, 2), "start": [round(p[0][0], 3), round(p[0][1], 3)],
                                 "robot": [round(x, 3), round(y, 3)], "start_from_robot_m": round(math.hypot(p[0][0] - x, p[0][1] - y), 3),
                                 "length_m": round(sum(math.hypot(p[i + 1][0] - p[i][0], p[i + 1][1] - p[i][1]) for i in range(len(p) - 1)), 3)}
            break
    res["duration_s"] = round(ev[-1][0], 1) if ev else None
    ok = all(res[k] for k in ("c1_kept_0", "c2_gap_over_0", "c3_loop_0", "c4_home"))
    res["verdict"] = "합격" if ok else "불합격"
    return res


def main(argv):
    out = None
    want = 3
    if "--json" in argv:
        k = argv.index("--json"); out = argv[k + 1]; argv = argv[:k] + argv[k + 2:]
    if "--want" in argv:
        k = argv.index("--want"); want = int(argv[k + 1]); argv = argv[:k] + argv[k + 2:]
    rows = [judge(Path(a)) for a in argv]
    for r in rows:
        print(json.dumps(r, ensure_ascii=False))
    if out:
        Path(out).write_text("\n".join(json.dumps(r, ensure_ascii=False) for r in rows) + "\n", encoding="utf-8")
    v = [r["verdict"] for r in rows]
    if "불합격" in v:
        total, rc = "불합격", 4
    elif v.count("합격") >= want:
        total, rc = "합격", 0
    else:
        total, rc = "판정 못 함", 3
    print(f"cartq verdict: {total} ({len(rows)}판: " + ", ".join(v) + ")")
    return rc


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
