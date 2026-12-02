"""H4 Gazebo 판 분석: python3 analyze_h4.py <판 폴더 루트>   (ROS를 source하고 PYTHONPATH=pc/fleet_core)

기준 문서(docs/cleaner_h4_real_path_criteria_2026-12-02.md) 2절의 항목을 판마다 낸다. 접촉 · 틈 · O_IN은
앞 보고서의 analyze_gz.py 함수를 그대로 쓴다. root/summary_h4.json과 root/table_h4.md를 쓴다.
"""
import json
import math
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "cleaner_v7_stuck" / "gz"))
import analyze_gz as gz  # noqa: E402
sys.path.insert(0, str(Path(__file__).resolve().parent))
import o_in_wait as o_in  # noqa: E402

AFTER_S, WITHIN_S, GAP_WINDOW_S = 190.0, 25.0, 35.0
AISLE = (0.90, 1.35, 0.50, math.inf)  # pode1이 들어오는 가운데 통로 상자 (x0, x1, y0, y1)
MOUTH = (1.00, 1.30, 0.30, 0.65)  # 청소 로봇: 남쪽 진열대 사이 틈과 그 앞 통로
SPOT = re.compile(r"to \((-?[\d.]+), (-?[\d.]+)\)")


def inside(p, box):
    return box[0] <= p[0] <= box[1] and box[2] <= p[1] <= box[3]


def area(x, y):
    if x < 0.65:
        return "west"
    if 0.3875 < y < 0.735:
        return "middle"
    if x < 1.62 and y < 0.3475:
        return "south"
    return "east"


def encounter(rec):
    """기준 문서의 '만남이 생긴 판': (Q2 주문 시각, pode1이 상자에 든 시각, 그때 pode1 · 청소 로봇 자리) 또는 None."""
    sent, pos = None, {}
    for r in rec:
        t = r.get("t", 0)
        if t < AFTER_S:
            continue
        if (sent is None and r.get("out") == "EventOut" and r["code"] == "ORDER_SENT"
                and r.get("robot") == "pode1" and "base to Q2" in r["detail"]):
            sent = t
        elif r.get("in") == "on_robot_state":
            a = r["args"]
            pos[a[0]] = (a[1], a[2])
            if sent is not None and a[0] == "pode1":
                if t - sent > WITHIN_S:
                    return {"order_t": round(sent, 1), "met": False}
                if inside(pos["pode1"], AISLE):
                    c = pos.get("pode3")
                    return {"order_t": round(sent, 1), "t": round(t, 1),
                            "pode1": tuple(round(v, 3) for v in pos["pode1"]),
                            "cleaner": c and tuple(round(v, 3) for v in c),
                            "met": c is not None and inside(c, MOUTH)}
    return {"order_t": sent and round(sent, 1), "met": False}


def pair_gap(tr, a, b, t0, t1):
    """t0~t1의 a-b 발자국 최소 틈(m, 반올림 전)과 변이 엇갈린 표본 수 · 처음 엇갈린 시각."""
    seq, j, best, touch, first = tr[b], 0, (math.inf, None), 0, None
    for t, x, y, yaw in tr[a]:
        if not t0 <= t <= t1 or not seq:
            continue
        while j + 1 < len(seq) and seq[j + 1][0] <= t:
            j += 1
        if math.dist((x, y), seq[j][1:3]) > 0.40:
            continue
        g = gz.poly_gap(gz.body(x, y, yaw), gz.body(*seq[j][1:]))
        if g < best[0]:
            best = (g, t)
        if g <= 0.0:
            touch += 1
            first = t if first is None else first
    return {"gap_m": None if best[0] == math.inf else round(best[0], 4), "gap_t": best[1] and round(best[1], 1),
            "touch_n": touch, "touch_t0": first and round(first, 2)}


def plan_messages(bag):
    """bag의 move_plan 메시지: 로봇마다 (경로 메시지 수, 지움 메시지 수, 점 수 최대, 바이트 합 · 최대)와 plan_kept 수."""
    import rosbag2_py
    from fleet_interfaces.msg import MovePlan
    from rclpy.serialization import deserialize_message
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id="mcap"),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    names = [f"/{n}/{k}" for n in gz.ROBOTS for k in ("move_plan", "plan_kept")]
    reader.set_filter(rosbag2_py.StorageFilter(topics=names))
    out = {}
    while reader.has_next():
        topic, data, _ = reader.read_next()
        robot, kind = topic.strip("/").split("/")
        o = out.setdefault(robot, {"plans": 0, "clears": 0, "points_max": 0, "bytes_sum": 0,
                                   "bytes_max": 0, "plan_kept": 0, "plan_kept_bytes_sum": 0})
        if kind == "plan_kept":
            o["plan_kept"] += 1
            o["plan_kept_bytes_sum"] += len(data)
            continue
        m = deserialize_message(data, MovePlan)
        o["plans" if m.points else "clears"] += 1
        o["points_max"] = max(o["points_max"], len(m.points))
        o["bytes_sum"] += len(data)
        o["bytes_max"] = max(o["bytes_max"], len(data))
    return out


def analyze(run):
    row = gz.analyze(run)
    rec = gz.record(run / "fleet_record.jsonl")
    ev = [r for r in rec if r.get("out") == "EventOut"]
    enc = encounter(rec)
    row["encounter"] = enc
    tr = gz.truth(run / "bag") if (run / "bag").exists() else None
    if tr and enc.get("order_t") is not None:
        row["q2_window_gap"] = pair_gap(tr, "pode1", "pode3", enc["order_t"], enc["order_t"] + GAP_WINDOW_S)
    if tr:
        row["whole_run_touch"] = {f"{a}-{b}": pair_gap(tr, a, b, 0.0, math.inf)
                                  for a, b in (("pode1", "pode3"), ("pode2", "pode3"), ("pode1", "pode2"))}
    yields = [r for r in ev if r["code"] == "CLEAN_YIELD"]
    spots = [(r["t"], *map(float, m.groups())) for r in yields if (m := SPOT.search(r["detail"]))]
    by = {}
    for _, x, y in spots:
        by[area(x, y)] = by.get(area(x, y), 0) + 1
    row["clean_yield"] = {"all": len(yields), "goes": len(spots), "goes_by_area": by,
                          "stops": sum("stops for" in r["detail"] for r in yields),
                          "backs": sum("backs up" in r["detail"] for r in yields)}
    # 바꾼 O_IN 항목, 집으로 간 까닭, 경로가 바뀌어 비키기를 다시 정한 횟수
    timed = [r for r in rec if "t" in r]
    cleaners = set(rec[0].get("cleaners") or ["pode3"])
    wait, parts = o_in.cleaner_wait_s(timed, cleaners)
    row["o_in_wait"] = {"cleaner_s": wait, "parts": parts,
                        "transport_s": o_in.transport_wait_s(timed, cleaners)}
    homes = [r["detail"] for r in ev if r["code"] == "CLEAN_HOME"]
    row["clean_home_why"] = {"no_place": sum("cannot yield" in d for d in homes),
                             "still_meets": sum("still meets it" in d for d in homes),
                             "other": sum("cannot yield" not in d and "still meets it" not in d
                                          for d in homes)}
    row["way_changed"] = {"gave_up": sum(r["detail"].startswith("gives up the way") for r in yields),
                          "again": sum(r["detail"].endswith("its way changed") for r in yields)}
    if enc.get("order_t") is not None:
        row["yield_after_q2"] = [(round(t, 1), x, y) for t, x, y in spots
                                 if enc["order_t"] <= t <= enc["order_t"] + GAP_WINDOW_S]
    inputs = [r for r in rec if r.get("in") == "on_move_plan"]
    row["move_plan_inputs"] = {"plans": sum(bool(r["args"][3]) for r in inputs),
                               "clears": sum(not r["args"][3] for r in inputs),
                               "rejected": sum(r["code"] == "INPUT_REJECTED" and "move plan" in r["detail"]
                                               for r in ev)}
    try:
        row["move_plan_bag"] = plan_messages(run / "bag")
    except Exception as error:  # 메시지 형이 없는 빌드(앞 브랜치 판)에서는 건너뛴다
        row["move_plan_bag"] = f"unreadable: {type(error).__name__}"
    return row


def cell(row):
    enc, win = row["encounter"], row.get("q2_window_gap") or {}
    gaps = row["truth_gaps"] or {}
    wall = min((gaps[k]["gap_m"] for k in ("wall", "shelf") if k in gaps and gaps[k]["gap_m"] is not None),
               default=None)
    bag = row["move_plan_bag"] if isinstance(row["move_plan_bag"], dict) else {}
    plans = sum(v["plans"] for v in bag.values())
    size = max((v["bytes_max"] for v in bag.values()), default=0)
    return (f"| {row['run']} | {row['record_last_t']} | {row['orders_shipped']} | {len(row['clean_stuck'])} "
            f"| {'예' if enc['met'] else '아니오'} ({enc.get('order_t')}) | {win.get('gap_m')} | {win.get('touch_n')} "
            f"| {row['o_in_wait']['cleaner_s']} · {row['o_in_wait']['transport_s']} "
            f"| {len(row['o_in_stops_over_10s'])} | {wall} | {row['clean_yield']['all']} "
            f"({row['clean_yield']['goes_by_area']}) "
            f"| {row['clean_home_why']['no_place']} · {row['clean_home_why']['still_meets']} "
            f"· {row['clean_home_why']['other']} "
            f"| {row['way_changed']['gave_up']} · {row['way_changed']['again']} | {plans} · {size} B |")


def main(root):
    runs = [run for run in root.iterdir() if run.is_dir() and (run / "fleet_record.jsonl").exists()]
    rows = [analyze(run) for run in sorted(runs, key=lambda p: int(p.name.split("_")[0]))]
    (root / "summary_h4.json").write_text(json.dumps(rows, ensure_ascii=False, indent=1), encoding="utf-8")
    head = ("| 판 | 기록 끝 s | 출고 | STUCK | 만남 (Q2 주문 s) | Q2 뒤 35 s pode1-청소 최소 틈 m | 그 구간 엇갈린 표본 "
            "| 청소 로봇이 O_IN 앞에 선 초 · 운반이 O_IN을 기다린 초 (245 s까지) | O_IN 10 s(앞 정의) "
            "| 벽 · 진열대 최소 틈 m | CLEAN_YIELD (가는 자리 영역별) | 집으로: 자리 없음 · 시계 · 기타 "
            "| 경로 바뀜: 다리 거둠 · 다시 비킴 | 경로 메시지 수 · 최대 크기 |\n"
            "|---|---|---|---|---|---|---|---|---|---|---|---|---|---|")
    table = "\n".join([head, *(cell(r) for r in rows)])
    (root / "table_h4.md").write_text(table + "\n", encoding="utf-8")
    print(table)


if __name__ == "__main__":
    main(Path(sys.argv[1]))
