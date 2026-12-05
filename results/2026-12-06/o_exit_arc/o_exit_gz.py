"""Gazebo 판에서 출고 도크 O를 나설 때마다 몸과 벽 사이, 제자리에서 돈 각, 나서는 데 걸린 시간을 낸다(읽기만 한다).

쓰는 법(WSL, ROS 환경): python3 o_exit_gz.py <판 폴더> [...]
- 판 폴더에는 fleet_record.jsonl이 있어야 한다. bag/ 폴더(mcap)에 /<로봇>/sim/truth(Odometry)가 있으면 그 자세로 재고,
  없거나 rosbag2_py가 없으면 관제가 받은 보고 자세(on_robot_state)로 잰다. 어느 쪽인지 줄마다 적는다.
- 나섬 한 번: 관제가 O_OUT으로 가는 follow_path(MoveCmd target_id O_OUT, 또는 MoveOrderCmd 조각 end_node O_OUT)를
  그 로봇에게 처음 보낸 시각부터, 자세가 O_OUT 0.05 m 안에 들거나 30 s가 지날 때까지.
  같은 나섬 안에서 다시 보낸 명령은 새 나섬으로 세지 않는다(로봇이 O에서 0.25 m 넘게 나갔다가 다시 0.15 m 안으로 돌아온 뒤에
  보낸 것만 새로 센다). 그 나섬 구간에 truth가 없으면 그 나섬만 보고 자세로 잰다.
- 몸: nav2_params local footprint. 벽: 지도 bounds 북쪽 0.98, 서쪽 0.0(Gazebo 벽 안쪽 면과 같다).
- 제자리 회전: 이웃한 자세 사이 이동이 2 mm 미만인데 방향이 바뀐 몫의 합(도).
출력: 나섬마다 한 줄, 끝에 요약 JSON 한 줄(판 폴더별).
"""
import json
import math
import sys
from pathlib import Path

FP = [(0.040, 0.021), (0.036, 0.031), (0.029, 0.056), (-0.029, 0.056), (-0.049, 0.049), (-0.071, 0.042),
      (-0.076, 0.037), (-0.076, -0.037), (-0.071, -0.042), (-0.049, -0.049), (-0.029, -0.056),
      (0.029, -0.056), (0.036, -0.031), (0.040, -0.021)]
NORTH, WEST = 0.98, 0.0
O, O_OUT = (0.285, 0.882), (0.18, 0.62)
REACH_M, LIMIT_S, BACK_AT_O_M, LEFT_O_M, STILL_M = 0.05, 30.0, 0.15, 0.25, 0.002


def gaps(x, y, th):
    c, s = math.cos(th), math.sin(th)
    pts = [(x + fx * c - fy * s, y + fx * s + fy * c) for fx, fy in FP]
    return NORTH - max(p[1] for p in pts), min(p[0] for p in pts) - WEST


def exit_starts(rows):
    """(시각, 로봇) 나섬 시작. rows는 fleet_record.jsonl 줄."""
    starts, open_, left = [], {}, set()
    for r in rows:
        if r.get("in") == "on_robot_state":
            name, x, y = r["args"][0], r["args"][1], r["args"][2]
            gap = math.dist((x, y), O)
            if gap > LEFT_O_M and name in open_:  # O_OUT(O에서 0.28 m) 쪽으로 다 나갔다
                left.add(name)
            elif gap <= BACK_AT_O_M and name in left:  # 나갔다가 돌아왔다: 다음 명령은 새 나섬이다
                open_.pop(name, None)
                left.discard(name)
            continue
        kind, name = r.get("out"), r.get("robot")
        to_out = (kind == "MoveCmd" and r.get("target_id") == "O_OUT") or (
            kind == "MoveOrderCmd" and any(seg.get("end_node") == "O_OUT"
                                           for seg in (*r.get("base", ()), *r.get("horizon", ()))))
        if to_out and name not in open_:
            open_[name] = r["t"]
            starts.append((r["t"], name))
    return starts


def reported_poses(rows, name):
    return [(r["t"], r["args"][1], r["args"][2], r["args"][3]) for r in rows
            if r.get("in") == "on_robot_state" and r["args"][0] == name]


def truth_poses(bag_dir, names):
    try:
        import rosbag2_py
        from rclpy.serialization import deserialize_message
        from rosidl_runtime_py.utilities import get_message
    except ImportError:
        return {}
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag_dir), storage_id="mcap"),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    topics = {f"/{n}/sim/truth": n for n in names}
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    reader.set_filter(rosbag2_py.StorageFilter(topics=[t for t in topics if t in types]))
    out = {n: [] for n in names}
    while reader.has_next():
        topic, data, _ = reader.read_next()
        msg = deserialize_message(data, get_message(types[topic]))
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        t = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        out[topics[topic]].append((t, p.x, p.y, yaw))
    return {n: v for n, v in out.items() if v}


def measure(poses, t0):
    seq = [p for p in poses if t0 <= p[0] <= t0 + LIMIT_S]
    if not seq:
        return None
    north = west = math.inf
    spun, done_t = 0.0, None
    for a, b in zip(seq, seq[1:] + [None]):
        n, w = gaps(*a[1:])
        north, west = min(north, n), min(west, w)
        if math.dist(a[1:3], O_OUT) <= REACH_M:
            done_t = a[0]
            break
        if b is not None and math.dist(a[1:3], b[1:3]) < STILL_M:
            spun += abs(math.remainder(b[3] - a[3], math.tau))
    return {"north_cm": round(100 * north, 2), "west_cm": round(100 * west, 2),
            "spin_deg": round(math.degrees(spun), 1),
            "exit_s": None if done_t is None else round(done_t - t0, 2)}


def one_run(folder):
    folder = Path(folder)
    rows = [json.loads(line) for line in open(folder / "fleet_record.jsonl", encoding="utf-8") if line.strip()]
    head, rows = rows[0], [r for r in rows[1:] if isinstance(r, dict) and "t" in r]
    arc = bool(head.get("params", {}).get("o_exit_arc", False))
    starts = exit_starts(rows)
    names = sorted({n for _, n in starts})
    truth = truth_poses(folder / "bag", names) if (folder / "bag").is_dir() else {}
    found = []
    for t0, name in starts:
        source, m = "truth", measure(truth.get(name, []), t0)
        if m is None:  # 이 나섬 구간에 truth가 없으면 보고 자세로 잰다
            source, m = "reported", measure(reported_poses(rows, name), t0)
        if m is None:
            continue
        found.append({"robot": name, "t": round(t0, 1), "source": source, **m})
        print(f"{folder.name} o_exit_arc={arc} {name} t={t0:.1f} [{source}] 북쪽 {m['north_cm']} cm, "
              f"서쪽 {m['west_cm']} cm, 제자리 {m['spin_deg']}도, 나섬 {m['exit_s']} s")
    done = [f for f in found if f["exit_s"] is not None]
    summary = {"run": folder.name, "o_exit_arc": arc, "exits": len(found), "reached": len(done),
               "min_north_cm": min((f["north_cm"] for f in found), default=None),
               "min_west_cm": min((f["west_cm"] for f in found), default=None),
               "max_spin_deg": max((f["spin_deg"] for f in found), default=None),
               "mean_exit_s": round(sum(f["exit_s"] for f in done) / len(done), 2) if done else None,
               "contacts": sum(1 for f in found if f["north_cm"] <= 0.0 or f["west_cm"] <= 0.0)}
    print(json.dumps(summary, ensure_ascii=False))
    return summary


if __name__ == "__main__":
    for arg in sys.argv[1:]:
        one_run(arg)
