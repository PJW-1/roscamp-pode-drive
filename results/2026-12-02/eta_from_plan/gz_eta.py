"""Gazebo 판의 남은 거리 예측 오차: fleet_record 재생으로 leg_left를 부르고, bag의 참 자세로 달린 거리를 잰다.

    python3 gz_eta.py --code ROOT --run NAME=RUN_DIR ... --json out.json

ROOT는 pc/fleet_core와 tools/replay.py가 있는 코드 뿌리다(기록을 만든 코드 + leg_left). 재생이 기록과
같은지 먼저 확인하고, 다르면 그 판의 leg_left 표본은 뺀다. 같은 판을 기록만으로 잰 표본(record_legs)도
함께 낸다. ROS python 경로(rosbag2_py)가 있어야 한다.
"""
from __future__ import annotations

import argparse
import importlib.util
import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from eta_err import SEG_DONE, Track  # noqa: E402
from record_legs import finish, legs_from_record  # noqa: E402

ROBOTS = ("pode1", "pode2", "pode3")


def load_replay(root):
    sys.path.insert(0, str(Path(root) / "pc" / "fleet_core"))
    spec = importlib.util.spec_from_file_location("replay", Path(root) / "tools" / "replay.py")
    mod = importlib.util.module_from_spec(spec)
    sys.modules["replay"] = mod
    spec.loader.exec_module(mod)
    return mod


def truth(bag):
    import rosbag2_py
    from nav_msgs.msg import Odometry
    from rclpy.serialization import deserialize_message
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id="mcap"),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    topics = {f"/{n}/sim/truth": n for n in ROBOTS}
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(topics)))
    out = {n: [] for n in ROBOTS}
    while reader.has_next():
        topic, data, _ = reader.read_next()
        m = deserialize_message(data, Odometry)
        st, pos = m.header.stamp, m.pose.pose.position
        out[topics[topic]].append((st.sec + st.nanosec * 1e-9, pos.x, pos.y))
    return {n: Track(v) for n, v in out.items() if v}


def leg_sample(leg, run, t):
    return {"run": run, "robot": leg.robot, "order_id": leg.order_id, "seq": leg.seq,
            "mode": leg.mode, "t": t, "source": leg.source,
            "straight_m": leg.straight_m, "left_m": leg.left_m,
            "path_m": leg.path_m if leg.source == "path" else None,
            "edge_m": leg.path_m if leg.source == "edge" else None,
            "straight_s": leg.straight_s, "left_s": leg.eta_s,
            "speed": leg.straight_m / leg.straight_s if leg.straight_s else 1.0}


def replay_samples(replay, record, run, every=0.5):
    """기록 입력을 재생하며 every 초마다 leg_left를 부른다. 재생이 기록과 다르면 (None, None)."""
    if not replay.replay(record).same:
        return None, None
    _, entries, _ = replay._read(record)
    head, *rest = entries
    now = [0.0]
    core = replay.start_core(head, lambda: now[0])
    samples, last, ends = [], -math.inf, {}
    for e in rest:
        if e.get("out") == "EventOut" and e["code"] == "SEGMENT_DONE":
            m = SEG_DONE.match(e["detail"])
            if m:
                ends.setdefault((m[1], int(m[2])), e["t"])
        if "in" not in e:
            continue
        now[0] = e["t"]
        getattr(core, e["in"])(*replay._arguments(e))
        if e["in"] != "tick" or now[0] - last < every:
            continue
        last = now[0]
        samples += [leg_sample(leg, run, now[0]) for leg in core.traffic.leg_left()]
    return samples, ends


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--code", required=True)
    ap.add_argument("--run", action="append", required=True, metavar="NAME=DIR")
    ap.add_argument("--json", type=Path, required=True)
    args = ap.parse_args()
    replay = load_replay(args.code)
    out = {"code": str(args.code), "runs": {}, "leg_left": [], "record": []}
    for pair in args.run:
        name, d = pair.split("=", 1)
        d = Path(d)
        record = d / "fleet_record.jsonl"
        tracks = truth(d / "bag")
        samples, ends = replay_samples(replay, record, name)
        rec, rec_ends, poses, _ = legs_from_record(record, name)
        recv = {r: Track(v) for r, v in poses.items() if v}
        # 받은 자세와 참 자세의 차이(시각 맞춤 확인)
        gaps = sorted(math.dist((s["x"], s["y"]), tracks[s["robot"]].pose(s["t"]))
                      for s in rec if s["robot"] in tracks)
        info = {"replay_same": samples is not None,
                "received_vs_truth_median_m": gaps[len(gaps) // 2] if gaps else None}
        if samples is not None:
            end_of = {(s["order_id"], s["seq"]): s["end"] for s in rec}
            done = finish(samples, ends, tracks, end_of)
            out["leg_left"] += done
            info["leg_left_samples"] = len(done)
        rec_done = finish(rec, rec_ends, tracks)
        for s in rec_done:
            s["driven_recv_m"] = recv[s["robot"]].driven(s["t"],
                                                         rec_ends[(s["order_id"], s["seq"])])
        out["record"] += rec_done
        info["record_samples"] = len(rec_done)
        out["runs"][name] = info
        print(name, info, flush=True)
    args.json.write_text(json.dumps(out, ensure_ascii=False), encoding="utf-8")


if __name__ == "__main__":
    main()
