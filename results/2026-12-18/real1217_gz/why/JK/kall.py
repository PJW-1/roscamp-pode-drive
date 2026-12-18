#!/usr/bin/env python3
"""kall.py <판>...: 운반 로봇의 W_F 다리(follow_path)마다 끝 회전을 센다.
다리 = W_F로 가는 MoveOrderCmd를 보낸 때부터 'SEGMENT_DONE ... to W_F'까지. 끝 단계 = 참 자리가 W_F 0.08 m 안에 든 뒤.
끝 단계의 시간, 참 누적 회전, cmd w 부호가 바뀐 횟수(|w|>0.05), 끝 단계 동안 AMCL로 잰 목표 거리의 최소 · 최대,
참 거리의 최소 · 최대, 그리고 방향이 끝 방향 ±10도 안에 든 뒤 되돌아 돈 횟수를 적는다."""
import json, math, sys
from bisect import bisect_right
from pathlib import Path
import rosbag2_py as rb
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
wrap = lambda a: math.atan2(math.sin(a), math.cos(a))
yawq = lambda q: 2 * math.atan2(q.z, q.w)
for run in sys.argv[1:]:
    folder = Path.home() / "gz_runs/real1217_1218" / run
    rec = [json.loads(l) for l in open(folder / "fleet_record.jsonl") if l.strip()]
    legs = []
    for r in rec:
        if r.get("out") == "MoveOrderCmd":
            for b in r["base"]:
                if b["end_node"] == "W_F":
                    legs.append([r["robot"], r["t"], None, b["x"], b["y"], b["yaw"]])
        if r.get("out") == "EventOut" and r["code"] == "SEGMENT_DONE" and "to W_F" in r["detail"]:
            for L in legs:
                if L[0] == r["robot"] and L[2] is None and L[1] <= r["t"]: L[2] = r["t"]
    # 같은 로봇의 겹친 다리(주문 바꾸기)는 마지막 보낸 것을 쓴다
    uniq = {}
    for L in legs:
        if L[2] is not None: uniq[(L[0], L[2])] = L
    legs = sorted(uniq.values(), key=lambda L: L[2])
    reader = rb.SequentialCompressionReader()
    reader.open(rb.StorageOptions(uri=str(folder / "bag"), storage_id="mcap"), rb.ConverterOptions("", ""))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
    want = [f"/{r}/{x}" for r in ("pode1", "pode2") for x in ("sim/truth", "amcl_pose", "cmd_vel")]
    reader.set_filter(rb.StorageFilter(topics=want))
    tr = {"pode1": [], "pode2": []}; am = {"pode1": [], "pode2": []}; cm = {"pode1": [], "pode2": []}; clock = []
    while reader.has_next():
        topic, raw, ns = reader.read_next(); r = topic.split("/")[1]
        m = deserialize_message(raw, types[topic])
        if topic.endswith("truth"):
            s = m.header.stamp; t = s.sec + s.nanosec * 1e-9
            tr[r].append((t, m.pose.pose.position.x, m.pose.pose.position.y, yawq(m.pose.pose.orientation)))
            if r == "pode1": clock.append((ns, t))
        elif topic.endswith("amcl_pose"):
            s = m.header.stamp; am[r].append((s.sec + s.nanosec * 1e-9, m.pose.pose.position.x, m.pose.pose.position.y, yawq(m.pose.pose.orientation)))
        else:
            cm[r].append((ns, m.linear.x, m.angular.z))
    keys = [c[0] for c in clock]
    for r in cm: cm[r] = [(clock[max(0, bisect_right(keys, ns) - 1)][1], v, w) for ns, v, w in cm[r]]
    print(f"== {run}")
    for robot, ts, te, gx, gy, gyaw in legs:
        seg = [x for x in tr[robot] if ts <= x[0] <= te]
        near = next((x[0] for x in seg if math.hypot(x[1] - gx, x[2] - gy) < 0.08), None)
        if near is None: print(f"  {robot} {ts:.1f}-{te:.1f}: never within 8 cm"); continue
        fin = [x for x in seg if x[0] >= near]
        turn = sum(abs(wrap(q[3] - p[3])) for p, q in zip(fin, fin[1:]))
        flips, sgn = [], None
        for t, v, w in cm[robot]:
            if near <= t <= te and abs(w) > 0.05:
                s = w > 0
                if sgn is not None and s != sgn: flips.append(round(t, 1))
                sgn = s
        aw = [x for x in am[robot] if near <= x[0] <= te]
        da = [math.hypot(x[1] - gx, x[2] - gy) for x in aw]
        dt = [math.hypot(x[1] - gx, x[2] - gy) for x in fin]
        # 끝 방향 ±10도 안에 들었다가 다시 30도 넘게 벗어난 횟수
        back, inside = 0, False
        for x in fin:
            e = abs(math.degrees(wrap(x[3] - gyaw)))
            if e < 10: inside = True
            elif inside and e > 30: back += 1; inside = False
        print(f"  {robot} leg {ts:.1f}-{te:.1f}, final phase {near:.1f}-{te:.1f} ({te - near:.1f} s): turn {math.degrees(turn):.0f} deg, "
              f"w flips {len(flips)} {flips}, back-turns after reaching heading {back}, "
              f"d_amcl {min(da) if da else float('nan'):.4f}-{max(da) if da else float('nan'):.4f}, d_truth {min(dt):.4f}-{max(dt):.4f}")
