#!/usr/bin/env python3
"""bag에서 길 뒤집힘 표에 필요한 토픽만 TB 구간 시간으로 뽑는다(ROS 환경 필요, rosbag2_py).
  /pode1/plan_keep/decision(길 유지 노드의 요청마다 판단, JSON 문자열), /pode1/amcl_pose(AMCL 자세),
  /pode1/plan · /pode1/plan_kept 받은 시각(legs JSON의 plans · kept 시각과 맞는지 보려고),
  /pode1/global_costmap/costmap의 카트 둘레 창(WINDOW) 그림: 줄마다(아래 y부터) 칸 하나에 글자 하나,
  "#" = 100(LETHAL), "9" = 99(INSCRIBED, plan_keep이 막힘으로 보는 가장 낮은 값), "." = 그 밖.
시각은 bag 받은 시각(sim)이다(legs JSON · est_pose.json과 같은 시계).
  python3 bag_extract.py --bag <TB_drop/tb_drop/bag> --legs <TB_drop/legs> --out path_flip_bag.json
"""
from __future__ import annotations

import argparse
import glob
import json
import math
import sys
from pathlib import Path

CTL = "FollowPathMPPI_G_settle_A3_e_f_g_tb"
TOPICS = ["/pode1/plan_keep/decision", "/pode1/amcl_pose", "/pode1/plan", "/pode1/plan_kept",
          "/pode1/global_costmap/costmap"]
WINDOW = (0.70, 1.10, 0.38, 0.76)  # x0, x1, y0, y1 (map m). 카트 (0.90, 0.645)와 그 남쪽 틈
BLOCKED_COST = 99  # pode_plan_keep blocked_cost 기본값
MARGIN_S = 2.0  # 구간 앞뒤로 더 뽑는 시간(구간 시작 직전 결정도 보려고)


def main(argv=None):
    import rosbag2_py
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from nav_msgs.msg import OccupancyGrid
    from nav_msgs.msg import Path as PathMsg
    from rclpy.serialization import deserialize_message
    from std_msgs.msg import String

    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--bag", required=True)
    ap.add_argument("--legs", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args(argv)
    spans = []
    for f in sorted(glob.glob(str(a.legs / f"*_{CTL}_*.json"))):
        r = json.loads(Path(f).read_text(encoding="utf-8"))
        spans.append((r["t_start"] - MARGIN_S, r["t_end"] + MARGIN_S))
    rd = rosbag2_py.SequentialReader()
    rd.open(rosbag2_py.StorageOptions(uri=a.bag, storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
    rd.set_filter(rosbag2_py.StorageFilter(topics=TOPICS))
    out = {"decision": [], "amcl": [], "plan": [], "plan_kept": [], "costmap": []}
    seq = 0
    while rd.has_next():
        topic, data, t_ns = rd.read_next()
        t = t_ns * 1e-9
        seq += 1
        if not any(t0 <= t <= t1 for t0, t1 in spans):
            continue
        if topic.endswith("decision"):
            out["decision"].append([round(t, 4), seq, json.loads(deserialize_message(data, String).data)])
        elif topic.endswith("costmap"):
            g = deserialize_message(data, OccupancyGrid)
            i = g.info
            res, ox, oy = i.resolution, i.origin.position.x, i.origin.position.y
            mx0, my0 = round((WINDOW[0] - ox) / res), round((WINDOW[2] - oy) / res)
            nx, ny = round((WINDOW[1] - WINDOW[0]) / res), round((WINDOW[3] - WINDOW[2]) / res)
            rows = []
            for my in range(my0, my0 + ny):
                row = ""
                for mx in range(mx0, mx0 + nx):
                    c = g.data[my * i.width + mx] if 0 <= mx < i.width and 0 <= my < i.height else -1
                    row += "#" if c >= 100 else "9" if c >= BLOCKED_COST else "."
                rows.append(row)
            out["costmap"].append([round(t, 4), seq, {"res": round(res, 5), "x0": round(ox + mx0 * res, 4),
                                                       "y0": round(oy + my0 * res, 4), "rows": rows}])
        elif topic.endswith("amcl_pose"):
            p = deserialize_message(data, PoseWithCovarianceStamped).pose.pose
            q = p.orientation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            out["amcl"].append([round(t, 4), round(p.position.x, 5), round(p.position.y, 5), round(yaw, 5)])
        else:
            m = deserialize_message(data, PathMsg)
            key = "plan_kept" if topic.endswith("plan_kept") else "plan"
            ends = [[round(ps.pose.position.x, 4), round(ps.pose.position.y, 4)] for ps in m.poses[:1] + m.poses[-1:]]
            out[key].append([round(t, 4), seq, len(m.poses), ends])  # 점 전체는 legs JSON에 있다
    out["source"] = "bag " + ", ".join(TOPICS) + " (받은 시각, seq = bag 안 읽은 순서)"
    a.out.write_text(json.dumps(out), encoding="utf-8")
    print({k: len(v) for k, v in out.items() if isinstance(v, list)}, "->", a.out)
    return 0


if __name__ == "__main__":
    sys.exit(main())
