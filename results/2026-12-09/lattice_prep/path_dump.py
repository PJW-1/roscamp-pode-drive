"""진단(기준 밖): 다리마다 경로 점을 낸다. bench.launch.py가 떠 있을 때 python3 path_dump.py 'E-2->E-3' ..."""
import math, sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "tools" / "real_pode"))
import yaml, rclpy, plan_time as pt
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose
from rclpy.action import ActionClient
legs = {x["leg"]: x for x in pt.legs(yaml.safe_load(pt.V7_MAP.read_text()))}
rclpy.init(); node = rclpy.create_node("path_dump")
c = ActionClient(node, ComputePathToPose, "/pode1/compute_path_to_pose"); c.wait_for_server(timeout_sec=20)
for name in sys.argv[1:]:
    leg = legs[name]; g = ComputePathToPose.Goal()
    g.start = pt._pose(PoseStamped, leg["sx"], leg["sy"], leg["syaw"]); g.goal = pt._pose(PoseStamped, leg["gx"], leg["gy"], leg["gyaw"])
    g.planner_id, g.use_start = "GridBased", True
    f = c.send_goal_async(g); rclpy.spin_until_future_complete(node, f); h = f.result()
    r = h.get_result_async(); rclpy.spin_until_future_complete(node, r); res = r.result().result
    pts = [(p.pose.position.x, p.pose.position.y, 2*math.atan2(p.pose.orientation.z, p.pose.orientation.w)) for p in res.path.poses]
    L = pt.path_length([(x, y) for x, y, _ in pts])
    xs=[p[0] for p in pts]; ys=[p[1] for p in pts]
    print(f"{name} code={res.error_code} n={len(pts)} len={L:.3f} x[{min(xs):.2f},{max(xs):.2f}] y[{min(ys):.2f},{max(ys):.2f}]")
    step = max(1, len(pts)//12)
    print("  ", " ".join(f"({x:.2f},{y:.2f},{math.degrees(t):.0f})" for x, y, t in pts[::step]))
node.destroy_node(); rclpy.shutdown()
