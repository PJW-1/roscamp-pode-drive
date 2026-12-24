#!/usr/bin/env python3
"""주문 판의 사람 모형: 남쪽 진열대 틈을 쉬지 않고 오가는 반지름 0.04 m · 높이 0.25 m 원기둥, 0.06 m/s.
로봇을 피하지 않고 충돌 모양이 없다(보이기만 해 로봇을 밀지 않는다, 라이다는 본다). 움직임은 Gazebo 시계(use_sim_time)를 따른다.
지금 자리를 /sim/person_markers(MarkerArray 원기둥, map 틀)로도 0.05 s마다 낸다(검출 대역 tools/vision_stand_in이 받는다).
  person.py <판 폴더> [제한 초]   세계가 뜰 때까지 기다려 모형을 놓고, 끝날 때까지(SIGINT) 움직이며 <판 폴더>/person.csv에
                                  sim 시각 · 벽시계 · x · y · ok(Gazebo가 자세를 받았는지)를 0.05 s마다 적는다
  person.py --check               길이 경기장 안이고 진열대 · 판 자리 1 ~ 5의 상자와 겹치지 않는지, 가까운 구역 지점을 찍는다
길과 위상은 tools/nav_bench(gz_demo.yaml person_n)과 같다: 북쪽 끝(통로 안)에서 출발해 남쪽 끝(아래 통로 위 가장자리)까지."""
import math
import re
import sys
import time
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(ROOT / "tools" / "nav_bench"))
import movers as mv  # noqa: E402

PERSON = mv.Mover("person_gap", "cylinder", (0.04, 0.25), ((1.139, 0.684), (1.139, 0.31)), 0.06)
GZ_PY = ("/opt/ros/jazzy/opt/gz_transport_vendor/lib/python",
         "/opt/ros/jazzy/opt/gz_msgs_vendor/lib/python")


def model_sdf() -> str:
    """충돌 모양을 뺀 모델(이 저장소의 movers.py는 늘 충돌 모양을 넣는다)."""
    return re.sub(r"<collision .*?</collision>", "", mv.sdf(PERSON))


def check() -> int:
    import metrics as mt
    sys.path.insert(0, str(HERE))
    import layout
    statics = mt.arena_rects()
    length, bad = mv.path_length(PERSON.path), 0
    poses = [mv.pose_at(PERSON, length * k / 200) for k in range(201)]
    shapes = [mv.mover_shape(PERSON, p) for p in poses]
    wall = min(mv.poly_dist(s, r) for s in shapes for r in statics)
    print(f"사람 길 {PERSON.path}, 길이 {length:.3f} m, 왕복 {2 * length / PERSON.speed:.1f} s,"
          f" 벽 · 진열대까지 최소 {wall * 100:.1f} cm")
    bad += wall <= 0.0
    for run in range(1, 6):
        lay = layout.pick(run)
        lx, ly = lay["size_m"][:2]
        near = min((min(mv.poly_dist(s, mv.rect(x - lx / 2, y - ly / 2, x + lx / 2, y + ly / 2)) for s in shapes), n)
                   for n, (x, y) in lay["boxes"].items())
        print(f"  자리 {run}: 상자까지 최소 {near[0] * 100:.1f} cm({near[1]})")
        bad += near[0] <= 0.0
    fleet = yaml.safe_load((ROOT / "pc/fleet_core/fleet_core/data/fleet_map_v7.yaml").read_text(encoding="utf-8"))
    nodes = sorted((min(math.dist((v["x"], v["y"]), p[:2]) for p in poses), n) for n, v in fleet["nodes"].items())
    print("  가까운 구역 지점(사람 중심 길까지): " + ", ".join(f"{n} {d * 100:.1f} cm" for d, n in nodes[:4]))
    return bad


def run(folder: Path, limit_s: float):
    sys.path[:0] = [p for p in GZ_PY if p not in sys.path]
    import rclpy
    from fleet_gz_sim.launch_parts import WORLD
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.entity_factory_pb2 import EntityFactory
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.transport13 import Node as GzNode
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from visualization_msgs.msg import Marker, MarkerArray

    rclpy.init()
    node = Node("sim_person", parameter_overrides=[Parameter("use_sim_time", value=True)])
    pub = node.create_publisher(MarkerArray, "/sim/person_markers", QoSProfile(
        depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    gz = GzNode()
    start = mv.pose_at(PERSON, 0.0)
    req = EntityFactory()
    req.sdf = model_sdf()
    req.pose.position.x, req.pose.position.y = start[0], start[1]
    end = time.monotonic() + limit_s
    while True:
        ok, rep = gz.request(f"/world/{WORLD}/create", req, EntityFactory, Boolean, 5000)
        if ok and rep.data:
            break
        if time.monotonic() > end:
            sys.exit("could not spawn the person")
        time.sleep(1.0)
    print(f"spawned {PERSON.name} at {start[:2]} t {time.time():.3f}", flush=True)
    log = open(folder / "person.csv", "w", encoding="utf-8", newline="\n")
    log.write("sim_t,wall_t,x,y,ok\n")
    travelled, last, sent, misses = 0.0, None, None, 0

    def now():
        return node.get_clock().now().nanoseconds * 1e-9

    def show(x, y):
        m = Marker(ns="person", id=0, type=Marker.CYLINDER, action=Marker.ADD)
        m.header.frame_id, m.header.stamp = "map", node.get_clock().now().to_msg()
        r, height = PERSON.size
        m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, height / 2
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = 2 * r
        m.scale.z = height
        m.color.r, m.color.g, m.color.a = 0.9, 0.4, 1.0
        pub.publish(MarkerArray(markers=[m]))

    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            t = now()
            if t <= 0.0:
                continue
            if last is not None and t > last:
                travelled = mv.step(PERSON, travelled, t - last, None, None)
            last = t if last is None or t > last else last
            if sent is None or t >= sent + 0.05:
                x, y, yaw = mv.pose_at(PERSON, travelled)
                msg = Pose_V()
                p = msg.pose.add()
                p.name = f"bench_{PERSON.name}"
                p.position.x, p.position.y = x, y
                p.orientation.z, p.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
                ok, rep = gz.request(f"/world/{WORLD}/set_pose_vector", msg, Pose_V, Boolean, 500)
                if ok and rep.data:  # Gazebo가 옮긴 자리만 낸다
                    show(x, y)
                else:
                    misses += 1
                log.write(f"{t:.3f},{time.time():.3f},{x:.4f},{y:.4f},{int(bool(ok and rep.data))}\n")
                sent = t
    except KeyboardInterrupt:
        pass
    finally:
        log.close()
        print(f"person stopped, {misses} pose requests failed", flush=True)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    if sys.argv[1] == "--check":
        sys.exit(1 if check() else 0)
    run(Path(sys.argv[1]), float(sys.argv[2]) if len(sys.argv) > 2 else 120.0)
