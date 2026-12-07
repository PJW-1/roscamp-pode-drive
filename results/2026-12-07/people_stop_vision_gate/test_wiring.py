"""비전 게이트 판의 연결 시험(Gazebo 없음): 켬 덮기가 플러그인 값에 닿고, bench 대역 표시가 비전 대역에서
상자 → object, 원기둥 → person으로 나온다. ws_b3 install을 source하고 도메인을 따로 잡은 셸에서 돈다."""
import math
import sys
import time
from pathlib import Path

import pytest
import yaml

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
for sub in ("tools/nav_bench", "sim/fleet_gz_sim", "pc/fleet_core", "pode/pode_nav_config/launch"):
    sys.path.insert(0, str(ROOT / sub))

rclpy = pytest.importorskip("rclpy")


def _people_block(overrides, tmp_path):
    from fleet_gz_sim import launch_parts as lp
    import pode_nav_params as pn
    base = ROOT / "pode/pode_nav_config/params/nav2_params.yaml"
    avoid = ROOT / "pode/pode_avoidance/params/avoidance.yaml"
    out = lp.sim_nav_params(base, tmp_path / "p.yaml", overrides=overrides, avoidance=avoid)
    data = pn.with_people_stop(yaml.safe_load(out.read_text(encoding="utf-8")),
                               names=["FollowPathGoal"], hold=True, diag=True, ahead=True,
                               wait_cap_s=10.0)
    return data["controller_server"]["ros__parameters"]["FollowPathGoal"]["people"]


def test_the_gate_overrides_reach_the_plugin_values_and_off_adds_nothing(tmp_path):
    on = _people_block(yaml.safe_load((HERE / "gate_on_overrides.yaml").read_text()), tmp_path)
    assert on["vision_kind_gate"] is True and on["wait_cap_s"] == 10.0
    off = _people_block(None, tmp_path)
    assert "vision_kind_gate" not in off and off["wait_cap_s"] == 10.0


def test_the_bench_scene_has_the_box_and_person_on_the_same_path():
    import movers as mv
    cfg = mv.load(HERE / "vision_gate_bench.yaml")
    box, person = cfg["movers"]["b_long"], cfg["movers"]["p_long"]
    assert box.shape == "box" and person.shape == "cylinder"
    assert (box.path, box.speed, box.hold_s, box.start_x) == \
        (person.path, person.speed, person.hold_s, person.start_x)
    assert cfg["scenarios"]["b_long"] == ["b_long"]


def test_bench_markers_become_object_and_person_detections():
    import bench_node
    import movers as mv
    from builtin_interfaces.msg import Time
    from nav_msgs.msg import Odometry
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.parameter import Parameter
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from visualization_msgs.msg import MarkerArray
    from vision_msgs.msg import Detection3DArray
    rclpy.init()
    try:
        from pode_avoidance.vision_stand_in import VisionStandIn
        node = VisionStandIn(namespace="/pode1", parameter_overrides=[
            Parameter("rate_hz", value=20.0), Parameter("publish_detections", value=True)])
        other = rclpy.create_node("bench_side")
        ex = SingleThreadedExecutor()
        ex.add_node(node)
        ex.add_node(other)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        pubs = {t: other.create_publisher(MarkerArray, t, latched)
                for t in (mv.BOX_MARKERS, mv.PERSON_MARKERS)}
        truth = other.create_publisher(Odometry, "/pode1/sim/truth", 10)
        got = []
        other.create_subscription(Detection3DArray, "/pode1/vision/detections",
                                  lambda m: got.append(m), 5)
        cfg = mv.load(HERE / "vision_gate_bench.yaml")
        active = [cfg["movers"]["b_long"], cfg["movers"]["p_long"]]
        # 로봇 (0, 0)이 +x를 본다: 상자는 정면 0.4 m, 사람은 왼쪽 앞
        poses = {"b_long": (0.4, 0.0, 0.0), "p_long": (0.5, 0.2, 0.0)}
        for topic, msg in bench_node.marker_arrays(active, poses, Time()).items():
            pubs[topic].publish(msg)
        end = time.monotonic() + 4.0
        sec = 1
        while time.monotonic() < end:
            odom = Odometry()
            odom.header.frame_id = "map"
            odom.header.stamp = Time(sec=sec)
            odom.pose.pose.orientation.w = 1.0
            truth.publish(odom)
            sec += 1
            ex.spin_once(timeout_sec=0.05)
            kinds = {d.results[0].hypothesis.class_id for m in got for d in m.detections}
            if {"object", "person"} <= kinds:
                break
        kinds = {}
        for m in got:
            for d in m.detections:
                kinds[d.results[0].hypothesis.class_id] = (d.bbox.center.position.x,
                                                           d.bbox.center.position.y)
        assert "object" in kinds and "person" in kinds, kinds
        # 상자 가까운 면은 x 0.4 - 0.04, 사람 가까운 면은 (0.5, 0.2)에서 0.04 안쪽
        assert math.isclose(kinds["object"][0], 0.36, abs_tol=0.02)
        assert math.dist(kinds["person"], (0.5, 0.2)) == pytest.approx(0.04, abs=0.02)
        ex.shutdown()
        node.destroy_node()
        other.destroy_node()
    finally:
        rclpy.try_shutdown()
