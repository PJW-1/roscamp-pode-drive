"""drive_check: 상자 표시(/sim/obstacle_markers)에서 놓인 상자 중심을 읽는 부분."""
import math

import pytest

pytest.importorskip("rclpy")
visualization_msgs = pytest.importorskip("visualization_msgs.msg")
pytest.importorskip("fleet_interfaces")
from fleet_gz_sim import drive_check  # noqa: E402
from fleet_gz_sim.obstacles import marker_specs  # noqa: E402

Marker, MarkerArray = visualization_msgs.Marker, visualization_msgs.MarkerArray


def _array(specs) -> MarkerArray:
    """obstacle_node._publish_markers와 같은 방식으로 만든다."""
    out = MarkerArray()
    for spec in specs:
        marker = Marker()
        if spec["action"] == "deleteall":
            marker.action = Marker.DELETEALL
        else:
            marker.ns, marker.id = spec["ns"], spec["id"]
            marker.type = Marker.CUBE if spec["type"] == "cube" else Marker.TEXT_VIEW_FACING
            marker.pose.position.x, marker.pose.position.y = spec["x"], spec["y"]
            if "scale" in spec:
                marker.scale.x, marker.scale.y, marker.scale.z = spec["scale"]
            marker.pose.orientation.z = math.sin(spec.get("yaw", 0.0) / 2)
            marker.pose.orientation.w = math.cos(spec.get("yaw", 0.0) / 2)
        out.markers.append(marker)
    return out


class _Occ:
    def __init__(self, number, x, y, yaw=0.0):
        self.number, self.name = number, f"obstacle_{number}"
        self.obstacle = type("O", (), {"x": x, "y": y, "yaw": yaw})()


def test_box_centres_reads_the_placed_cubes_and_skips_the_labels():
    msg = _array(marker_specs([_Occ(1, 0.952, 0.595), _Occ(3, 0.3, 0.4)], (0.08, 0.08, 0.25)))
    assert drive_check.box_centres(msg) == {"obstacle_1": pytest.approx((0.952, 0.595)),
                                            "obstacle_3": pytest.approx((0.3, 0.4))}


def test_box_centres_is_empty_when_nothing_is_placed():
    assert drive_check.box_centres(_array(marker_specs([], (0.08, 0.08, 0.25)))) == {}


def test_the_body_footprint_comes_from_the_local_costmap_of_pode_nav_config():
    """FollowPath 충돌 검사와 같은 몸 다각형(base_footprint 틀).
    없으면 None(중심 - 0.056으로 잰다)."""
    polygon = drive_check.load_footprint()
    if polygon is None:
        pytest.skip("pode_nav_config is not installed")
    assert len(polygon) == 14
    assert max(abs(y) for _, y in polygon) == pytest.approx(0.056)
    assert min(x for x, _ in polygon) == pytest.approx(-0.076)
    assert drive_check.load_footprint("/nowhere/nav2_params.yaml") is None


class _FakeNode:
    """run_step이 쓰는 것만: 결과는 바로 성공, 실제 위치 기록은 없음."""
    def __init__(self):
        import threading
        self.lock = threading.Lock()
        self.truth, self.states, self.plans, self.box_min, self.amcl = [], [], [], {}, []
        self.footprint = None

    def send(self, step):
        return {"done": True, "success": True, "handle": None}

    def last_truth(self):
        return None


def test_amcl_error_key_is_always_written_null_when_not_measurable():
    from fleet_core.fleet_map import load_fleet_map
    from fleet_gz_sim import stage2_plan as sp
    site = load_fleet_map("v7")
    step = sp.build(site, "corridor")[0]
    out = drive_check.run_step(_FakeNode(), site, step, timeout=1.0)
    assert out["result"] == "success"
    assert "amcl_max_error_m" in out and out["amcl_max_error_m"] is None


def test_without_arguments_the_check_drives_the_real_arena_v7():
    args = drive_check.parse_args(["--contract", "c.yaml"])
    assert (args.layout, args.plan) == ("v7", "corridor")
    args = drive_check.parse_args(["--contract", "c.yaml", "--layout", "d2"])
    assert (args.layout, args.plan) == ("d2", "stage2")
    args = drive_check.parse_args(["--contract", "c.yaml", "--plan", "cross"])
    assert (args.layout, args.plan) == ("d2", "cross")


# ---- --raw: 발자국 막힘 판정 칸 A(footprint_judge)가 쓰는 자세 · 상태 · 상자 기록 ----
def test_box_specs_read_the_centre_yaw_and_size_of_each_placed_cube():
    msg = _array(marker_specs([_Occ(1, 1.715, 0.746, math.pi / 2)], (0.08, 0.08, 0.25)))
    [(name, spec)] = drive_check.box_specs(msg).items()
    assert name == "obstacle_1"
    assert spec == pytest.approx([1.715, 0.746, math.pi / 2, 0.08, 0.08])


class _RawNode(_FakeNode):
    """보내는 동안 자세 · 상태 · 상자 기록이 쌓이는 가짜."""
    def __init__(self):
        super().__init__()
        self.state = type("S", (), {"state": "IDLE"})()
        self.state_log, self.box_log = [], []
        self.boxes, self.box_specs = {}, {"obstacle_1": [1.7, 0.7, 0.0, 0.08, 0.08]}
        self.truth.append((1.0, 0.0, 0.0, 0.0))  # 보내기 전 자세는 이 다리에 들지 않는다

    def send(self, step):
        with self.lock:
            self.truth += [(2.0, 0.49, 0.625, 1.9), (3.0, 0.6, 0.6, 1.0)]
            self.state_log.append((2.5, "RECOVERING"))
            self.box_log.append((2.8, {}))
        return {"done": True, "success": False, "reason": "NAV_ABORTED", "handle": None}

    def last_truth(self):
        return self.truth[-1]


def test_run_step_with_raw_keeps_poses_states_boxes_and_the_path_of_the_leg():
    from fleet_core.fleet_map import load_fleet_map
    from fleet_gz_sim import stage2_plan as sp
    site = load_fleet_map("d2")
    step = sp.build(site, "side_box")[0]
    node = _RawNode()
    out = drive_check.run_step(node, site, step, timeout=1.0, raw=True)
    raw = out["raw"]
    assert raw["truth"] == [[2.0, 0.49, 0.625, 1.9], [3.0, 0.6, 0.6, 1.0]]
    # 다리 시작 때 걸려 있던 상태와 놓여 있던 상자부터 적는다(시각은 그때 마지막 자세 시각)
    assert raw["states"] == [[1.0, "IDLE"], [2.5, "RECOVERING"]]
    assert raw["boxes"] == [[1.0, {"obstacle_1": [1.7, 0.7, 0.0, 0.08, 0.08]}], [2.8, {}]]
    assert raw["end_t"] == 3.0
    assert raw["path"] == [[round(x, 4), round(y, 4)] for x, y, *_ in step.poses]
    assert len(raw["path"]) >= 2
    assert "raw" not in drive_check.run_step(_FakeNode(), site, step, timeout=1.0)


def test_box_changes_carry_the_marker_stamp_not_the_receive_time():
    msg = _array(marker_specs([_Occ(1, 1.715, 0.746)], (0.08, 0.08, 0.25)))
    for m in msg.markers:
        m.header.stamp.sec, m.header.stamp.nanosec = 60, 500_000_000
    assert drive_check.marker_stamp(msg) == pytest.approx(60.5)
    assert drive_check.marker_stamp(MarkerArray()) is None
    empty = _array(marker_specs([], (0.08, 0.08, 0.25)))  # 지우기 표시뿐이고 시각 0
    assert drive_check.marker_stamp(empty) is None


def test_state_changes_carry_the_state_stamp_or_fall_back_to_the_last_pose_time():
    from fleet_interfaces.msg import RobotState
    msg = RobotState(state="BLOCKED")
    msg.stamp.sec, msg.stamp.nanosec = 12, 250_000_000
    assert drive_check.state_stamp(msg, 11.0) == pytest.approx(12.25)
    assert drive_check.state_stamp(RobotState(state="BLOCKED"), 11.0) == 11.0


def test_raw_is_off_unless_asked():
    assert drive_check.parse_args(["--contract", "c.yaml"]).raw is False
    assert drive_check.parse_args(["--contract", "c.yaml", "--raw"]).raw is True
