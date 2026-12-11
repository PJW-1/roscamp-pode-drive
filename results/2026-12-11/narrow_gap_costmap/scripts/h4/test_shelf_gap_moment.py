"""shelf_gap_moment.py 순수 함수 시험(ROS 없이, fleet_core는 저장소 pc/fleet_core). python3 -m pytest -q test_shelf_gap_moment.py"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import shelf_gap_moment as sgm  # noqa: E402

gz = sgm.gz
SOUTH_WEST = (0.704, 0.364, 1.014, 0.404)  # 남쪽 서쪽 진열대


def test_closest_pair_matches_poly_gap_and_finds_the_south_face():
    pose = (0.85, 0.364 - 0.056 - 0.01, 0.0)  # 동쪽을 보고 남쪽 면 1 cm 아래(몸 반폭 0.056)
    gap, body_pt, shelf_pt = sgm.closest_pair(gz.body(*pose), SOUTH_WEST)
    assert math.isclose(gap, gz.poly_gap(gz.body(*pose), gz.rect(SOUTH_WEST)), abs_tol=1e-12)
    assert math.isclose(gap, 0.01, abs_tol=1e-9)
    assert math.isclose(math.dist(body_pt, shelf_pt), gap, abs_tol=1e-12)
    assert sgm.face_of(shelf_pt, SOUTH_WEST) == "남쪽 면"
    local = sgm.to_body(body_pt, pose)  # 왼쪽 옆 변(y 0.056) 위의 한 점. 변이 평행이라 끝점이 잡힌다
    assert math.isclose(local[1], 0.056, abs_tol=1e-9) and sgm.body_part(local).endswith("왼쪽")


def test_face_of_names_a_corner():
    assert sgm.face_of((1.014, 0.364), SOUTH_WEST) == "남동 모서리"
    assert sgm.face_of((0.704, 0.39), SOUTH_WEST) == "서쪽 면"


def test_to_body_puts_a_point_behind_a_west_facing_robot_at_negative_x():
    local = sgm.to_body((1.1, 0.3), (1.0, 0.3, math.pi))
    assert math.isclose(local[0], -0.1, abs_tol=1e-12) and math.isclose(local[1], 0.0, abs_tol=1e-12)
    assert sgm.body_part(local) == "뒤"


def test_polyline_rect_gap_parallel_and_crossing():
    assert math.isclose(sgm.polyline_rect_gap([(0.8, 0.278), (1.0, 0.278)], SOUTH_WEST), 0.086, abs_tol=1e-9)
    assert sgm.polyline_rect_gap([(0.8, 0.3), (0.8, 0.5)], SOUTH_WEST) == 0.0
    assert sgm.polyline_rect_gap([], SOUTH_WEST) is None


def test_point_polyline_distance():
    assert math.isclose(sgm.point_polyline((1.0, 0.30), [(0.9, 0.278), (1.1, 0.278)]), 0.022, abs_tol=1e-9)
    assert sgm.point_polyline((0, 0), []) is None


def test_grid_value_inside_and_outside():
    grid = {"res": 0.01, "ox": 0.0, "oy": 0.0, "w": 3, "h": 2, "data": [0, 1, 2, 3, 4, 5]}
    assert sgm.grid_value(grid, 0.015, 0.015) == 4
    assert sgm.grid_value(grid, 0.05, 0.0) is None


def test_clock_map_follows_the_nearest_earlier_pair():
    pairs = [(100.0, 0.0), (101.0, 0.99)]
    assert sgm.clock_map(pairs, 99.0) is None
    assert math.isclose(sgm.clock_map(pairs, 100.5), 0.5)
    assert math.isclose(sgm.clock_map(pairs, 101.2), 1.19)


def track(points, dt=0.02):
    return [(i * dt, x, y, yaw) for i, (x, y, yaw) in enumerate(points)]


def test_shelf_samples_minimum_equals_analyze_gz_gaps():
    n = 200
    tr = {"pode1": track([(0.3, 0.5, 0.0)] * n),
          "pode2": track([(1.6, 0.2, 0.0)] * n),
          # pode3가 남쪽 서쪽 진열대 남쪽 면을 따라 서쪽으로 가며 조금씩 다가간다
          "pode3": track([(1.0 - 0.001 * i, 0.30 + 0.0001 * i, math.pi) for i in range(n)])}
    samples = list(sgm.shelf_samples(tr, gz.SITE.shelves))
    t, robot, k, gap, _ = sgm.min_sample(samples)
    want = gz.gaps(tr)["shelf"]
    assert (round(gap, 4), round(t, 2), robot) == (want["gap_m"], want["t"], want["who"])
    assert robot == "pode3" and gz.SITE.shelves[k] == SOUTH_WEST


def test_clock_robot_is_pode1_unless_it_has_no_truth():
    assert sgm.clock_robot({"pode1": [1], "pode2": [1, 2], "pode3": []}) == "pode1"
    assert sgm.clock_robot({"pode1": [], "pode2": [1], "pode3": [1, 2]}) == "pode3"


def test_under_span_links_samples_below_the_limit():
    s = [(t, "pode3", 1, g, None) for t, g in [(1.0, 0.03), (1.1, 0.01), (1.2, 0.005), (1.3, 0.015), (3.0, 0.01)]]
    assert sgm.under_span(s, "pode3", 1, 1.2) == (1.1, 1.3)
    assert sgm.under_span(s, "pode3", 1, 1.0) is None


def test_truth_motion_sees_rotation_in_place():
    seq = [(i * 0.05, 1.0, 0.3, 0.5 * i * 0.05) for i in range(21)]
    m = sgm.truth_motion(seq, 0.5)
    assert abs(m["v_mps"]) < 1e-9 and math.isclose(m["w_rps"], 0.5, abs_tol=1e-6)
    assert sgm.motion_kind(m) == "제자리 회전"


REC = [
    {"recorded": True, "cleaners": ["pode3"]},
    {"t": 1.0, "out": "MoveCmd", "robot": "pode3", "goal_id": 7, "target_id": "clean_tuck", "x": 1.0, "y": 0.278,
     "yaw": 3.14, "path": [[1.13, 0.30, 0.0], [1.05, 0.278, 3.14], [1.0, 0.278, 3.14]]},
    {"t": 1.0, "out": "EventOut", "robot": "pode3", "code": "CLEAN_YIELD", "detail": "tucks in", "level": "INFO"},
    {"t": 1.5, "in": "on_robot_state", "args": ["pode3", 1.05, 0.30, 3.0, "MOVING", -1.0, "pode3"]},
    {"t": 2.0, "in": "on_move_result", "args": ["pode3", 7, True, "", 0]},
    {"t": 2.0, "out": "MoveOrderCmd", "robot": "pode1", "goal_id": 9, "order_id": "pode1-9",
     "base": [{"seq_id": 1, "mode": "follow_path", "end_node": "O_OUT", "path": [[0, 0, 0], [1, 0, 0]],
               "controller_id": "FollowPath"},
              {"seq_id": 2, "mode": "nav_goal", "end_node": "Q2", "path": [], "controller_id": ""}]},
    {"t": 2.5, "in": "on_move_feedback", "args": ["pode1", 9, 1, False, "", 0.3]},
]


def test_activity_before_and_after_the_result():
    act = sgm.activity_at(REC, "pode3", 1.6)
    role, text, group, path = sgm.cmd_summary(act, {"pode3"}, "pode3")
    assert (role, group, len(path)) == ("청소", "청소:clean_tuck", 3)
    assert "FollowPath" in text and act["state"]["state"] == "MOVING"
    assert act["clean_events"] == [(1.0, "CLEAN_YIELD", "tucks in")]
    _, text, group, _ = sgm.cmd_summary(sgm.activity_at(REC, "pode3", 2.1), {"pode3"}, "pode3")
    assert group == "청소:clean_tuck:after" and "성공" in text


def test_activity_follows_the_order_segment_from_feedback():
    _, text, group, _ = sgm.cmd_summary(sgm.activity_at(REC, "pode1", 2.2), {"pode3"}, "pode1")
    assert group == "운반:follow_path" and "O_OUT" in text
    _, text, group, path = sgm.cmd_summary(sgm.activity_at(REC, "pode1", 2.6), {"pode3"}, "pode1")
    assert group == "운반:nav_goal" and "Q2" in text and path == []


def test_group_min_keeps_the_smallest_gap_per_face_and_activity():
    pose_a = (0.85, 0.364 - 0.056 - 0.02, 0.0)
    pose_b = (0.85, 0.364 - 0.056 - 0.01, 0.0)
    k = gz.SITE.shelves.index(SOUTH_WEST)
    samples = [(1.2, "pode3", k, 0.02, pose_a), (1.4, "pode3", k, 0.01, pose_b), (2.2, "pode3", k, 0.005, pose_b)]
    g = sgm.group_min(samples, REC, {"pode3"})
    assert g["남쪽 서쪽 진열대 남쪽 면 | 청소:clean_tuck"] == {"gap_m": 0.01, "t": 1.4, "robot": "pode3"}
    assert g["남쪽 서쪽 진열대 남쪽 면 | 청소:clean_tuck:after"]["gap_m"] == 0.005


def test_group_table_adds_other_activities_at_the_same_place_and_role():
    moment = {"shelf_name": "남쪽 서쪽 진열대", "face": "남동 모서리", "group": "청소:clean_tuck", "role": "청소"}
    rows = [{"run": "new", "moment": moment,
             "groups": {"남쪽 서쪽 진열대 남동 모서리 | 청소:clean_tuck": {"gap_m": 0.0024, "t": 232.6, "robot": "pode3"}}},
            {"run": "old", "moment": None,
             "groups": {"남쪽 서쪽 진열대 남동 모서리 | 청소:clean_line": {"gap_m": 0.02, "t": 50.0, "robot": "pode3"},
                        "진열대 A(북쪽 긴) 북쪽 면 | 운반:follow_path": {"gap_m": 0.03, "t": 9.0, "robot": "pode1"}}}]
    text = sgm.group_table(rows)
    assert "청소:clean_tuck | 0.0024 (232.6 s, pode3) | - |" in text
    assert "청소:clean_line | - | 0.02 (50.0 s, pode3) |" in text
    assert "운반:follow_path" not in text
