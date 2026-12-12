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


def test_no_pode1_truth_gives_no_samples_like_analyze_gz():
    # 원본 gaps()는 pode1이 시계라 pode1 참 자세가 없으면 아무것도 재지 않는다(None). 도구도 그래야 한다
    n = 50
    tr = {"pode1": [], "pode2": track([(1.6, 0.2, 0.0)] * n),
          "pode3": track([(0.85, 0.364 - 0.056 - 0.01, 0.0)] * n)}
    assert gz.gaps(tr)["shelf"]["gap_m"] is None
    assert sgm.min_sample(sgm.shelf_samples(tr, gz.SITE.shelves)) is None


def test_under_span_links_samples_below_the_limit():
    s = [(t, "pode3", 1, g, None) for t, g in [(1.0, 0.03), (1.1, 0.01), (1.2, 0.005), (1.3, 0.015), (3.0, 0.01)]]
    assert sgm.under_span(s, "pode3", 1, 1.2) == (1.1, 1.3)
    assert sgm.under_span(s, "pode3", 1, 1.0) is None


def test_under_span_breaks_at_a_sample_above_the_limit():
    s = [(t, "pode3", 1, g, None) for t, g in [(1.0, 0.01), (1.1, 0.03), (1.2, 0.01), (1.3, 0.012)]]
    assert sgm.under_span(s, "pode3", 1, 1.2) == (1.2, 1.3)
    assert sgm.under_span(s, "pode3", 1, 1.0) == (1.0, 1.0)


def test_closest_pair_returns_a_crossing_point_when_edges_cross():
    # 몸이 남쪽 서쪽 진열대 남쪽 면(y 0.364)을 1 cm 넘어 들어감: 틈 0, 두 점은 같은 교점, 면은 남쪽
    pose = (0.85, 0.364 - 0.056 + 0.01, 0.0)
    gap, body_pt, shelf_pt = sgm.closest_pair(gz.body(*pose), SOUTH_WEST)
    assert gap == 0.0
    assert math.dist(body_pt, shelf_pt) < 1e-9
    assert math.isclose(shelf_pt[1], 0.364, abs_tol=1e-9)
    assert sgm.face_of(shelf_pt, SOUTH_WEST) == "남쪽 면"


def test_sim_time_interpolates_between_truth_pairs_and_refuses_outside():
    pairs = [(100.0, 0.0), (100.4, 0.2), (110.0, 0.3)]  # 시뮬이 벽시계의 절반 빠르기, 뒤에 9.6 s 빈 곳
    assert math.isclose(sgm.clock_map(pairs, 100.2), 0.1)
    assert sgm.clock_map(pairs, 99.0) is None
    assert sgm.clock_map(pairs, 111.0) is None  # 마지막 짝 뒤로 늘이지 않는다
    assert sgm.clock_map(pairs, 105.0) is None  # 짝 사이가 너무 벌면 모른다


def test_odom_point_uses_the_robot_relative_position():
    # 참 자세 (1, 0.3, 0), odom에서 로봇은 (2, 1, pi/2): 로봇 앞 0.1 m 점은 odom (2, 1.1)
    p = sgm.odom_point((1.1, 0.3), (1.0, 0.3, 0.0), (2.0, 1.0, math.pi / 2))
    assert math.isclose(p[0], 2.0, abs_tol=1e-9) and math.isclose(p[1], 1.1, abs_tol=1e-9)


def test_costmap_cells_use_the_grid_frame():
    grid = {"res": 0.1, "ox": 0.0, "oy": 0.0, "w": 30, "h": 30, "data": list(range(900)), "frame": "odom"}
    want = sgm.grid_value(grid, 2.0, 1.1)
    got = sgm.costmap_cells(grid, (1.1, 0.3), (1.0, 0.3, 0.0), (2.0, 1.0, math.pi / 2), (1.0, 0.3, 0.0))
    assert got["at_shelf_point"] == want and got["frame"] == "odom"
    assert sgm.costmap_cells(grid, (1.1, 0.3), (1.0, 0.3, 0.0), None)["at_shelf_point"] is None
    grid_map = {**grid, "frame": "map"}
    assert sgm.costmap_cells(grid_map, (1.1, 0.3), (1.0, 0.3, 0.0), None)["at_shelf_point"] == sgm.grid_value(
        grid_map, 1.1, 0.3)


def test_costmap_cells_use_the_truth_pose_at_the_tf_time():
    # tf 시각에 참 자세 (1.0, 0.3, 0), odom (2, 1, pi/2). t에는 약 0.024 m 더 갔다(0.12 m/s x 0.2 s).
    # 진열대 점 (1.105, 0.295)은 tf 시각의 참 자세로 옮겨야 odom (2.005, 1.105)다. t의 참 자세를 쓰면 (2.0005, 1.0805).
    # 로봇 중심도 t의 참 자세를 같은 짝으로 옮긴 (2.0045, 1.0245)여야 한다(tf 시각의 odom 자리 (2, 1)가 아니다)
    grid = {"res": 0.01, "ox": 1.9, "oy": 0.9, "w": 30, "h": 30, "data": list(range(900)), "frame": "odom"}
    truth_t, odom, truth_tf = (1.0245, 0.2955, 0.0), (2.0, 1.0, math.pi / 2), (1.0, 0.3, 0.0)
    got = sgm.costmap_cells(grid, (1.105, 0.295), truth_t, odom, truth_tf)
    assert got["at_shelf_point"] == sgm.grid_value(grid, 2.005, 1.105)
    assert got["at_robot_centre"] == sgm.grid_value(grid, 2.0045, 1.0245)
    none = sgm.costmap_cells(grid, (1.105, 0.295), truth_t, odom, None)
    assert none["at_shelf_point"] is None and none["why"]


def test_pose_at_interpolates_truth_and_refuses_gaps():
    seq = [(1.0, 0.0, 0.0, 3.0), (1.1, 0.012, 0.0, -3.0), (3.0, 1.0, 1.0, 0.0)]
    p = sgm.pose_at(seq, 1.05)
    assert math.isclose(p[0], 0.006) and math.isclose(abs(p[2]), math.pi, abs_tol=0.15)  # yaw는 ±pi를 넘어 잇는다
    assert sgm.pose_at(seq, 0.5) is None and sgm.pose_at(seq, 2.0) is None and sgm.pose_at(seq, 3.5) is None


def test_run_labels_add_parent_folders_until_unique():
    paths = [Path("/r/ngc1211/h4/1_on"), Path("/r/ngc1211_h4re/h4/1_on"), Path("/r/ngc1211_h4re/h4/3_on"),
             Path("/r/x/h4check/2_on")]
    assert sgm.run_labels(paths) == ["ngc1211/h4/1_on", "ngc1211_h4re/h4/1_on", "3_on", "2_on"]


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


UPDATED = REC + [
    # 갱신은 덧붙일 구간만 싣는다(move_orders.py _send_update). 로봇은 아직 구간 2(nav_goal)를 달린다
    {"t": 3.0, "out": "MoveOrderCmd", "robot": "pode1", "goal_id": 10, "order_id": "pode1-9", "update_id": 1,
     "stitch_node": "Q2", "base": [{"seq_id": 3, "mode": "follow_path", "end_node": "Q1",
                                    "path": [[1.66, 0.15, 0], [1.85, 0.26, 0]], "controller_id": "FollowPath"}]},
    {"t": 3.1, "in": "on_move_feedback", "args": ["pode1", 10, 1, False, "", 0.2]},
    {"t": 3.1, "in": "on_move_result", "args": ["pode1", 9, False, "SUPERSEDED", 0]},
    {"t": 4.0, "in": "on_move_feedback", "args": ["pode1", 10, 2, False, "", 0.1]},
]


def test_order_update_keeps_the_segment_being_driven():
    _, text, group, path = sgm.cmd_summary(sgm.activity_at(UPDATED, "pode1", 3.2), {"pode3"}, "pode1")
    assert group == "운반:nav_goal" and "Q2" in text and path == []
    _, text, group, path = sgm.cmd_summary(sgm.activity_at(UPDATED, "pode1", 4.1), {"pode3"}, "pode1")
    assert group == "운반:follow_path" and "Q1" in text and len(path) == 2


REJECTED = REC + [
    # 로봇이 갱신을 거절하면 이전 goal(9)은 계속 돌고 그 피드백이 온다(order_answers.py _update_failed → _restore)
    {"t": 3.0, "out": "MoveOrderCmd", "robot": "pode1", "goal_id": 10, "order_id": "pode1-9", "update_id": 1,
     "stitch_node": "Q2", "base": [{"seq_id": 3, "mode": "follow_path", "end_node": "Q1",
                                    "path": [[1.66, 0.15, 0], [1.85, 0.26, 0]], "controller_id": "FollowPath"}]},
    {"t": 3.1, "in": "on_move_result", "args": ["pode1", 10, False, "ORDER_UPDATE_REJECTED: bad stitch", 1]},
    {"t": 4.0, "in": "on_move_feedback", "args": ["pode1", 9, 2, False, "", 0.1]},
]


def test_rejected_order_update_restores_the_previous_goal():
    act = sgm.activity_at(REJECTED, "pode1", 3.5)
    assert act["cmd"]["goal_id"] == 9 and act["cmd"]["result"] is None
    assert [s["seq_id"] for s in act["cmd"]["base"]] == [1, 2] and "update_id" not in act["cmd"]
    assert sgm.activity_at(REJECTED, "pode1", 4.1)["done_seq"] == 2  # 이전 goal의 피드백을 버리지 않는다


UPDATE = REJECTED[:len(REC) + 1]  # 갱신(goal 10)까지


def test_new_goal_feedback_accepts_the_update_and_drops_the_previous_goal():
    # 새 goal 피드백이 오면 fleet_core는 갱신 수락으로 보고 이전 goal을 놓는다(order_answers.py on_move_feedback)
    rec = UPDATE + [{"t": 3.1, "in": "on_move_feedback", "args": ["pode1", 10, 1, False, "", 0.2]},
                    {"t": 3.2, "in": "on_move_result", "args": ["pode1", 9, False, "ABORTED", 1]}]
    act = sgm.activity_at(rec, "pode1", 3.5)
    assert act["cmd"]["goal_id"] == 10 and act["cmd"]["result"] is None
    assert [s["seq_id"] for s in act["cmd"]["base"]] == [1, 2, 3]


def test_previous_goal_result_before_the_update_answer_applies_its_last_done_seq():
    # 갱신 답 전에 이전 goal이 끝나면 되살린 goal에 그 결과의 last_done_seq를 반영한다(results.py → _order_result)
    rec = UPDATE + [{"t": 3.2, "in": "on_move_result", "args": ["pode1", 9, True, "", 2]}]
    act = sgm.activity_at(rec, "pode1", 3.5)
    assert act["cmd"]["goal_id"] == 9 and act["cmd"]["result"]["ok"] and act["done_seq"] == 2


def test_pose_at_accepts_a_gap_of_exactly_the_limit():
    seq = [(0.35, 0.0, 0.0, 0.0), (0.55, 0.2, 0.0, 0.0)]
    assert 0.55 - 0.35 > 0.2  # 부동소수점으로 0.2를 조금 넘는다
    assert sgm.pose_at(seq, 0.45) is not None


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
