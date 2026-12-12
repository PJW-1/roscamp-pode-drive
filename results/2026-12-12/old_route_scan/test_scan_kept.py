"""scan_kept.py의 순수 함수 시험(ROS · bag 없이). 실행: python3 test_scan_kept.py"""

import math
import os

import scan_kept as sk


def test_parse_and_keep_lines():
    lines = [
        (10.0, "pode2.plan_keep", "kept the route: new plan 1.80 m by another way, kept 1.26 m"),
        (
            5.0,
            "pode2.plan_keep",
            "changed the route: new plan 1.70 m, old 0.23 m (the robot is off the kept route)",
        ),
        (6.0, "pode1.plan_keep", "compute_path_keep -> compute_path_to_pose, keep the route: True"),
        (7.0, "fleet_manager", "kept the route: new plan 9.00 m by another way, kept 9.00 m"),
    ]
    got = sk.keep_lines(lines)
    assert got == {"pode2": [(5.0, "changed", 1.70, 0.23), (10.0, "kept", 1.80, 1.26)]}
    m = sk.LINE.search(
        "[sim_stand_in-18] [INFO] [1797047612.357885562] [pode2.plan_keep]: kept the route: x"
    )
    assert m and float(m.group(1)) == 1797047612.357885562 and m.group(2) == "pode2.plan_keep"


def test_chain_start_stops_at_gap():
    times = [1.0, 2.0, 3.05, 6.0, 7.0]
    assert sk.chain_start(times, 3.05) == 1.0
    assert sk.chain_start(times, 7.0) == 6.0  # 3.05 -> 6.0 사이는 1.6 s 넘음
    assert sk.chain_start(times, 1.0) == 1.0


def test_is_suffix_and_find_origin():
    a = (1.0, [(0, 0), (0.1, 0), (0.2, 0), (0.3, 0)])
    b = (2.0, [(5, 5), (5.1, 5)])
    kept = [(0.2, 0), (0.3, 0)]
    assert sk.is_suffix(a[1], kept)
    assert not sk.is_suffix(b[1], kept)
    assert sk.find_origin([a, b], 3.0, kept) is a
    assert sk.find_origin([a, b], 0.5, kept) is None  # before_t 앞의 것만 본다


def test_rebuild_origin_skips_keep_answers():
    p1 = (1.0, [(0, 0), (1, 0)])
    p2 = (2.0, [(0, 1), (1, 1)])  # 2.1 s에 kept 줄 -> KEEP로 답한 요청
    p3 = (3.0, [(0, 2), (1, 2)])  # 사건의 새 길
    assert sk.rebuild_origin([p1, p2, p3], 3.0 - 0.01, [2.1, 3.1]) is p1
    assert sk.rebuild_origin([p1, p2, p3], 3.0 - 0.01, [3.1]) is p2


def test_match_new_and_kept_use_logged_lengths():
    plans = [(9.0, [(0, 0), (1.80, 0)]), (9.9, [(0, 0), (1.0, 0)])]
    kepts = [(10.01, [(0, 0), (1.26, 0)]), (10.5, [(0, 0), (1.26, 0)])]
    assert sk.match_new(plans, 10.0, 1.80) is plans[0]
    assert sk.match_kept(kepts, 10.0, 1.26) is kepts[0]
    assert sk.match_new(plans, 10.0, 1.5) is None


def test_align_events_follows_order():
    rows = [
        (0.0, "pode1", "ORDER_SENT", "pode1-1: base to Q2, horizon to W"),
        (1.0, "pode2", "BLOCKED_WAIT", "stands before something on the way to Q2"),
        (2.0, "pode1", "BLOCKED_WAIT", "stands before something on the way to Q2"),
    ]
    lines = [
        (100.0, "fleet_manager", "ORDER_SENT pode1-1: base to Q2, horizon to W"),
        (100.5, "pode1.pode_fsm", "goal ended: SUPERSEDED"),
        (101.0, "fleet_manager", "BLOCKED_WAIT stands before something on the way to Q2"),
        (102.0, "fleet_manager", "BLOCKED_WAIT stands before something on the way to Q2"),
    ]
    got = sk.align_events(rows, lines)
    assert [(t, s) for t, s, _c, _d in got] == [
        (100.0, "pode1"),
        (101.0, "pode2"),
        (102.0, "pode1"),
    ]


def test_boundaries_take_named_lines_and_cleaner_lines():
    lines = [
        (1.0, "fleet_manager", "SEGMENT_DONE pode1-82 seq 3 (follow_path) to Q1"),
        (2.0, "fleet_manager", "CLEAN_SENT line_nav 7 to clean_start_7, holds ['M_E']"),
        (3.0, "pode1.pode_fsm", "goal ended: SUPERSEDED"),
        (4.0, "pode1.pode_fsm", "ROTATE_GUARD kind=done"),
        (5.0, "fleet_manager", "SEGMENT_DONE pode12-1 seq 1 (nav_goal) to Q2"),
    ]
    assert [t for t, _ in sk.boundaries("pode1", lines, [], False)] == [1.0, 3.0]
    assert [t for t, _ in sk.boundaries("pode3", lines, [], True)] == [2.0]


def test_log_age_leg_start_and_same_target():
    navs = [(100.0, "Q2"), (120.0, "W"), (150.0, "Q2")]
    # 사슬 첫 줄 140.0, 그 앞 1 s에 경계 -> 다리 첫 요청.
    # 같은 목표 Q2의 앞 다리 끝은 100.0, 그 사이 W 다리가 있다
    kind, gap, same, other, upper = sk.log_age(141.0, 140.0, [(139.0, "x")], navs)
    assert (kind, gap, same, other) == ("leg_start", 1.0, 41.0, True)
    # 위 한계: 다른 목표 W 다리 끝 120.0 -> 141.0 - 120.0 + 1.0
    assert upper == 22.0
    kind, gap, same, other, upper = sk.log_age(141.0, 140.0, [(130.0, "x")], navs)
    assert kind == "mid_leg" and gap == 10.0
    # 사건 뒤 Nav2 다리가 없으면 목표를 몰라 같은 목표 · 위 한계를 비운다
    assert sk.log_age(200.0, 199.0, [], navs)[2:] == (None, False, None)


def test_rest_from_nearest_vertex():
    org = [(0.0, 0.0), (0.1, 0.0), (0.2, 0.0), (0.3, 0.0)]
    rest = org[sk.nearest(org, (0.19, 0.05)) :]
    assert rest[0] == (0.2, 0.0) and math.isclose(sk.length(rest), 0.1)


def test_carrier_boundaries_skip_clean_lines():
    lines = [
        (10.0, "fleet_manager", "CLEAN_LINE_WAIT line 11: Q2 is held by pode1"),
        (11.0, "fleet_manager", "SEGMENT_DONE pode1-83 seq 1 (follow_path) to E-2"),
    ]
    assert [t for t, _ in sk.boundaries("pode1", lines, [], False)] == [11.0]
    assert [t for t, _ in sk.boundaries("pode3", lines, [], True)] == [10.0]


def test_changed_bound():
    # 사슬 첫 줄 205.4, 바로 앞 changed 204.3 -> 사건 207.6까지 3.3 s
    assert abs(sk.changed_bound(207.6, 205.4, [201.1, 204.3]) - 3.3) < 1e-9
    # 바로 앞 changed가 1.6 s보다 멀면 모른다
    assert sk.changed_bound(207.6, 205.4, [201.1]) is None
    assert sk.changed_bound(207.6, 205.4, []) is None
    # gap=inf: 멀어도 마지막 changed 줄을 쓴다
    assert abs(sk.changed_bound(207.6, 205.4, [201.1], gap=float("inf")) - 6.5) < 1e-9


def test_wall_to_csv_piecewise():
    rows = [(2.0, "pode1", "A", "x"), (3.0, "pode1", "B", ""), (2.5, "pode1", "C", "")]
    lines = [
        (100.0, "fleet_manager", "A x"),
        (102.0, "fleet_manager", "B"),
        (103.0, "fleet_manager", "C"),
    ]
    conv = sk.wall_to_csv(rows, lines)
    # 100 -> 2.0, 102 -> 3.0 사이는 직선(실시간 비 0.5); time_s가 줄어든 C는 버린다
    assert abs(conv(101.0) - 2.5) < 1e-9
    assert conv(99.0) is None and conv(102.5) is None


def test_circle_gaps():
    geom = {
        "footprint": [(0.03, 0.04), (-0.03, -0.04)],
        "bounds": [0, 0, 2, 1],
        "shelves": [[1.0, 0.0, 1.2, 0.5]],
    }
    # 반지름 0.05: 진열대 왼쪽 면에서 0.3 떨어진 점 -> 0.25, 벽은 y=0.2 -> 0.15
    sg, wg = sk.circle_gaps([(0.7, 0.2)], geom)
    assert abs(sg - 0.25) < 1e-9 and abs(wg - 0.15) < 1e-9
    # 진열대 안의 점은 음수
    assert sk.circle_gaps([(1.1, 0.25)], geom)[0] < 0


def test_recovering_lines_are_boundaries():
    lines = [
        (5.0, "pode1.pode_fsm", "state MOVING -> RECOVERING wait (self-recovery attempts used 1)"),
        (6.0, "pode1.pode_fsm", "state RECOVERING -> MOVING  (self-recovery attempts used 1)"),
    ]
    assert [t for t, _ in sk.boundaries("pode1", lines, [], False)] == [5.0, 6.0]


def test_densify():
    pts = sk.densify([(0.0, 0.0), (1.0, 0.0)], n=4)
    assert pts == [(0.0, 0.0), (0.25, 0.0), (0.5, 0.0), (0.75, 0.0), (1.0, 0.0)]
    assert sk.densify([]) == []


def test_main_fails_when_a_run_breaks():
    """한 판이 깨지면 표는 끝까지 쓰되 끝 상태는 1이다(재실행자가 빈 결과를 정상으로 읽지 않게)."""
    import csv
    import tempfile

    with tempfile.TemporaryDirectory() as d:
        out = os.path.join(d, "o.csv")
        rc = sk.main(["--out", out, os.path.join(d, "no_such_run", "launch.log")])
        assert rc == 1, rc
        with open(out, encoding="utf-8") as f:
            rows = list(csv.DictReader(f))
        assert rows[0]["method"].startswith("error:"), rows


if __name__ == "__main__":
    n = 0
    for name, fn in sorted(globals().items()):
        if name.startswith("test_") and callable(fn):
            fn()
            n += 1
    print(f"{n} passed")
