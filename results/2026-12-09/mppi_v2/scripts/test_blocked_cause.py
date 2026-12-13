import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import blocked_cause as bc  # noqa: E402


def test_tf_chain_and_no_extrapolation():
    tf = bc.TfBuffer()
    tf.add("map", "odom", 1.0, (1.0, 0.0, 0.0))
    tf.add("map", "odom", 2.0, (1.0, 0.0, 0.0))
    tf.add("odom", "base", 1.0, (0.0, 0.0, 0.0))
    tf.add("odom", "base", 2.0, (0.0, 0.0, math.pi / 2))
    tf.add("base", "laser", 0.0, (0.1, 0.0, 0.0), static=True)
    tf.done()
    T = tf.lookup("map", "laser", 1.5)
    assert abs(T[2] - math.pi / 4) < 1e-9
    assert abs(T[0] - (1.0 + 0.1 * math.cos(math.pi / 4))) < 1e-9
    assert tf.lookup("map", "laser", 2.5) is None


def test_grid_lethal_near_uses_cell_centres():
    g = bc.Grid(0.0, 0.0, 0.0, 0.025, 10, 10, bytes([0] * 100))
    d = bytearray(g.data)
    d[5 * 10 + 5] = 100  # 칸 중심 (0.1375, 0.1375)
    g.data = bytes(d)
    near = g.lethal_near(0.1375, 0.0875, 0.07)  # 두 칸 아래(0.05 m)
    assert len(near) == 1 and abs(near[0][2] - 0.05) < 1e-9
    assert g.lethal_near(0.1375, 0.0375, 0.07) == []  # 0.1 m


def test_conclusion_needs_two_thirds():
    assert bc.conclude([]) == "결론 없음(막힘 판단 0)"
    assert bc.conclude(["모름", "모름"]) == "결론 없음(모두 모름)"
    assert bc.conclude(["가", "가", "가", "나", "모름"]) == "가"
    assert bc.conclude(["가", "가", "나"]) == "둘 다 아님(섞임)"


# ---- Codex 검토(12-10) 지적 시험 ----
def _grid(cells, w=10, h=10, res=0.025):
    d = [0] * (w * h)
    for (mx, my), v in cells.items():
        d[my * w + mx] = v
    return bc.Grid(0.0, 0.0, 0.0, res, w, h, d)


def test_pick_cell_handles_two_decimal_rounding():
    # 막힌 칸 (4, 4)는 x 0.100~0.125. 판단 좌표 0.10은 (4, ·)이지만 실제 점 0.0996은 (3, ·)
    g = _grid({(3, 4): 99})
    assert g.pick_blocked(0.10, 0.11) == (3, 4)
    assert _grid({}).pick_blocked(0.10, 0.11) is None


def test_lethal_near_exact_inscribed_radius():
    g = _grid({(7, 4): 100})  # 막힌 칸 (4, 4)에서 3칸 = 0.075 m
    assert g.lethal_near_cell((4, 4), 0.07) == []
    g2 = _grid({(6, 4): 100})  # 0.05 m
    assert len(g2.lethal_near_cell((4, 4), 0.07)) == 1


def test_unknown_cell_is_not_lethal():
    g = _grid({(5, 4): -1})
    assert g.lethal_near_cell((4, 4), 0.07) == []
    assert g.value_cell((5, 4)) == -1


def _it(**kw):
    base = {"first_plan_value": 0, "blocked_cell": (4, 4), "blockers": [], "outside": []}
    base.update(kw)
    return base


def _pt(truth_d=0.01, w=1.0, time_m=0.03, rest_m=0.005, still_m=0.002):
    return {"shift": time_m, "truth_d": truth_d, "w": w, "tau": -0.05, "time_m": time_m, "rest_m": rest_m,
            "still_m": still_m}


def test_classify_common_rules():
    assert bc.classify(_it(blocked_cell=None)) == "모름"
    assert bc.classify(_it(first_plan_value=None)) == "모름"
    assert bc.classify(_it(first_plan_value=-1)) == "모름"
    surf = [{"d_surface": 0.0}]
    assert bc.classify(_it(first_plan_value=99, blockers=surf)) == "둘 다 아님"
    assert bc.classify(_it(blockers=[])) == "둘 다 아님"
    assert bc.classify(_it(blockers=surf + [{"d_surface": 0.05}])) == "가"


def test_classify_b_needs_every_outside_cell_skewed():
    out = [{"d_surface": 0.05}, {"d_surface": 0.06}]
    good = {"points": [_pt()] * 3}
    bad = {"points": [_pt(truth_d=0.05)] * 3}  # 참값 자리도 표면 밖 = 잡음
    assert bc.classify(_it(blockers=out, outside=[good, good])) == "나"
    assert bc.classify(_it(blockers=out, outside=[good, bad])) == "둘 다 아님"
    # 자료가 빠진 점(ω 없음)은 세지 않고, 자료가 다 있는 점이 없는 칸이 있으면 모름
    nodata = {"points": [_pt(w=None)] * 3}
    assert bc.classify(_it(blockers=out, outside=[good, nodata])) == "모름"
    mixed = {"points": [_pt(w=None)] * 5 + [_pt()]}
    assert bc.classify(_it(blockers=out, outside=[good, mixed])) == "나"


def test_classify_b_needs_time_explained_shift():
    out = [{"d_surface": 0.05}]
    amcl = {"points": [_pt(time_m=0.005, rest_m=0.03)] * 3}  # 시간으로 설명되지 않는 차이 = 자세 오차
    yaw = {"points": [_pt(still_m=0.02)] * 3}  # 멈춰 있을 때도 yaw가 틀림 = AMCL yaw 오차
    still = {"points": [_pt(w=0.0)] * 3}
    for c in (amcl, yaw, still):
        assert bc.classify(_it(blockers=out, outside=[c])) == "둘 다 아님"


def test_time_fit_separates_delay_from_offset():
    ts = [i * 0.01 for i in range(301)]
    truth = [(0.5, 0.5, 1.5 * t) for t in ts]  # 제자리 1.5 rad/s
    lidar = (-0.017, 0.0, math.pi)
    t0 = 1.5
    late = bc.compose(bc.interp(ts, truth, t0 - 0.05), lidar)
    tau, res = bc.time_fit(ts, truth, lidar, late, t0)
    assert abs(tau + 0.05) < 0.006 and res < 0.002
    # 빔에 수직인 평행 이동(자세 오차)은 시간으로 흡수되지 않음
    shifted = bc.compose((0.5, 0.53, 1.5 * t0), lidar)
    tau2, res2 = bc.time_fit(ts, truth, lidar, shifted, t0)
    assert abs(tau2) < 0.011 and res2 > 0.02


def test_conclude_without_decision_topic():
    assert bc.conclude([], decision_topic=False) == "결론 없음(판단 토픽 없음)"


# ---- 합성 자료로 판단 하나 전체 ----
CART = (0.85, 0.684, 0.12, 0.10)  # 남쪽 면 y 0.634
LIDAR = (-0.017, 0.0, math.pi)


def _world(lethal, delay=0.0, offset=(0.0, 0.0), plans=None):
    """0.5 s까지 멈춤, 뒤로 제자리 1.5 rad/s. TF odom→base = 참값(t - delay), map→odom = offset. 판단 5.0 s."""
    ts = [i * 0.01 for i in range(601)]
    truth = [(t, 0.49, 0.625, 1.5 * max(0.0, t - 0.5), 0.0 if t < 0.5 else 1.5) for t in ts]
    tf = bc.TfBuffer()
    tf.add("base_footprint", "laser", 0.0, LIDAR, static=True)
    for t in ts:
        tf.add("map", "odom", t, (offset[0], offset[1], 0.0))
        tp = bc.interp(ts, [q[1:4] for q in truth], max(0.0, t - delay))
        tf.add("odom", "base_footprint", t, tp)
    tf.done()
    w, h = 80, 80

    def grid(t, cells):
        d = [0] * (w * h)
        for (mx, my), v in cells.items():
            d[my * w + mx] = v
        return bc.Grid(t, 0.0, 0.0, 0.025, w, h, d)
    grids = [grid(0.8, {}), grid(3.8, {}), grid(4.8, {**{c: 100 for c in lethal}, (34, 23): 99})]
    # 참값으로 보면 카트 남쪽 면(0.8625, 0.636)에 맞는 빔 하나(4.5 s)
    st = 4.5
    Tt = bc.compose(bc.interp(ts, [q[1:4] for q in truth], st), LIDAR)
    px, py = 0.8625, 0.636
    c, s = math.cos(Tt[2]), math.sin(Tt[2])
    lx, ly = c * (px - Tt[0]) + s * (py - Tt[1]), -s * (px - Tt[0]) + c * (py - Tt[1])
    scan = [(st, "laser", math.atan2(ly, lx), 0.01, [math.hypot(lx, ly)], 0.05, 8.0)]
    # 멈춰 있던 구간(0~0.5 s)의 scan: 정지 yaw 오차 계산용
    odom = list(truth)
    scan += [(t, "laser", 0.0, 0.01, [], 0.05, 8.0) for t in (0.1, 0.2, 0.3)]
    scan.sort(key=lambda q: q[0])
    data = {"costmap": grids, "scan": scan, "truth": [q[:4] for q in truth], "odom": odom}
    rec = {"t_start": 0.0, "t_end": 6.0, "plans": plans or [(1.0, None)]}
    yaw0 = bc.still_yaw(data, tf, 0.0, 6.0)
    return bc.one_decision(rec, 5.0, 0.86, 0.585, data, tf, CART, yaw0)  # 면에서 0.049 m


def test_one_decision_surface_cell_is_a():
    it = _world({(34, 25): 100})
    assert it["blocked_cell"] == (34, 23) and it["first_plan_value"] == 0 and it["label"] == "가"


def test_one_decision_delayed_tf_while_turning_is_b():
    it = _world({(34, 24): 100}, delay=0.05)
    pts = it["outside"][0]["points"]
    assert pts and abs(pts[0]["tau"] + 0.05) < 0.006 and pts[0]["truth_d"] <= 0.02
    assert it["label"] == "나", it


def test_one_decision_pose_offset_is_neither():
    it = _world({(34, 24): 100}, offset=(0.0, -0.025))
    pts = it["outside"][0]["points"]
    assert pts and pts[0]["rest_m"] > pts[0]["time_m"]
    assert it["label"] == "둘 다 아님", it


# ---- Codex 재검토(12-10) 지적 시험 ----
def test_time_fit_needs_full_window():
    ts = [1.4 + i * 0.01 for i in range(41)]  # 1.4~1.8 s만 있음 = 1.5 s ±0.3 못 덮음
    truth = [(0.5, 0.5, 1.5 * t) for t in ts]
    Tm = bc.compose(truth[10], LIDAR)
    assert bc.time_fit(ts, truth, LIDAR, Tm, 1.5) == (None, None)


def test_boundaries_use_raw_values():
    it = _world({(34, 24): 100}, delay=0.05)
    b = it["blockers"][0]
    assert b["d_surface"] == bc.ks.box_dist(0.8625, 0.6125, *CART)  # 반올림하지 않음
    p = it["outside"][0]["points"][0]
    assert p["time_m"] != round(p["time_m"], 4) or p["time_m"] == 0.0


def test_first_plan_not_before_goal():
    it = _world({(34, 25): 100}, plans=[(-0.3, None), (1.0, None)])
    assert it["first_plan_t"] == 1.0


def test_summary_counts_complete_points_only():
    pts = [_pt()] + [_pt(w=None)] * 5
    it = _it(blockers=[{"d_surface": 0.05}], outside=[{"points": pts}], controller="FollowPathGoal", run=0, t=1.0,
             w_at_decision=1.0, label="나")
    assert "1/1(6)" in bc.summary_row(it)


# ---- Codex 재검토 2(12-10) 지적 시험 ----
def test_failed_cell_wins_over_missing_cell():
    out = [{"d_surface": 0.05}, {"d_surface": 0.06}]
    bad = {"points": [_pt(truth_d=0.05)] * 3}
    nodata = {"points": [_pt(w=None)] * 3}
    assert bc.classify(_it(blockers=out, outside=[bad, nodata])) == "둘 다 아님"
    assert bc.classify(_it(blockers=out, outside=[nodata, bad])) == "둘 다 아님"


def test_first_plan_strictly_from_goal():
    it = _world({(34, 25): 100}, plans=[(-1e-7, None), (1.0, None)])
    assert it["first_plan_t"] == 1.0


def test_summary_table_columns_match(tmp_path):
    head = bc.TABLE_HEAD
    assert head[0].count("|") == head[1].count("|")
    it = _it(blockers=[{"d_surface": 0.05}], outside=[{"points": [_pt()]}], controller="FollowPathGoal", run=0,
             t=1.0, w_at_decision=1.0, label="나")
    assert bc.summary_row(it).count("|") == head[0].count("|")
