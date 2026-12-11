"""회전 안전 12-11 19시 사용자 결정: 직사각형 몸 쓸기 검사(rotate_guard_swept)와 실패한 옮기기 기억
(rotate_guard_fix_memory). 둘 다 기본 끔. 아이디어 출처는 팀원 회피 코드 sensor_fusion_space_avoid v5.6.3
(path_metrics · rotation_clear · checked_candidate · failed_turns · [LOOP DETECTED])이고 코드는 가져오지 않았다."""
import math

from pode_fsm.commands import CancelNav
from pode_fsm.core import BLOCKED, FsmParams, PodeFsm
from pode_fsm.costmap import LETHAL, CostmapQuery, Grid, lethal_in, obstacle_on
from pode_fsm.params import FOOTPRINT
from pode_fsm.rotate_guard import guard_detail, swept_while_blocked, with_guard_detail
from pode_fsm.sweep import Reach, query, rect_cell_gap, rect_slack, rect_yaws, turn_span
from test_rotate_guard import BOXQ5, CART, SHELF, STILL, SW, grid_of, logs, paths, real

REACH = Reach(FOOTPRINT)
DEG2 = math.radians(2.0)
# 몸 직사각형(회전 중심 base_footprint 기준): 발자국 x [-0.076, 0.040]의 가운데 -0.018에 길이 0.12 · 폭 0.112
BODY = (-0.078, 0.042, 0.056, DEG2)
SWEPT = {"rotate_guard": True, "rotate_guard_swept": True}
MEMORY = {"rotate_guard": True, "rotate_guard_fix_memory": True}


def seen_grid(grid):
    return CostmapQuery(
        lambda pts: obstacle_on(grid, pts),
        lambda shapes, margin, centres=None: lethal_in(grid, shapes, margin, centres=centres),
        lambda op, x, y, a=0.0, b=0.0, margin=0.0, extra=0.0, centre=False, side=0.0, body=None:
            query(grid, REACH, op, x, y, a, b, margin, extra, centre, side, body))


def seen(rects):
    return seen_grid(grid_of(rects))


CARTED = seen([CART, SHELF])
CLEAR = seen([])


def tick(fsm, t, pose, seen_=CARTED, speed=STILL):
    fsm.heartbeat(t)
    return real(fsm.tick(t, pose, speed, seen_))


def fsm_at(pose, seen_=CARTED, **kw):
    fsm = PodeFsm(FsmParams(**kw), robot_id="pode3")
    fsm.heartbeat(0.0)
    fsm.tick(0.0, pose, STILL, seen_)
    return fsm


def dot_grid(points, res=0.002, ox=0.5, oy=0.2, size=0.6):
    """작은 칸(2 mm) 격자에 점 장애물을 찍는다(칸 크기 영향을 줄여 거리를 재기 위해)."""
    n = int(size / res)
    data = [0] * (n * n)
    g = Grid(res, ox, oy, 0.0, n, n, data)
    for px, py in points:
        gx, gy = g.local(px, py)
        data[math.floor(gy / res) * n + math.floor(gx / res)] = LETHAL
    return g


# ---- 쓸기 검사 자체(sweep.query "rect_turn" · "rect_disc") ----
def test_turn_samples_are_two_degrees_or_less_and_include_both_jittered_ends():
    lo, hi = turn_span(0.3, 1.3, DEG2)
    yaws = rect_yaws(lo, hi, DEG2)
    assert abs(yaws[0] - (0.3 - DEG2)) < 1e-12 and abs(yaws[-1] - (1.3 + DEG2)) < 1e-12
    assert max(b - a for a, b in zip(yaws, yaws[1:], strict=False)) <= DEG2 + 1e-12
    # 시계 방향(음의 회전)도 도는 방향 기준으로 양 끝을 2° 넓힌다
    lo, hi = turn_span(1.3, 0.3, DEG2)
    assert abs(lo - (0.3 - DEG2)) < 1e-12 and abs(hi - (1.3 + DEG2)) < 1e-12
    assert rect_yaws(0.5, 0.5, DEG2) == [0.5]


def test_rect_clearance_needs_three_centimetres_from_the_body():
    x, y = 0.8, 0.5
    # 몸 옆면(y = +0.056)에서 2.9 cm, 3.3 cm 떨어진 점. 회전 없이(같은 각) 본다
    near = seen_grid(dot_grid([(x - 0.018, y + 0.056 + 0.029)]))
    far = seen_grid(dot_grid([(x - 0.018, y + 0.056 + 0.033)]))
    assert near.sweep("rect_turn", x, y, 0.0, 0.0, 0.03, 0.0, body=BODY) is not None
    assert far.sweep("rect_turn", x, y, 0.0, 0.0, 0.03, 0.0, body=BODY) is None
    # 몸 안의 점은 부호 있는 거리가 음수라 걸린다
    inside = seen_grid(dot_grid([(x - 0.05, y)]))
    assert inside.sweep("rect_turn", x, y, 0.0, 0.0, 0.03, 0.0, body=BODY) is not None


def test_rect_sweep_catches_a_corner_the_old_reach_check_passes():
    x, y = 0.8, 0.5
    # 뒤 왼쪽 모서리(-0.078, 0.056, 반경 0.096)가 0 → π/2(반시계)로 돌며 지나가는 방향(약 190°)에 반경 0.105의 점
    th = math.radians(190.0)
    q = seen_grid(dot_grid([(x + 0.105 * math.cos(th), y + 0.105 * math.sin(th))]))
    assert q.sweep("turn", x, y, 0.0, math.pi / 2, 0.005, 0.15) is None  # 기존 검사(발자국 도달 + 0.005)는 통과
    assert q.sweep("rect_turn", x, y, 0.0, math.pi / 2, 0.03, DEG2, body=BODY) is not None
    assert q.sweep("rect_disc", x, y, margin=0.03, body=BODY) is not None
    # 반경 0.14(모서리에서 4.4 cm)는 둘 다 통과
    q2 = seen_grid(dot_grid([(x + 0.14 * math.cos(th), y + 0.14 * math.sin(th))]))
    assert q2.sweep("rect_turn", x, y, 0.0, math.pi / 2, 0.03, DEG2, body=BODY) is None


def test_rect_sweep_checks_only_the_turned_span_plus_two_degrees():
    x, y = 0.8, 0.5
    # 반경 0.12, 방향 -60°의 점: 뒤 모서리(반경 0.096)가 지나가는 한 바퀴로는 걸리지만(2.4 cm),
    # 0 → 0.5 rad 회전(±2°)에서는 몸 오른쪽 옆면 · 앞 모서리만 그쪽을 지나 5 cm 가까이 떨어진다
    th = math.radians(-60.0)
    q = seen_grid(dot_grid([(x + 0.12 * math.cos(th), y + 0.12 * math.sin(th))]))
    assert q.sweep("rect_disc", x, y, margin=0.03, body=BODY) is not None
    assert q.sweep("rect_turn", x, y, 0.0, 0.5, 0.03, DEG2, body=BODY) is None


# ---- Codex P1(12-11): 표본 사이까지 회전 전체에서 3 cm ----
def test_between_samples_the_gap_never_drops_below_the_sampled_gap_minus_the_slack():
    x0, x1, hy, step = BODY
    rmax = math.hypot(max(abs(x0), abs(x1)), hy)
    slack = rect_slack(rmax, step)
    assert 0.0016 < slack < 0.0018  # 약 1.7 mm
    half = 0.5 * 0.0125
    worst = math.inf
    for k in range(72):  # 칸을 몸 둘레 여러 방향 · 거리에 둔다
        th = math.radians(5.0 * k)
        for rc in (0.07, 0.09, 0.10, 0.11, 0.12):
            cx, cy = rc * math.cos(th), rc * math.sin(th)
            yaws = rect_yaws(0.0, 1.0, step)
            gap = max(b - a for a, b in zip(yaws, yaws[1:], strict=False))
            for a, b in zip(yaws, yaws[1:], strict=False):
                ends = min(rect_cell_gap(cx, cy, half, math.cos(t), math.sin(t), x0, x1, hy) for t in (a, b))
                fine = min(rect_cell_gap(cx, cy, half, math.cos(a + (b - a) * f / 200),
                                         math.sin(a + (b - a) * f / 200), x0, x1, hy) for f in range(201))
                assert fine >= ends - rect_slack(rmax, gap) - 1e-12
                worst = min(worst, fine - (ends - rect_slack(rmax, gap)))
    assert worst >= -1e-12


def test_the_threshold_adds_the_slack_so_the_whole_turn_keeps_three_centimetres():
    x, y = 0.8, 0.5
    # 회전 중심 바로 위, 몸 위 옆면에서 3.05 cm 떨어진 점. 한 자세(표본 사이 없음)는 통과한다.
    # -1° → +1° 회전은 두 표본(간격 2°)에서 잰 거리가 3 cm를 넘지만(약 3.02 cm) 3 cm + 상한(약 0.17 cm)보다 작아 걸린다
    q = seen_grid(dot_grid([(x, y + 0.056 + 0.0305)], res=0.0005))
    one = math.radians(1.0)
    assert q.sweep("rect_turn", x, y, 0.0, 0.0, 0.03, 0.0, body=BODY) is None
    assert q.sweep("rect_turn", x, y, -one, one, 0.03, 0.0, body=BODY) is not None
    # 3.5 cm는 회전에서도 통과
    q2 = seen_grid(dot_grid([(x, y + 0.056 + 0.035)], res=0.0005))
    assert q2.sweep("rect_turn", x, y, -one, one, 0.03, 0.0, body=BODY) is None


# ---- 꺼져 있으면 지금 동작과 한 글자도 다르지 않다 ----
def scripted(params):
    """기존 회전 안전 장면 몇 개를 돌린 명령 문자열 전부."""
    out = []
    fsm = fsm_at(BOXQ5, **params)
    out += fsm.move("g", 0.1, "E-1", (*SW, -2.31), [BOXQ5[:2], SW], BOXQ5)
    cmds = tick(fsm, 0.2, BOXQ5)
    out += cmds
    [go] = paths(cmds)
    end = go.poses[-1]
    out += fsm.nav_result(go.seq, "aborted", 2.0, BOXQ5, CARTED)
    for k in range(1, 6):
        out += tick(fsm, 2.0 + 1.1 * k, BOXQ5)
    # R3 끝 회전
    start, target = (1.30, 0.20, math.pi / 2), (1.30, 0.53, math.pi)
    cart = seen([CART])
    fsm = fsm_at(start, cart, **params)
    cmds = fsm.move("g", 0.1, "clean_start_9", target, [start[:2], target[:2]], start)
    out += cmds
    [leg] = paths(cmds)
    near = (1.30, 0.30, math.pi / 2 + 0.96)
    out += tick(fsm, 1.0, near, cart, speed=(0.12, 0.0))
    out += fsm.nav_result(leg.seq, "canceled", 1.15, near, cart)
    cmds = tick(fsm, 1.2, near, cart)
    out += cmds
    for p in paths(cmds):
        out += fsm.nav_result(p.seq, "succeeded", 2.0, (near[0], near[1], math.pi / 2), cart)
    # R7 세 번 + 상한
    pose = (1.314, 0.523, -0.37)
    far = (pose[0] + 0.6 * math.cos(-0.37), pose[1] + 0.6 * math.sin(-0.37))
    fsm = fsm_at(pose, CLEAR, **params)
    out += fsm.move("g", 0.1, "E-1", (*far, -0.37), [pose[:2], far], pose)
    t = 0.5
    for _ in range(4):
        out += tick(fsm, t, (pose[0], pose[1], -1.2), speed=(0.0, 0.8))
        out += tick(fsm, t + 4.0, (pose[0], pose[1], -1.2), CLEAR)
        t += 5.0
    out.append(end)
    return [repr(c) for c in out]


def test_off_by_default_and_off_is_the_same_as_before_whatever_the_numbers():
    d = FsmParams()
    assert d.rotate_guard_swept is False and d.rotate_guard_fix_memory is False
    base = scripted({"rotate_guard": True})
    odd = scripted({"rotate_guard": True, "rotate_guard_swept": False, "rotate_guard_fix_memory": False,
                    "rotate_guard_swept_clear_m": 0.5, "rotate_guard_swept_step_rad": 0.001,
                    "rotate_guard_swept_jitter_rad": 1.0, "rotate_guard_body_length_m": 0.5,
                    "rotate_guard_body_width_m": 0.5, "rotate_guard_body_x_m": 0.2,
                    "rotate_guard_memory_xy_m": 1.0, "rotate_guard_memory_yaw_rad": 3.0})
    assert base == odd and len(base) > 20
    assert not [c for c in base if "kind=swept" in c or "memory_skip" in c or "fix_n" in c or "why=loop" in c]


def test_new_numbers_keep_the_user_values():
    d = FsmParams()
    assert d.rotate_guard_swept_clear_m == 0.03
    assert d.rotate_guard_swept_step_rad <= DEG2 + 1e-12 and d.rotate_guard_swept_jitter_rad >= DEG2 - 1e-12
    assert (d.rotate_guard_body_length_m, d.rotate_guard_body_width_m) == (0.12, 0.112)
    xs = [p[0] for p in FOOTPRINT]
    ys = [abs(p[1]) for p in FOOTPRINT]
    x0 = d.rotate_guard_body_x_m - d.rotate_guard_body_length_m / 2
    x1 = d.rotate_guard_body_x_m + d.rotate_guard_body_length_m / 2
    assert x0 <= min(xs) and max(xs) <= x1 and max(ys) <= d.rotate_guard_body_width_m / 2 + 1e-12
    assert d.rotate_guard_memory_xy_m == 0.025 and abs(d.rotate_guard_memory_yaw_rad - math.radians(10)) < 1e-12
    # 기존 값은 그대로(줄이지 않음)
    assert (d.rotate_guard_margin_m, d.rotate_guard_extra_rad, d.rotate_guard_max_fixes) == (0.005, 0.15, 3)


def test_ros_parameters_declare_and_read_the_new_switches_and_numbers():
    # 3회차 칸은 fsm_set:="... rotate_guard_swept=true rotate_guard_fix_memory=true"로 켠다(선언돼 있어야 받는다)
    from pode_fsm.params_ros import declare_fsm_params

    class Param:
        def __init__(self, value):
            self.value = value

    class Node:
        def __init__(self, given):
            self.values, self.given = {}, given

        def declare_parameter(self, name, default):
            self.values[name] = self.given.get(name, default)

        def get_parameter(self, name):
            return Param(self.values[name])

    off, _ = declare_fsm_params(Node({}))
    assert off.rotate_guard_swept is False and off.rotate_guard_fix_memory is False
    on, _ = declare_fsm_params(Node({"rotate_guard_swept": True, "rotate_guard_fix_memory": True,
                                     "rotate_guard_swept_clear_m": 0.04, "rotate_guard_memory_xy_m": 0.03}))
    assert on.rotate_guard_swept and on.rotate_guard_fix_memory
    assert on.rotate_guard_swept_clear_m == 0.04 and on.rotate_guard_memory_xy_m == 0.03
    assert on.rotate_guard_body_x_m == FsmParams().rotate_guard_body_x_m


# ---- 켜면: 두 검사가 모두 통과해야 돈다 ----
ALL = "all"


def rect_hit_at(base, spot, asked=None):
    """기존 검사(turn · disc · body)는 base 그대로, 쓸기 검사(rect_*)는 spot(ALL이면 어디서나)에서만 걸리는 costmap."""
    def sweep(op, x, y, a=0.0, b=0.0, margin=0.0, extra=0.0, centre=False, side=0.0, body=None):
        if not op.startswith("rect"):
            return base.sweep(op, x, y, a, b, margin, extra, centre, side)
        if asked is not None:
            asked.append((op, a, b, margin, extra, body))
        if spot == ALL or math.dist((x, y), spot) < 1e-6:
            return (x + 0.07, y)
        return None
    return CostmapQuery(base, base.lethal_in, sweep)


def test_swept_check_blocks_a_start_turn_the_old_check_passes_and_counts_it():
    q = rect_hit_at(CLEAR, BOXQ5[:2])
    off = fsm_at(BOXQ5, q, rotate_guard=True)
    assert len(paths(off.move("g", 0.1, "E-1", (*SW, -2.31), [BOXQ5[:2], SW], BOXQ5))) == 1
    asked = []
    q = rect_hit_at(CLEAR, BOXQ5[:2], asked)
    fsm = fsm_at(BOXQ5, q, **SWEPT)
    cmds = real(fsm.move("g", 0.1, "E-1", (*SW, -2.31), [BOXQ5[:2], SW], BOXQ5))
    assert not paths(cmds) and logs(cmds, "kind=blocked site=R1")
    assert logs(cmds, "kind=swept site=R1 leg=E-1")
    op, a, b, margin, extra, body = asked[0]
    assert op == "rect_turn" and abs(a - BOXQ5[2]) < 1e-9 and margin == 0.03 and abs(extra - DEG2) < 1e-12
    assert all(abs(u - v) < 1e-9 for u, v in zip(body, BODY, strict=True))
    # 서서 계획: 그 자리는 쓸기 검사로 막혀 다른 자리로 옮긴다
    [go] = paths(tick(fsm, 0.2, BOXQ5, q))
    assert math.dist(go.poses[-1][:2], BOXQ5[:2]) > 0.004


def test_aim_blocked_only_by_the_swept_check_holds_with_why_swept():
    start, target = (1.30, 0.20, math.pi / 2), (1.30, 0.53, math.pi)
    near = (1.30, 0.30, math.pi / 2 + 0.96)
    cart = rect_hit_at(seen([CART]), near[:2])
    fsm = fsm_at(start, cart, **SWEPT)
    [leg] = paths(fsm.move("g", 0.1, "clean_start_9", target, [start[:2], target[:2]], start))
    cmds = tick(fsm, 1.0, near, cart, speed=(0.12, 0.0))
    assert logs(cmds, "kind=blocked site=R3")
    real(fsm.nav_result(leg.seq, "canceled", 1.15, near, cart))
    cmds = tick(fsm, 1.2, near, cart)
    assert not paths(cmds) and logs(cmds, "why=swept") and logs(cmds, "kind=swept site=R3 leg=clean_start_9")
    assert fsm.state() == BLOCKED


def test_no_spot_only_because_of_the_swept_check_says_why_swept():
    q = rect_hit_at(CLEAR, ALL)  # 쓸기 검사는 어디서나 걸리고 기존 검사는 빔
    fsm = fsm_at(BOXQ5, q, **SWEPT)
    fsm.move("g", 0.1, "E-1", (*SW, -2.31), [BOXQ5[:2], SW], BOXQ5)
    cmds = tick(fsm, 0.2, BOXQ5, q)
    assert not paths(cmds) and logs(cmds, "why=swept") and fsm.state() == BLOCKED


# ---- 쓸기 검사로 선 것을 RobotState.detail로 관제에 알림(관제 clean_swept_skip_after, 사용자 결정 12-12) ----
def test_a_swept_no_spot_hold_gives_the_robot_state_detail():
    q = rect_hit_at(CLEAR, ALL)
    fsm = fsm_at(BOXQ5, q, **SWEPT)
    fsm.move("g", 0.1, "E-1", (*SW, -2.31), [BOXQ5[:2], SW], BOXQ5)
    [line] = logs(tick(fsm, 0.2, BOXQ5, q), "kind=no_spot")
    assert guard_detail(line) == "ROTATE_SWEPT leg=E-1"
    assert with_guard_detail(("", -math.inf), line, 10.0, 3.0) == ("ROTATE_SWEPT leg=E-1", 13.0)


def test_an_aim_held_by_the_swept_check_also_gives_the_detail():
    start, target = (1.30, 0.20, math.pi / 2), (1.30, 0.53, math.pi)
    near = (1.30, 0.30, math.pi / 2 + 0.96)
    cart = rect_hit_at(seen([CART]), near[:2])
    fsm = fsm_at(start, cart, **SWEPT)
    [leg] = paths(fsm.move("g", 0.1, "clean_start_9", target, [start[:2], target[:2]], start))
    tick(fsm, 1.0, near, cart, speed=(0.12, 0.0))
    real(fsm.nav_result(leg.seq, "canceled", 1.15, near, cart))
    details = {guard_detail(x) for x in logs(tick(fsm, 1.2, near, cart))} - {None}
    assert details == {"ROTATE_SWEPT leg=clean_start_9"}


def test_a_no_spot_for_another_reason_clears_only_a_swept_detail():
    other = "ROTATE_GUARD kind=no_spot site=R4 leg=clean_start why=max_fixes at=(1.229,0.268)"
    assert guard_detail(other) == ""
    assert with_guard_detail(("ROTATE_SWEPT leg=clean_start", 13.0), other, 11.0, 3.0) == ("", -math.inf)
    lost = ("NAV_CMD_LOST follow seq=4", 13.0)
    assert with_guard_detail(lost, other, 11.0, 3.0) == lost


def test_other_lines_leave_the_detail_alone():
    kept = ("ROTATE_SWEPT leg=clean_start", 13.0)
    for text in ("ROTATE_GUARD kind=swept site=R4 leg=clean_start at=(1.229,0.268) hit=none was=no_spot",
                 "ROTATE_GUARD kind=fix_n site=R4 leg=clean_start n=2", "PERSON_STOP kind=person",
                 "ROTATE_GUARD", ""):
        assert guard_detail(text) is None
        assert with_guard_detail(kept, text, 11.0, 3.0) == kept


def test_swept_check_is_watched_during_a_fix_turn():
    start, target = (1.30, 0.20, math.pi / 2), (1.30, 0.53, math.pi)
    base = seen([CART])
    cart = rect_hit_at(base, (9.0, 9.0))  # 쓸기 검사는 빔(기존 검사만으로 AIM까지 간다)
    fsm = fsm_at(start, cart, **SWEPT)
    [leg] = paths(fsm.move("g", 0.1, "clean_start_9", target, [start[:2], target[:2]], start))
    near = (1.30, 0.30, math.pi / 2 + 0.96)
    tick(fsm, 1.0, near, cart, speed=(0.12, 0.0))
    real(fsm.nav_result(leg.seq, "canceled", 1.15, near, cart))
    [aim] = paths(tick(fsm, 1.2, near, cart))
    assert aim.guard == "aim"
    mid = (near[0], near[1], near[2] - 0.3)
    cmds = tick(fsm, 1.3, mid, rect_hit_at(base, mid[:2]), speed=(0.0, -0.5))
    assert any(isinstance(c, CancelNav) for c in cmds) and logs(cmds, "why=swept")



# ---- 실패한 옮기기 기억 ----
def failed_go(params):
    fsm = fsm_at(BOXQ5, **params)
    fsm.move("g", 0.1, "E-1", (*SW, -2.31), [BOXQ5[:2], SW], BOXQ5)
    [go] = paths(tick(fsm, 0.2, BOXQ5))
    cmds = real(fsm.nav_result(go.seq, "aborted", 2.0, BOXQ5, CARTED))
    assert logs(cmds, "why=go_aborted") and fsm.state() == BLOCKED
    return fsm, go


def test_a_failed_shift_is_not_tried_again_from_hold():
    fsm, go = failed_go({"rotate_guard": True})
    [again] = paths(tick(fsm, 3.1, BOXQ5))
    assert math.dist(again.poses[-1][:2], go.poses[-1][:2]) < 1e-9  # 지금: 같은 자리로 다시
    fsm, go = failed_go(MEMORY)
    cmds = tick(fsm, 3.1, BOXQ5)
    [again] = paths(cmds)
    assert math.dist(again.poses[-1][:2], go.poses[-1][:2]) > 0.025
    assert logs(cmds, "kind=memory_skip site=R1 leg=E-1") and not logs(cmds, "why=loop")
    assert logs(cmds, "kind=fix_n site=R1 leg=E-1 n=2")


def test_a_failed_turn_direction_differs_by_more_than_ten_degrees_is_not_the_same_try():
    from pode_fsm.rotate_guard import RotateGuard
    p = FsmParams(**MEMORY)
    same = RotateGuard._same_pose
    assert same(p, (1.0, 1.0, 0.0), (1.024, 1.0, math.radians(9.9)))
    assert not same(p, (1.0, 1.0, 0.0), (1.026, 1.0, 0.0))
    assert not same(p, (1.0, 1.0, 0.0), (1.0, 1.0, math.radians(10.5)))
    assert same(p, (1.0, 1.0, math.pi - 0.05), (1.0, 1.0, -math.pi + 0.05))


def r7_round(fsm, t, turned):
    cmds = tick(fsm, t, turned, speed=(0.0, 0.8))
    assert logs(cmds, "kind=blocked site=R7")
    return cmds + tick(fsm, t + 4.0, turned, CLEAR)


def test_blocks_that_clear_without_a_move_are_not_visits():
    # Codex P2(12-11): 옮기지 않고 끝난 막힘(서서 다시 보니 빔)은 맴돎 기록에 넣지 않는다
    pose = (1.314, 0.523, -0.37)
    far = (pose[0] + 0.6 * math.cos(-0.37), pose[1] + 0.6 * math.sin(-0.37))
    turned = (pose[0], pose[1], -1.2)
    fsm = fsm_at(pose, CLEAR, **MEMORY)
    fsm.move("g", 0.1, "E-1", (*far, -0.37), [pose[:2], far], pose)
    for t in (0.5, 5.5, 10.5):
        cmds = r7_round(fsm, t, turned)
        assert logs(cmds, "kind=done site=R7") and paths(cmds) and not logs(cmds, "why=loop")
    assert fsm._active.fix_seen == []


def loop_leg():
    """같은 자리에서 실제로 두 번 옮겼다가(둘 다 실패해 그 자리에 섬) 세 번째로 옮기려 하면 맴돎(상한은 넉넉히)."""
    fsm, go = failed_go({**MEMORY, "rotate_guard_max_fixes": 10})
    [go2] = paths(tick(fsm, 3.1, BOXQ5))
    assert go2.guard == "go" and len(fsm._active.fix_seen) == 2
    cmds = real(fsm.nav_result(go2.seq, "aborted", 4.0, BOXQ5, CARTED))
    assert logs(cmds, "why=go_aborted")
    cmds = tick(fsm, 5.1, BOXQ5)
    assert logs(cmds, "why=loop") and not paths(cmds) and fsm.state() == BLOCKED
    return fsm


def test_moves_whose_aim_was_blocked_before_sending_are_not_visits():
    # Codex 재검토 P2(12-11): 옮길 자리를 정했어도 AIM 회전 검사가 막혀 경로를 보내지 못하면 방문이 아니다
    from test_rotate_guard import turn_hit_at
    start, target = (1.30, 0.20, math.pi / 2), (1.30, 0.53, math.pi)
    cart = seen([CART])
    params = {**MEMORY, "rotate_guard_max_fixes": 10, "rotate_guard_memory_xy_m": 0.001}
    fsm = fsm_at(start, cart, **params)
    [leg] = paths(fsm.move("g", 0.1, "clean_start_9", target, [start[:2], target[:2]], start))
    near = (1.30, 0.30, math.pi / 2 + 0.96)
    assert logs(tick(fsm, 1.0, near, cart, speed=(0.12, 0.0)), "kind=blocked site=R3")
    real(fsm.nav_result(leg.seq, "canceled", 1.15, near, cart))
    aim_blocked = turn_hit_at(cart, near[:2])
    cmds = tick(fsm, 1.2, near, aim_blocked)
    for k in range(1, 3):
        cmds += tick(fsm, 1.2 + 1.1 * k, near, aim_blocked)
    assert logs(cmds, "why=aim_blocked") and not paths(cmds) and not logs(cmds, "why=loop")
    assert fsm._active.fix_seen == [] and len(fsm._active.fix_tries) == 3
    # 세 번 AIM이 막힌 뒤 네 번째 시도는 맴돎이 아니고 실제로 AIM을 보낸다(방문 하나)
    cmds = tick(fsm, 1.2 + 1.1 * 3, near, cart)
    [aim] = paths(cmds)
    assert aim.guard == "aim" and not logs(cmds, "why=loop") and len(fsm._active.fix_seen) == 1


def test_moving_twice_from_the_same_place_then_again_is_a_loop():
    fsm = loop_leg()
    assert fsm._active.fix_looped and len(fsm._active.fix_seen) == 2


def test_a_leg_stopped_by_a_loop_sends_no_more_moves_but_goes_on_when_the_turn_clears():
    # Codex P1(12-11): 맴돎으로 선 다리는 끝날 때까지 옮기지 않는다(max_fixes와 같은 취급)
    fsm = loop_leg()
    for k in range(1, 4):
        assert not paths(tick(fsm, 5.1 + 1.1 * k, BOXQ5)), k
    assert fsm.state() == BLOCKED
    # 새 막힘도 옮기지 않고 선다
    g = fsm._active
    assert fsm._no_more_fixes(g) == "loop"
    # 지금 자리에서 그대로 돌 수 있게 되면 옮기지 않고 이어 간다(max_fixes HOLD와 같은 규칙)
    cmds = tick(fsm, 10.0, BOXQ5, CLEAR)
    [leg] = paths(cmds)
    assert logs(cmds, "kind=done") and leg.guard == ""


def test_memory_is_per_leg():
    fsm = loop_leg()
    fsm.move("g2", 0.1, "E-2", (*SW, -2.31), [BOXQ5[:2], SW], BOXQ5)
    g = fsm._active
    assert g.target_id == "E-2" and g.fix_seen == [] and g.fix_tries == [] and not g.fix_looped


SWEPT_LINE = "ROTATE_GUARD kind=no_spot site=R4 leg=clean_start why=swept at=(1.229,0.268)"


def test_a_swept_no_spot_does_not_hide_a_live_lost_or_recovered_detail():
    for live in (("NAV_CMD_LOST follow seq=4", 13.0), ("START_POSE_RECOVERED dx=0.05", 13.0)):
        assert with_guard_detail(live, SWEPT_LINE, 11.0, 3.0) == live
    # 끝난 사유 글과 앞선 쓸기 사유는 새 쓸기 사유로 바뀐다
    assert with_guard_detail(("NAV_CMD_LOST follow seq=4", 10.0), SWEPT_LINE, 11.0, 3.0) == \
        ("ROTATE_SWEPT leg=clean_start", 14.0)
    assert with_guard_detail(("ROTATE_SWEPT leg=clean_start", 12.0), SWEPT_LINE, 11.0, 3.0) == \
        ("ROTATE_SWEPT leg=clean_start", 14.0)


def test_a_swept_detail_ends_when_the_robot_is_no_longer_blocked():
    swept = ("ROTATE_SWEPT leg=clean_start", 13.0)
    assert swept_while_blocked(swept, blocked=True) == swept
    assert swept_while_blocked(swept, blocked=False) == ("", -math.inf)
    lost = ("NAV_CMD_LOST follow seq=4", 13.0)
    assert swept_while_blocked(lost, blocked=False) == lost
    assert swept_while_blocked(("", -math.inf), blocked=False) == ("", -math.inf)
