# ---- 청소 로봇 실행부: 줄을 하나씩 보내고 점유와 바퀴를 맡는 믹스인 ----
from __future__ import annotations

import math
from dataclasses import dataclass, field, replace
from itertools import count, pairwise

from fleet_core import tuck
from fleet_core.common.commands import CLEAR, NO_ANSWER, ROTATE_SWEPT, CheckClearCmd, MoveCmd
from fleet_core.fleet_map import FOLLOW_PATH, NAV_GOAL, RETREAT, SHARED, Edge
from fleet_core.fleet_map.geometry import (
    point_segment_distance,
    segment_rect_distance,
    segments_cross,
)
from fleet_core.fleet_map.keepout import keepout_rects
from fleet_core.traffic.mission import (
    BLOCKED,
    CLEAN,
    CLEANING,
    HEARTBEAT_LOST,
    NOT_AT_TARGET,
    OUT_OF_SERVICE,
    PARKED,
)

from .robots import Goal
from .routes import heading, retreat_command, stretch_end

# ---- 역할과 바퀴 단계 ----
CLEANER, TRANSPORT = "cleaner", "transport"
HOME, OUT, LINES, BACK, BAY_IN = "home", "out", "lines", "back", "bay_in"
LINE, DETOUR, BACK_NAV, YIELD = "line", "detour", "back_nav", "yield"
LINE_NAV = "line_nav"  # 규칙 1 막힌 뒤 다음 줄 시작점까지 Nav2 goal
EDGE, EDGE_BACK = "edge", "edge_back"  # 가장자리 한 바퀴 단계·다리, 가장자리에서 물러나는 후진
EDGE_OFF_M = 0.01  # 원 검사 거리보다 이만큼 넘게 벽에 붙어 있으면 가장자리 선 위로 본다
BACKUP = "clean_backup"  # 비키기 다리 가운데 후진으로 보내는 것의 목표 이름
TUCK = "clean_tuck"  # 비키기 다리 가운데 통로 한쪽 면으로 붙어 서는 것의 목표 이름
PROGRESS_M = 0.02  # BLOCKED 기다림 중 진행점이 이만큼 앞으로 가면 기다림을 끝낸다
YIELD_TRIES = 40  # 비킬 점 후보 가운데 A* 경로를 찾아 볼 개수(가까운 순)
BOX_BACK = "box_back"  # 규칙 1: 상자 몸 틈 밖으로 똑바로 물러나는 후진
REJOIN_ANSWER_S = 3.0  # 줄 복귀: CheckClear 답을 이만큼 못 받으면 답 없음으로 본다
_REJOIN_IDS = count(1_000_000_001).__next__  # 줄 복귀 CheckClear 번호(막힘 표시 번호와 겹치지 않게)
DEADLOCK_MOVE_M = 0.05  # 규칙 2 교착 감시: 두 로봇 모두 이만큼 넘게 움직이지 않으면 서 있는 것으로 본다
# ---- 겹침 검사 대상(clean_hold_check, clean_base_check): 전부, 가까운 앞쪽만, 끔 ----
ALL, AHEAD, OFF = "all", "ahead", "off"


# ---- 보낼 goal 하나: 나가기, 줄, 돌아오기, 집 자리 후진 ----
@dataclass(frozen=True)
class Leg:
    kind: str
    target: str
    points: tuple
    nodes: tuple
    end_yaw: float | None = None
    line: int = -1


# ---- 우회 하나: 진행점, 복귀점, 받은 위치 ----
@dataclass
class Detour:
    line: int
    start: tuple
    back: tuple
    s0: float
    s_back: float
    moves: int = 0
    trail: list = field(default_factory=list)


# ---- 줄 복귀 하나(clean_box_rejoin): 막힌 줄, 원래 시작점, 막힌 진행점, 묻는 후보, 기다리는 확인 ----
@dataclass
class Rejoin:
    line: int
    a: tuple
    s0: float
    s: float
    why: str
    box: tuple
    check: int = 0
    asked_at: float = 0.0
    moves: int = 0
    going: bool = False  # 고른 지점으로 Nav2 goal을 보냈다(새 시작점)
    skipped_to: float | None = None  # 건너뜀으로 적은 끝 진행 거리


# ---- 청소 로봇 한 대의 바퀴 기록 ----
@dataclass
class CleanJob:
    home: str
    stage: str = HOME
    lap: int = 0
    lap_since: float = 0.0
    queue: list = field(default_factory=list)
    waiting: list = field(default_factory=list)
    deferrals: dict = field(default_factory=dict)
    done: list = field(default_factory=list)
    skipped: list = field(default_factory=list)
    retry_at: float = 0.0
    # 기다리는 다음 줄, 기다리기 시작한 시각, 다시 볼 시각
    wait_line: int | None = None
    wait_since: float | None = None
    wait_check_at: float = 0.0
    segs: list = field(default_factory=list)
    gaps: list = field(default_factory=list)
    leg: Leg | None = None
    goal_id: int | None = None
    entered: set = field(default_factory=set)
    blocked_since: float | None = None
    blocked_at: float | None = None
    arrival_by: float | None = None
    detour: Detour | None = None
    back_nav: bool = False
    # 같은 다리 쓸기 검사 BLOCKED 건너뛰기(clean_swept_skip_after): 이번 멈춤이 쓸기 검사 때문인가,
    # 이어진 (다리 종류, 목표)와 그 수, 건너뛴 수
    blocked_swept: bool = False
    swept_key: tuple | None = None
    swept_n: int = 0
    swept_skips: int = 0
    not_home_warned: bool = False
    laps_end_noted: bool = False
    work_wait_noted: bool = False
    # 비키기(4-6): 비켜 준 운반 로봇, 처음 만난 시각, 집 자리 피난, 막힘 경고
    yield_for: str = ""
    escape_from: str = ""  # 비킬 곳이 없어 집으로 갈 때 피하는 운반 로봇
    yield_since: float | None = None
    # 지금 비키기 다리가 피하는 운반 로봇, 마지막으로 비키기를 정한 때의 (운반 로봇, 띠)
    away_from: str = ""
    yield_way: tuple | None = None
    homing: bool = False
    refuge: bool = False
    home_until: float = 0.0
    yield_try_at: float = 0.0
    held_try_at: float = 0.0  # 쥔 지점을 기다리는 경로 없는 로봇에게 비키기를 다시 볼 시각
    stuck_since: float | None = None
    stuck_noted: bool = False
    stuck_count: int = 0
    yields: int = 0
    gaps_seen: dict = field(default_factory=dict)
    # 붙어 서기: 설 자리(tuck.Tuck), 붙기 전에 가던 줄, 붙어 준 운반 로봇, 닿으면 쓸 복귀 계획
    tuck: tuck.Tuck | None = None
    tuck_line: int = -1
    tuck_for: str = ""
    tuck_rejoin: tuple | None = None
    # 가장자리 한 바퀴: 남은 다리, 미룬 다리, 끝낸 다리, 포기한 다리, 끝낸 바퀴, 지금 다리 경로
    edge_queue: list = field(default_factory=list)
    edge_waiting: list = field(default_factory=list)
    edge_deferrals: dict = field(default_factory=dict)
    edge_done: list = field(default_factory=list)
    edge_skipped: list = field(default_factory=list)
    edge_lap: int = 0
    edge_trail: tuple | None = None
    # 규칙 1(상자): 이 바퀴에 못 닦은 줄, 이 바퀴에 본 상자 점
    uncleaned: list = field(default_factory=list)
    boxes: list = field(default_factory=list)
    # 막힌 뒤 다음 줄 시작점을 Nav2 goal로 갈지, 그 goal 시간 상한, 물러나기를 그만둔 상자 점, 못 물러난 횟수,
    # 마지막으로 막힌 다리의 줄(갇힘 상한 때 포기할 줄), Nav2 다리를 버린 멈춤(다음 다리를 보낼 때까지 물러나지 않음)
    box_nav: bool = False
    nav_line: int = -1
    nav_until: float | None = None
    box_left: list = field(default_factory=list)
    box_stuck: int = 0
    box_line: int | None = None
    box_quit: bool = False
    # 바퀴 끝에 다시 갈 줄(시작점 전에 막힘), 이미 다시 간 줄
    retry: list = field(default_factory=list)
    retried: list = field(default_factory=list)
    # 줄 복귀: 줄마다 하는 것, 이 바퀴에 복귀한 줄, 복귀한 줄의 막히기 전 닦은 앞부분(바퀴 덮음에 넣음)
    rejoins: dict = field(default_factory=dict)
    rejoined: list = field(default_factory=list)
    cleaned: list = field(default_factory=list)
    # 규칙 2(좁은 곳): 이어 가는 줄 goal과 그 상대, 서서 기다리는 줄 · 상대 · 다시 볼 시각,
    # 운반 로봇을 세우려고 쥔 지점과 쥔 시각, 교착 감시 기준과 시각
    keep_goal: int | None = None
    keep_for: str = ""
    hold_line: int = -1
    hold_for: str = ""
    hold_until: float = 0.0
    hold_node: str = ""
    hold_since: float | None = None
    hold_mark: tuple | None = None  # 쥔 때의 (청소 로봇 자리, 운반 로봇 자리)
    hold_moved: bool = False
    hold_home: float | None = None  # 쥔 채 집으로 가기 시작한 시각
    hold_route: object = None  # 쥔 때의 그 운반 로봇 경로(경로를 아직 못 받고 기다리면 이것으로 본다)
    foresee_seen: dict = field(default_factory=dict)  # 미리 보기: (운반 로봇, 가는 곳, 구간, edge) → 다시 볼 시각
    dead_mark: tuple | None = None
    dead_since: float | None = None


# ---- 청소 경로 자료: 단계 1의 커버리지 계획과 집 자리 고정 경로 ----
class CleanPlan:
    def __init__(self, site):
        from fleet_core import coverage
        self.cov = coverage
        plan = coverage.make_plan(site)
        self.params = plan.params
        self.grid = plan.grid
        # 출발점에서 닿는 빈칸만 쓴다(진열대 모서리 옆에 홀로 남은 칸은 뺀다)
        self.free = coverage.reached(plan.grid.free, plan.grid.cell(plan.start))
        self.solids = tuple(dict.fromkeys(tuple(r) for r in (*site.shelves, *site.sim_shelves)))
        self.lines = [(a, b) for a, b, _ in plan.lines]
        self.start = plan.start
        self.home = coverage.HOME
        self.floor = coverage.FLOOR_ZONE
        self.radius = plan.params.turn_radius_m
        edges = list(site.edges())
        self.out_edge = next((e for e in edges if e.a == self.home and e.mode == FOLLOW_PATH),
                             None)
        self.in_edge = next((e for e in edges if e.b == self.home and e.mode == RETREAT), None)
        self._pockets = {}
        # 가장자리 다리(재연결 점 → 벽 선 → 재연결 점)와 다각형으로 보는 진열대
        self.edges = [list(pts) for pts in plan.edges]
        self.followed = coverage.plan_followed(plan)

    # ---- 지금 자리에서 점까지 청소 격자 위 꺾은선: (보낼 점들, 검사할 점들) ----
    # away: (점, 거리) 목록. 그 점들에서 그 거리 넘게 떨어진 길만 찾고, 없으면 ValueError
    def way(self, here, to, away=()) -> tuple[list, list]:
        # 빈칸 안이어도 멈춤 오차로 reach 안에 서면 가장 가까운 빈칸 중심부터 검사한다
        cell = self.grid.cell(here)
        inside = (cell is not None and self.free[cell[1], cell[0]]
                  and self.cov.path_clear(self.grid, [here]))
        first = here if inside else self.grid.centre(self.cov._nearest(self.grid, self.free, here))
        pts = self.cov.transit(self.grid, self.free, first, to, self.radius, away)
        return ([] if inside else [here]) + pts, pts

    def clear(self, pts) -> bool:
        return self.cov.path_clear(self.grid, self.cov.rounded(pts, self.radius))

    def edge_clear(self, pts) -> bool:
        return self.cov.edge_clear(self.grid, pts, self.params, self.followed)

    def on_edge(self, here) -> bool:
        """원 검사 거리보다 EDGE_OFF_M 넘게 벽 쪽에 있다: 그 자리에서 돌거나 다시 잇지 않는다."""
        return self.cov.segment_slack(self.grid, here, here) < -EDGE_OFF_M

    # ---- 지금 자리에서 빈칸마다 청소 격자 위로 가는 거리(칸 단위) ----
    def steps(self, here):
        cell = self.grid.cell(here)
        if cell is None or not self.free[cell[1], cell[0]]:
            cell = self.cov._nearest(self.grid, self.free, here)
        return self.cov.distances(self.free, cell)

    # ---- 막다른 자리: 그 점에서 reach 안을 지나야만 출발점으로 나갈 수 있는 자리인가 ----
    def shut_in(self, here, pose, reach: float) -> bool:
        key = (pose, reach)
        if key not in self._pockets:
            self._pockets[key] = self.cov.pocket(self.grid, self.free, self.start, pose, reach)
        return self.cov.in_pocket(self.grid, self.free, self._pockets[key], pose, reach, here)

    def covered(self, segs) -> float:
        hit = self.cov.covered_by(self.grid, self.params, [list(seg) for seg in segs])
        return float((hit & self.free).sum() / self.free.sum())


def clean_jobs(site, robots, cleaners) -> tuple[dict, CleanPlan | None]:
    """역할 설정을 확인하고 청소 로봇마다 바퀴 기록을 만든다."""
    cleaners = list(dict.fromkeys(cleaners))
    unknown = [name for name in cleaners if name not in robots]
    if unknown:
        raise ValueError(f"cleaners {unknown} are not in robots {list(robots)}")
    if not cleaners:
        return {}, None
    if len(cleaners) > 1:
        raise ValueError(f"one cleaner only, got {cleaners}")
    plan = CleanPlan(site)
    if plan.home not in site.parking:
        raise ValueError(f"the cleaner home {plan.home} is not a parking spot")
    return {name: CleanJob(plan.home) for name in cleaners}, plan


# ---- 선분과 선분 사이 거리 ----
def _segments_gap(a, b, c, d) -> float:
    if segments_cross(a, b, c, d):
        return 0.0
    return min(point_segment_distance(a, c, d), point_segment_distance(b, c, d),
               point_segment_distance(c, a, b), point_segment_distance(d, a, b))


def _path_gap(point, pts) -> float:
    if len(pts) == 1:
        return math.dist(point, pts[0])
    return min(point_segment_distance(point, a, b) for a, b in pairwise(pts))


# ---- 점을 선분에 내린 자리 ----
def _foot(q, a, b) -> tuple:
    dx, dy = b[0] - a[0], b[1] - a[1]
    span2 = dx * dx + dy * dy
    t = 0.0 if span2 <= 1e-12 else ((q[0] - a[0]) * dx + (q[1] - a[1]) * dy) / span2
    t = min(max(t, 0.0), 1.0)
    return (a[0] + t * dx, a[1] + t * dy)


# ---- 쥔 base에서 지금 위치에 가장 가까운 첫 구간 위 점부터 limit만큼만 자른 꺾은선 ----
@dataclass(frozen=True)
class _Way:
    """보고받은 실제 경로를 edge 자리에 놓을 때 쓴다(점만 있다)."""
    points: tuple


def _ahead(here, edges, limit: float) -> list:
    if not edges:
        return []
    pts = []
    for edge in edges:
        for p in edge.points:
            if not pts or math.dist(pts[-1], p) > 1e-9:
                pts.append(tuple(p))
    if len(pts) < 2:
        return []
    # 가까운 점은 첫 구간 안에서만 찾는다(되돌아오는 길로 건너뛰지 않게)
    first = max(1, len(edges[0].points) - 1)
    i = min(range(min(first, len(pts) - 1)),
            key=lambda j: point_segment_distance(here, pts[j], pts[j + 1]))
    out, left = [_foot(here, pts[i], pts[i + 1])], limit
    for p in pts[i + 1:]:
        d = math.dist(out[-1], p)
        if d >= left:
            if d > 1e-9:
                t = left / d
                out.append((out[-1][0] + t * (p[0] - out[-1][0]),
                            out[-1][1] + t * (p[1] - out[-1][1])))
            break
        out.append(p)
        left -= d
    return out


class Cleaning:
    # ---- 역할 조회와 운반 로봇에 닫힌 집 자리 ----
    def role(self, robot) -> str:
        return CLEANER if robot in self._cleaners else TRANSPORT

    def _reserved(self, m) -> frozenset:
        return frozenset() if m.name in self._cleaners else self._homes

    def _join_role(self, m) -> None:
        if not self._cleaners:
            return
        m.sent_priority = self._priority(m)
        if m.name in self._cleaners:
            self._cleaners[m.name] = CleanJob(self._clean_plan.home)

    # ---- 한 걸음: 이어지는 goal을 보거나 다음 goal을 보낸다 ----
    def _clean_step(self, m) -> None:
        job, now = self._cleaners[m.name], self._clock()
        self._clean_reap(m, job)
        self._rejoin_waits(m, job, now)  # 후진 중에도 답 없음 만료를 본다
        if self._clean_hold_watch(m, job, now):
            return
        if self._clean_nav_late(m, job, now):
            return
        if job.goal_id is not None:
            if job.arrival_by is not None:
                self._clean_arrival(m, job, now)
            else:
                self._clean_watch_meeting(m, job, now)
            return
        if m.goal is not None or now < m.retry_at:
            return
        if self._clean_edge_off(m, job, now):
            return
        if self._clean_watch_meeting(m, job, now):
            return
        if job.stage == HOME:
            if job.refuge:
                # 피난 뒤: 잠시 쉬고 바퀴를 새로 시작하지 않고 남은 줄로 나간다
                if now < job.home_until:
                    return
                job.refuge = False
                job.stage = OUT if self._clean_plan.out_edge is not None else LINES
                m.phase = CLEANING
            elif not self._clean_start_lap(m, job, now):
                return
        if self._clean_box_out(m, job):
            return
        leg = self._clean_next(m, job, now)
        if leg is not None:
            job.stuck_since, job.stuck_noted = None, False
            self._clean_send(m, job, leg)
        else:
            if job.homing:
                self._clean_note_stuck(m, job, now)
            self._clean_idle_meeting(m, job)

    # ---- 결과 없이 거둔 goal(멈춤, STOP, 통신 복구) 정리: 도착 대기도 함께 끝낸다 ----
    def _clean_reap(self, m, job) -> None:
        if job.goal_id is None or (m.goal is not None and m.goal.id == job.goal_id):
            return
        if job.leg is not None and job.leg.target == TUCK:
            self._tuck_drop(job)
        job.goal_id, job.arrival_by = None, None
        job.blocked_since = job.blocked_at = None
        self._clean_release(m, job, ended=True)

    def _clean_on_stop(self) -> None:
        for name, job in self._cleaners.items():
            self._clean_reap(self._robots[name], job)

    def _clean_waits_arrival(self, m) -> bool:
        job = self._cleaners.get(m.name)
        return job is not None and job.arrival_by is not None

    # ---- 바퀴 시작: 집 자리에서 나가거나 격자 위에서 바로 줄로 ----
    def _clean_laps_done(self, job) -> bool:
        """clean_max_laps 바퀴를 마쳤다(0이면 끝없음)."""
        limit = self.params.clean_max_laps
        return limit > 0 and job.lap >= limit

    def _clean_placed(self, m, job) -> bool:
        """집 자리나 청소 격자 위에 있다. 아니면 CLEAN_NOT_HOME을 한 번 알리고 False."""
        plan = self._clean_plan
        at_home = self._gap(m, job.home) <= self.params.arrival_tolerance_m
        cell = plan.grid.cell((m.x, m.y))
        on_grid = cell is not None and plan.free[cell[1], cell[0]]
        if not (at_home or on_grid):
            if not job.not_home_warned:
                job.not_home_warned = True
                self._event("WARN", "CLEAN_NOT_HOME", f"at ({m.x:.2f}, {m.y:.2f}), neither at "
                            f"{job.home} nor on the clean grid, waits", m.name)
            return False
        return True

    def _clean_start_lap(self, m, job, now: float) -> bool:
        plan = self._clean_plan
        if self.params.clean_wait_run_mode and not self._run_mode_seen:
            return False
        if self.params.clean_wait_first_order and not self._work_seen:
            if not self._clean_placed(m, job):
                return False
            if not job.work_wait_noted:
                job.work_wait_noted = True
                self._event("INFO", "CLEAN_WAIT_ORDER", f"waits at {job.home} for the first order",
                            m.name)
            return False
        if self._clean_laps_done(job):
            if not job.laps_end_noted:
                job.laps_end_noted = True
                self._event("INFO", "CLEAN_LAPS_END", f"{job.lap} laps done, stays at {job.home}", m.name)
            return False
        if not self._clean_placed(m, job):
            return False
        at_home = self._gap(m, job.home) <= self.params.arrival_tolerance_m
        job.lap += 1
        job.lap_since = now
        # 지난 바퀴에 우회로 못 쓴 구간은 짧은 줄로 뒤에 붙인다
        job.segs, job.gaps = [*plan.lines, *job.gaps], []
        job.queue = list(range(len(job.segs)))
        job.waiting, job.deferrals, job.done, job.skipped = [], {}, [], []
        job.uncleaned, job.boxes = [], []
        job.box_nav, job.box_left, job.box_stuck, job.nav_until = False, [], 0, None
        job.box_line, job.box_quit = None, False
        job.retry, job.retried = [], []
        job.rejoins, job.rejoined, job.cleaned = {}, [], []
        job.detour = None
        job.retry_at = 0.0
        job.wait_line = job.wait_since = None
        self._edge_reset(job)
        job.stage = OUT if at_home and plan.out_edge is not None else LINES
        m.phase = CLEANING
        self._event("INFO", "CLEAN_LAP_START", f"lap {job.lap}, {len(job.segs)} lines "
                    f"({len(job.segs) - len(plan.lines)} gaps)", m.name)
        return True

    # ---- 단계별 다음 goal ----
    def _clean_next(self, m, job, now: float):
        if job.stage == OUT:
            return self._clean_ready(m, self._out_leg(m))
        if job.stage == LINES:
            # 결과 없이 끝난 줄·우회(유실, 못 보냄, 거절, heartbeat 끊김, STOP)는 진행점부터 맨 앞에 다시 둔다
            self._clean_requeue(m, job)
            leg = self._clean_line(m, job, now)
            if leg is not None or job.stage not in (BACK, EDGE):
                return leg
        if job.stage == EDGE:
            self._clean_requeue(m, job)
            leg = self._clean_edge(m, job, now)
            if leg is not None or job.stage == EDGE:
                return leg
            # 가장자리를 끝내면 포기한 줄로 다음 바퀴를 잇거나 집으로
            leg = self._clean_line(m, job, now)
            if leg is not None or job.stage != BACK:
                return leg
        if job.stage == BACK:
            leaving = job.escape_from if job.homing else ""
            return self._clean_ready(m, self._back_leg(m, job, leaving), leaving)
        if job.stage == BAY_IN:
            return self._clean_ready(m, self._bay_leg(m))
        return None

    def _clean_line(self, m, job, now: float):
        while True:
            if self._rejoin_waits(m, job, now):
                return None
            if not job.queue:
                if not job.waiting:
                    if self._retry_next(m, job):
                        continue
                    if self._edge_due(job):
                        job.stage = EDGE
                        return None
                    # 못 한 줄이나 빈틈이 남았으면 집에 가지 않고 그것부터 다음 바퀴를 돈다.
                    # 한 tick에 한 번만 넘긴다(모든 줄이 바로 포기되면 집으로). 바퀴 수를 마쳤으면 집으로
                    if ((job.skipped or job.gaps) and not job.homing and job.lap_since < now
                            and not self._clean_laps_done(job)):
                        self._clean_carry_lap(m, job, now)
                        continue
                    job.stage = BACK
                    return None
                if now < job.retry_at:
                    return None
                job.queue, job.waiting = sorted(job.waiting), []
            k = job.queue[0]
            if job.wait_line == k and now < job.wait_check_at:
                return None
            nav = self._line_nav_leg(m, job, k)
            leg = nav or self._line_leg(m, job, k)
            if nav is None and leg is None and self._box_blocks_line(m, job, k):
                job.queue.pop(0)
                job.wait_line = job.wait_since = None
                box = min(job.boxes, key=lambda q: _path_gap(q, [(m.x, m.y), job.segs[k][0]]))
                why, where = "a known box gap blocks the way", f", box at ({box[0]:.3f}, {box[1]:.3f})"
                if not self._retry_later(m, job, k, why + where):
                    self._clean_uncleaned(m, job, k, 0.0, why + self._retried_note(job, k) + where)
                continue
            if leg is None:
                why = "the joined path is not clear after rounding"
            elif self._clean_off_floor(leg):
                why = self._clean_conflict(m, leg)
            else:
                leg, why = self._clean_admit(m, leg)
                # 운반 로봇과 겹치면 다른 줄로 건너뛰지 않고 이 줄 앞에서 기다린다
                if why and self._clean_wait(m, job, k, why, now):
                    return None
            if nav is not None and not why:
                # 줄은 큐에 남긴다: 시작점에 닿으면 줄을 고정 경로로 보낸다
                job.wait_line = job.wait_since = None
                return leg
            job.queue.pop(0)
            job.wait_line = job.wait_since = None
            if not why:
                return leg
            self._clean_defer(m, job, k, why)

    def _clean_off_floor(self, leg) -> bool:
        """다리가 공유 구역이 아닌 지점을 지난다(R1): 기다려도 풀리지 않는다."""
        site = self.site
        return any(site.nodes[n].zone is None or site.zones[site.nodes[n].zone].kind != SHARED
                   for n in leg.nodes)

    def _clean_wait(self, m, job, k, why: str, now: float, what: str = "") -> bool:
        """다음 줄 k를 clean_wait_max_s까지 기다린다. 기다리면 True, 다 기다렸으면 False."""
        if job.wait_line != k or job.wait_since is None:
            job.wait_line, job.wait_since = k, now
            self._event("INFO", "CLEAN_LINE_WAIT", f"{what or f'line {k}'}: {why}", m.name)
        if now - job.wait_since >= self.params.clean_wait_max_s:
            return False
        job.wait_check_at = now + self.params.clean_wait_check_s
        return True

    def _clean_carry_lap(self, m, job, now: float) -> None:
        """포기한 줄이 남은 바퀴를 끝내고, 집에 가지 않고 그 줄을 맨 앞에 둔 다음 바퀴를 시작한다."""
        plan = self._clean_plan
        self._clean_lap_report(m, job, "continues from the skipped lines without going home")
        count = len(plan.lines)
        left = sorted(k for k in job.skipped if k < count)
        # 포기한 빈틈 줄은 다음 바퀴의 빈틈으로 넘긴다
        gaps = [job.segs[k] for k in sorted(job.skipped) if k >= count] + job.gaps
        job.lap += 1
        job.lap_since = now
        job.segs, job.gaps = [*plan.lines, *gaps], []
        first = left + list(range(count, len(job.segs)))
        job.queue = first + [k for k in range(len(job.segs)) if k not in first]
        job.waiting, job.deferrals, job.done, job.skipped = [], {}, [], []
        job.uncleaned, job.boxes = [], []
        job.box_nav, job.box_left, job.box_stuck, job.nav_until = False, [], 0, None
        job.box_line, job.box_quit = None, False
        job.retry, job.retried = [], []
        job.rejoins, job.rejoined, job.cleaned = {}, [], []
        job.detour = None
        job.retry_at = 0.0
        job.wait_line = job.wait_since = None
        self._edge_reset(job)
        self._event("INFO", "CLEAN_LAP_START", f"lap {job.lap}, {len(job.segs)} lines "
                    f"({len(job.segs) - count} gaps), first {first}", m.name)

    # ---- 가장자리 한 바퀴(계획 6-1): 줄을 다 쓴 뒤 벽을 따라가는 다리. 줄과 같은 겹침·기다림·미루기 ----
    def _edge_reset(self, job) -> None:
        job.edge_queue = list(range(len(self._clean_plan.edges)))
        job.edge_waiting, job.edge_deferrals, job.edge_done, job.edge_skipped = [], {}, [], []

    def _edge_due(self, job) -> bool:
        every = self.params.clean_edge_every
        return (every > 0 and bool(self._clean_plan.edges) and job.edge_lap != job.lap
                and job.lap % every == 0)

    def _clean_edge(self, m, job, now: float):
        while True:
            if not job.edge_queue:
                if not job.edge_waiting:
                    job.edge_lap, job.stage = job.lap, LINES
                    self._event("INFO", "CLEAN_EDGE_DONE", f"lap {job.lap}: {len(job.edge_done)}/"
                                f"{len(self._clean_plan.edges)} edge legs, skipped "
                                f"{sorted(job.edge_skipped)}", m.name)
                    return None
                if now < job.retry_at:
                    return None
                job.edge_queue, job.edge_waiting = sorted(job.edge_waiting), []
            k = job.edge_queue[0]
            key = (EDGE, k)
            if job.wait_line == key and now < job.wait_check_at:
                return None
            leg = self._edge_leg(m, k)
            if leg is None:
                why = "the joined edge path does not pass the sweep"
            elif self._clean_off_floor(leg):
                why = self._clean_conflict(m, leg)
            else:
                leg, why = self._clean_admit(m, leg)
                if why and self._clean_wait(m, job, key, why, now, f"edge {k}"):
                    return None
            job.edge_queue.pop(0)
            job.wait_line = job.wait_since = None
            if not why:
                return leg
            self._edge_defer(m, job, k, why)

    def _edge_leg(self, m, k: int):
        """지금 자리에서 다리 k의 재연결 점까지 청소 격자 위로, 이어서 가장자리 다리."""
        plan = self._clean_plan
        pts = plan.edges[k]
        try:
            sent, checked = plan.way((m.x, m.y), pts[0], self._box_away(self._cleaners[m.name]))
        except ValueError:
            return None
        if not plan.clear(checked) or not plan.edge_clear([*checked, *pts[1:]]):
            return None
        return self._leg(EDGE, f"clean_edge_{k}", [*sent, *pts[1:]], None, k)

    def _edge_defer(self, m, job, k: int, why: str) -> None:
        count = job.edge_deferrals.get(k, 0) + 1
        job.edge_deferrals[k] = count
        job.retry_at = self._clock() + self.params.clean_retry_s
        if count > self.params.clean_defer_limit:
            job.edge_skipped.append(k)
            self._event("WARN", "CLEAN_LINE_SKIPPED", f"edge {k} gives up this lap after "
                        f"{count - 1} deferrals: {why}", m.name)
            return
        job.edge_waiting.append(k)
        self._event("INFO", "CLEAN_LINE_DEFERRED", f"edge {k} ({count}): {why}", m.name)

    def _clean_edge_off(self, m, job, now: float, why: str = "") -> bool:
        """가장자리 선 위에 서 있으면 지나온 선을 따라 다리 시작(재연결 점)까지 후진을 보낸다(계획 6-1).
        보냈거나 보내지 못해 서 있으면 True. 가장자리 위가 아니면 False."""
        trail = job.edge_trail
        here = (m.x, m.y)
        if trail is None:
            return False
        if not self._clean_plan.on_edge(here):
            job.edge_trail = None
            return False
        if job.goal_id is not None:
            self._clean_cancel(m, job)
        self._clean_requeue(m, job)
        i = min(range(len(trail) - 1), key=lambda j: point_segment_distance(here, trail[j],
                                                                            trail[j + 1]))
        leg = self._leg(EDGE_BACK, "clean_edge_back", [here, *trail[i::-1]], None)
        refusal = (None if self._clean_plan.edge_clear(leg.points)
                   else "the way back does not pass the sweep") or self._clean_take(m, leg)
        if refusal:
            m.retry_at = now + self.params.clean_retry_s
            job.stuck_count += 1
            self._event("WARN", "CLEAN_STUCK", f"cannot back off the edge: {refusal}, stands "
                        f"still ({job.stuck_count} times)", m.name)
            return True
        self._event("INFO", "CLEAN_YIELD" if why else "CLEAN_EDGE_BACK",
                    f"backs off the edge to ({trail[0][0]:.3f}, {trail[0][1]:.3f}){why}", m.name)
        self._clean_send(m, job, leg)
        return True

    def _edge_note(self, job) -> str:
        if not self._clean_plan.edges or job.edge_lap != job.lap:
            return ""
        return f", edge {len(job.edge_done)}/{len(self._clean_plan.edges)}"

    def _clean_ready(self, m, leg, leaving: str = ""):
        leg, why = self._clean_admit(m, leg, leaving)
        return None if why else leg

    # ---- 다리 만들기 ----
    def _line_leg(self, m, job, k: int, boxes: bool = True):
        plan = self._clean_plan
        a, b = job.segs[k]
        away = self._box_away(job) if boxes else []
        if job.tuck_line == k and self._tucked(m, job):
            # 붙어 선 자리에서는 줄 앞쪽 복귀점으로 비스듬히 돌아간다
            here = (m.x, m.y)
            if (tuck.clear(plan.solids, plan.grid.box, [here, a], plan.params.robot_radius_m)
                    and (math.dist(a, b) <= 1e-6 or plan.clear([a, b]))
                    and not any(_path_gap(q, [here, a]) <= gap for q, gap in away)):
                return self._leg(LINE, f"clean_line_{k}", [here, a, b], None, k)
        try:
            sent, checked = plan.way((m.x, m.y), a, away)
        except ValueError:
            if not away:
                raise
            return None
        if not plan.clear([*checked, b]):
            return None
        return self._leg(LINE, f"clean_line_{k}", [*sent, b], None, k)

    def _line_nav_leg(self, m, job, k: int):
        """규칙 1로 막힌 뒤 줄 k 시작점까지 Nav2 goal 다리. 끄거나 이미 시작점이면 None."""
        p = self.params
        going = k in job.rejoins and job.rejoins[k].going  # 복귀 줄은 공통 표시와 따로 Nav2 goal로 간다
        if not (p.clean_box_skip and p.clean_box_nav and (job.box_nav or going)):
            return None
        here, (a, b) = (m.x, m.y), job.segs[k]
        if math.dist(here, a) <= p.arrival_tolerance_m:
            job.box_nav, job.nav_until = False, None
            return None
        # 쥘 지점은 상자를 모르는 지도 길로 고른다(Nav2 길과 비슷하게)
        try:
            pts, _ = self._clean_plan.way(here, a)
        except ValueError:
            pts = [here, a]
        yaw = heading(a, b) if math.dist(a, b) > 1e-6 else m.yaw
        return self._leg(LINE_NAV, f"clean_start_{k}", [*pts, a], yaw, k)

    def _clean_nav_late(self, m, job, now: float) -> bool:
        """시작점 Nav2 goal이 시간 상한(그 줄에 처음 보낸 때부터)을 넘으면 거두고 그 줄을 못 닦음으로 적는다."""
        if job.nav_until is None or now < job.nav_until or job.arrival_by is not None:
            return False
        k, job.nav_until = job.nav_line, None
        if 0 <= k < len(job.segs) and math.dist((m.x, m.y), job.segs[k][0]) <= self.params.arrival_tolerance_m:
            return False  # 이미 시작점: 건너뛰지 않고 줄을 고정 경로로 보낸다
        if job.goal_id is not None and job.leg is not None and job.leg.kind == LINE_NAV:
            self._clean_cancel(m, job)
            job.leg = None
        if k in job.queue or k in job.waiting:
            self._nav_skip(m, job, k, f"not at the line start in {self.params.clean_box_nav_s:.0f} s")
        return True

    def _clean_nav_stalled(self, m, goal, limit: float) -> bool:
        """멈춤 감시가 거둔 goal이 시작점 Nav2 goal이면 다시 보내지 않고 그 줄을 건너뛴다."""
        job = self._cleaners.get(m.name)
        if job is None or job.goal_id != goal.id or job.leg is None or job.leg.kind != LINE_NAV:
            return False
        leg = job.leg
        job.goal_id, job.arrival_by, job.leg = None, None, None
        self._clean_release(m, job, ended=True)
        self._nav_skip(m, job, leg.line, f"no movement for {limit:.0f} s on the way to the line start")
        return True

    def _nav_skip(self, m, job, k: int, why: str, quit: bool = False) -> None:
        """시작점까지 못 간 줄 k를 통째로 못 닦음으로 적는다(재시도면 바퀴 끝으로 미룬다). 다음 다리도 Nav2 goal로 간다.

        quit이면(BLOCKED로 선 Nav2 다리, clean_box_nav_quit) 아는 상자 몸 틈 안이어도 물러나지 않는다.
        """
        here, job.nav_until = (m.x, m.y), None
        job.box_line = k
        arrived = (self.params.clean_box_retry and 0 <= k < len(job.segs)
                   and math.dist(here, job.segs[k][0]) <= self.params.arrival_tolerance_m)
        if quit and not arrived:
            self._box_leave(m, job, k)
        if self._rejoin_move(m, job, k, why):
            return
        if arrived:
            return  # 도착 허용 안: 건너뛰지 않고 줄을 고정 경로로 보낸다
        where = self._box_note(m, job)
        if self._retry_later(m, job, k, why + where):
            return
        self._clean_uncleaned(m, job, k, 0.0, why + self._retried_note(job, k) + where)

    def _nav_quit_on(self) -> bool:
        p = self.params
        return p.clean_box_skip and p.clean_box_nav and p.clean_box_retry and p.clean_box_nav_quit

    def _box_leave(self, m, job, k: int) -> None:
        """이 멈춤에서는 아는 상자 몸 틈 안이어도 물러나지 않는다(다음 다리를 보내면 다시 본다)."""
        here, need = (m.x, m.y), self.params.clean_box_clear_m
        inside = [q for q in job.boxes if math.dist(here, q) <= need and q not in job.box_left]
        job.box_nav = True
        if not inside:
            return
        job.box_quit = True
        box = min(inside, key=lambda q: math.dist(here, q))
        self._event("INFO", "CLEAN_NAV_QUIT", f"line {k}: gives up the Nav2 leg without backing up "
                    f"from the box at ({box[0]:.3f}, {box[1]:.3f})", m.name)

    @staticmethod
    def _box_note(m, job) -> str:
        """이 바퀴에 본 상자 점 가운데 가장 가까운 것(못 닦음 문구 끝). 없으면 빈 문자열."""
        known = job.boxes or job.box_left
        if not known:
            return ""
        box = min(known, key=lambda q: math.dist((m.x, m.y), q))
        return f", box at ({box[0]:.3f}, {box[1]:.3f})"

    # ---- 바퀴 끝 재시도(clean_box_retry): 시작점 전에 막힌 줄은 한 번만 다시 간다 ----
    def _retry_later(self, m, job, k: int, why: str) -> bool:
        p = self.params
        if not (p.clean_box_retry and p.clean_box_nav) or k in job.retried or k in job.retry:
            return False
        for left in (job.queue, job.waiting):
            if k in left:
                left.remove(k)
        job.retry.append(k)
        self._event("INFO", "CLEAN_LINE_RETRY_LATER", f"line {k}: {why}, tries again at the end of the lap",
                    m.name)
        return True

    @staticmethod
    def _retried_note(job, k: int) -> str:
        return " after the lap-end retry" if k in job.retried else ""

    def _retry_next(self, m, job) -> bool:
        """남은 줄이 없으면 미룬 줄 가운데 지도 길로 가장 가까운 시작점을 Nav2 goal로 보낼 줄로 넣는다."""
        if not job.retry:
            return False
        here = (m.x, m.y)
        k = min(job.retry, key=lambda q: self._way_len(here, job.segs[q][0]))
        job.retry.remove(k)
        job.retried.append(k)
        job.queue.append(k)
        job.box_nav = True
        self._event("INFO", "CLEAN_LINE_RETRY", f"line {k}: tries again from ({here[0]:.3f}, {here[1]:.3f}) "
                    "by a Nav2 goal to its start", m.name)
        return True

    def _way_len(self, here, to) -> float:
        try:
            pts, _ = self._clean_plan.way(here, to)
        except ValueError:
            return math.dist(here, to)
        pts = [here, *pts, to]
        return sum(math.dist(a, b) for a, b in zip(pts, pts[1:]))

    # ---- 규칙 1: 이 바퀴에 본 상자 점의 몸 틈(길은 이 밖으로 짠다) ----
    def _box_away(self, job) -> list:
        if not self.params.clean_box_skip:
            return []
        return [(q, self.params.clean_box_clear_m) for q in job.boxes]

    def _box_blocks_line(self, m, job, k: int) -> bool:
        """알려진 상자 몸 틈만 줄 k로 가는 길을 막는가(상자를 빼면 길이 있다)."""
        return (self.params.clean_box_skip and bool(job.boxes)
                and self._line_leg(m, job, k, boxes=False) is not None)

    def _out_leg(self, m):
        plan = self._clean_plan
        pts = [(m.x, m.y), *plan.out_edge.points[1:], plan.start]
        return self._leg(OUT, "clean_start", pts, None)

    def _back_leg(self, m, job, leaving: str = ""):
        plan, site = self._clean_plan, self.site
        # 돌아오는 길이 막혔으면 출발점까지 Nav2 goal로 돌아간다
        if job.back_nav and math.dist((m.x, m.y), plan.start) > self.params.arrival_tolerance_m:
            end = site.node_pose(plan.in_edge.a) if plan.in_edge else site.node_pose(plan.home)
            return self._leg(BACK_NAV, "clean_start", [(m.x, m.y), plan.start],
                             heading(plan.start, end) if plan.start != end else 0.0)
        if plan.in_edge is None:
            return self._home_leg(m, site.node_pose(plan.home), [], plan.home, leaving)
        entry = plan.in_edge.a
        return self._home_leg(m, plan.start, [site.node_pose(entry)], entry, leaving)

    # ---- 집으로 가는 다리: 남이 쥔 지점이 길을 막으면 그런 지점들을 돌아가는 길로 바꾼다 ----
    def _home_leg(self, m, to, tail, target, leaving: str):
        plan, here, yaw = self._clean_plan, (m.x, m.y), self.site.nodes[target].yaw
        boxes = self._box_away(self._cleaners[m.name])
        try:
            first = plan.way(here, to, boxes)[0]
        except ValueError:
            if not boxes:
                raise
            first = plan.way(here, to)[0]  # 상자 몸 틈을 피해 못 가도 집으로는 간다
        leg = self._leg(BACK, target, [*first, *tail], yaw)
        if not any(self._held_against(m, node, leg.points, leaving) for node in leg.nodes):
            return leg
        gap = self.params.clean_reach_m + self.params.clean_yield_margin_m
        away = []
        for node in self.site.nodes:
            pose = self.site.node_pose(node)
            # 서 있는 자리나 끝 구간 옆 지점은 돌아갈 수 없다
            if (self._held_against(m, node, leg.points, "") and math.dist(pose, here) > gap
                    and _path_gap(pose, [to, *tail]) > gap):
                away.append((pose, gap))
        try:
            sent, _ = plan.way(here, to, [*away, *boxes])
        except ValueError:
            return leg
        return self._leg(BACK, target, [*sent, *tail], yaw)

    def _bay_leg(self, m):
        edge = self._clean_plan.in_edge
        return self._leg(BAY_IN, edge.b, [(m.x, m.y), *edge.points[1:]], None)

    def _leg(self, kind, target, pts, end_yaw, line=-1) -> Leg:
        out = [tuple(pts[0])]
        for p in pts[1:]:
            if math.dist(out[-1], p) > 1e-6:
                out.append(tuple(p))
        reach = self.params.clean_reach_m
        nodes = tuple(name for name in self.site.nodes
                      if _path_gap(self.site.node_pose(name), out) <= reach)
        return Leg(kind, target, tuple(out), nodes, end_yaw, line)

    # ---- 겹침 검사와 쥐기: 볼 대상이 아닌 남의 지점은 다리에서 빼고 쥐지 않는다 ----
    def _clean_admit(self, m, leg, leaving: str = "") -> tuple:
        why = self._clean_conflict(m, leg, leaving)
        if why:
            return leg, why
        if self.params.clean_hold_check != ALL or leaving:
            held = self.grants.node_holder
            leg = replace(leg, nodes=tuple(n for n in leg.nodes if held(n) in ("", m.name)))
        return leg, self._clean_take(m, leg)

    # ---- 겹침 검사: 막힌 구역, 남이 쥔 지점, 남의 자리와 base ----
    def _clean_conflict(self, m, leg, leaving: str = "") -> str:
        """leaving: 집으로 피하는 다리가 비켜 주는 운반 로봇. 그 로봇이 청소 로봇이 쥔 지점을
        기다리는 것은 막지 않는다(떠나면 놓는다). 띠와 그 로봇의 base는 다리가 가로지르거나 곧
        벗어나지 않거나 벗어난 뒤 다시 닿으면 막는다. 남이 쥔 지점은 다리가 다가갈 때만 막는다."""
        site, grants, reach = self.site, self.grants, self.params.clean_conflict_reach_m
        for node in leg.nodes:
            zone = site.nodes[node].zone
            if zone is None or site.zones[zone].kind != SHARED:
                return f"{node} is in {zone}, not a shared zone"
            if self._held_against(m, node, leg.points, leaving):
                return f"{node} is held by {grants.node_holder(node)}"
        for other in self._robots.values():
            if other is m or not other.placed or other.health.fault == OUT_OF_SERVICE:
                continue
            if _path_gap((other.x, other.y), leg.points) <= reach:
                return f"{other.name} stands near"
            escape = other.name == leaving
            if escape:
                base = self._base_line(other)
                if len(base) >= 2 and not self._leaves_band(leg.points, base):
                    return f"does not leave {other.name}'s base"
            elif self._base_near(other, leg.points, reach):
                return f"{other.name}'s base passes near"
            # 운반 로봇의 만남 띠(4-6)에 닿거나 그 로봇이 기다리는 지점을 지나는 다리는 보내지 않는다
            wanted = [n for n in self._wanted(other) if n in leg.nodes
                      and not (escape and grants.node_holder(n) == m.name)]
            if wanted:
                return f"{other.name} waits for {wanted}"
            if escape:
                band = self._clean_band(other)
                if band is not None and not self._leaves_band(leg.points, band):
                    return f"does not leave {other.name}'s way"
                continue
            band = self._clean_band(other) if self._band_on_legs() else None
            if band is not None and self._ways_meet(leg.points, band):
                return f"meets {other.name}'s way"
        return ""

    def _band_ahead(self, band, first: int = 1):
        """운반 로봇이 곧 지날 띠: 첫 구간(band[:first + 1]) 전체와, 그 뒤는 로봇에서 clean_conflict_ahead_m 안."""
        if len(band) < 2:
            return list(band)
        out = list(band[:first + 1])
        left = self.params.clean_conflict_ahead_m - sum(math.dist(a, b) for a, b in pairwise(out))
        for a, b in pairwise(band[first:]):
            if left <= 1e-9:
                break
            span = math.dist(a, b)
            if span > left:
                out.append((a[0] + (b[0] - a[0]) * left / span, a[1] + (b[1] - a[1]) * left / span))
                break
            out.append(b)
            left -= span
        return out

    def _leaves_band(self, pts, band) -> bool:
        """띠 안에서 떠나는 다리: 띠를 가로지르지 않고, clean_yield_band_m 안에 띠에서
        clean_conflict_reach_m 밖으로 나가며, 나간 뒤로는 다시 닿지 않는다."""
        reach, step = self.params.clean_conflict_reach_m, self._clean_plan.grid.res
        if len(band) >= 2 and any(segments_cross(a, b, c, d) for a, b in pairwise(pts)
                                  for c, d in pairwise(band)):
            return False
        if len(pts) < 2:
            return _path_gap(pts[0], band) > reach
        walked = 0.0
        for i, (a, b) in enumerate(pairwise(pts)):
            span = math.dist(a, b)
            for n in range(math.ceil(span / step) + 1):
                s = min(n * step, span)
                q = (a[0] + (b[0] - a[0]) * s / span, a[1] + (b[1] - a[1]) * s / span) if span else a
                if walked + s > self.params.clean_yield_band_m + 1e-9:
                    return False
                if _path_gap(q, band) > reach:
                    return not self._ways_meet([q, *pts[i + 1:]], band)
            walked += span
        return False

    def _band_on_legs(self) -> bool:
        """다리와 띠의 만남은 base를 모두 볼 때(clean_base_check all)만 본다. 보내기와 비키기가 같은 기준이다."""
        return self.params.clean_base_check == ALL

    # ---- 만남 판단(4-6): 운반 로봇의 지금 위치 → 목표 노드 → base 노드 → 기다리는 노드를 이은 띠 ----
    def _wanted(self, other) -> list:
        return [n for n in self.grants.waiting().get(other.name, ()) if n in self.site.nodes]

    def _clean_band(self, other, full: bool = False):
        """띠의 중심선 점들. full이면 base 대신 남은 route 전체. 가는 곳이 없는 로봇은 None."""
        way = self._clean_way(other, full)
        return None if way is None else way[0]

    def _clean_way(self, other, full: bool = False):
        """(띠의 중심선 점들, 첫 구간이 끝나는 점의 번호). 가는 곳이 없는 로봇은 None.

        첫 구간은 지금 자리에서 지금 다리 끝까지다. 로봇이 보고한 실제 경로를 쓸 수 있으면 그 경로를 따라가고,
        없으면 곧은 선이다. 그 뒤 다리는 끝점끼리 잇는다.
        """
        site, route, goal = self.site, other.route, other.goal
        wanted = self._wanted(other)
        ends, seen, real = [], set(), []
        if route is not None:
            stop = len(route.edges) if full else route.granted
            edges = list(route.edges[route.done:stop])
            for edge in route.edges[stop:]:
                if getattr(edge, "b", None) not in wanted:
                    break
                edges.append(edge)
            nav = self._nav_way(other)
            if nav is not None and nav[0] - route.done <= len(edges):
                # 지금 nav_goal 조각의 edge들은 실제 경로로 바꾼다
                real = nav[1][1:]
                seen.update(getattr(edge, "b", None) for edge in edges[:nav[0] - route.done])
                edges = edges[nav[0] - route.done:]
            for edge in edges:
                ends.append(tuple(edge.points[-1]))
                seen.add(getattr(edge, "b", None))
        if not ends and goal is not None and goal.end in site.nodes:
            ends.append(site.node_pose(goal.end))
            seen.add(goal.end)
        ends += [site.node_pose(n) for n in wanted if n not in seen]
        if not ends and not real and goal is None:
            return None
        pts, first = [(other.x, other.y)], 1
        for k, p in enumerate([*real, *ends]):
            if math.dist(pts[-1], p) > 1e-9:
                pts.append(p)
            if k == len(real) - 1:
                first = max(1, len(pts) - 1)
        return pts, first

    def _band_reach(self) -> float:
        return self.params.clean_yield_band_m / 2 + self.params.footprint_radius_m

    def _ways_meet(self, pts, band) -> bool:
        """다리와 띠의 만남. 보내기 검사와 같은 거리(clean_conflict_reach_m)로 봐서 보낸 다리가 곧바로 만나지 않는다."""
        reach = self.params.clean_conflict_reach_m
        if len(pts) < 2 or len(band) < 2:
            one, other = (pts, band) if len(pts) == 1 else (band, pts)
            return _path_gap(one[0], other) <= reach
        return any(_segments_gap(a, b, c, d) <= reach
                   for a, b in pairwise(pts) for c, d in pairwise(band))

    def _clean_meeting(self, m, job):
        """만난 운반 로봇과 까닭. 기다리는 지점을 쥠, 서 있으면 띠 안의 자리, 달리면 남은 다리, 다가오는 운반 로봇."""
        here, p = (m.x, m.y), self.params
        held = set(self.grants.nodes_of(m.name))
        moving = job.goal_id is not None
        rest = self._clean_rest(m, job) if moving and self._band_on_legs() else []
        # 규칙 2로 이어 가는 줄이면 그 상대 말고 다른 만남도 찾는다(앞 로봇이 뒤 로봇을 가리지 않게)
        keeping = job.keep_goal is not None and job.goal_id == job.keep_goal
        met, why, more = None, "", None
        for other in self._robots.values():
            if (other is m or other.name in self._cleaners or not other.placed
                    or other.health.fault == OUT_OF_SERVICE):
                continue
            # 다가옴은 운반 로봇이 움직인 것만 본다: 지난 자리와 지금 자리를 청소 로봇의 지금 자리에서 잰다
            spot, now = (other.x, other.y), self._clock()
            gap = math.dist(here, spot)
            seen_at, before = job.gaps_seen.get(other.name, (None, None))
            job.gaps_seen[other.name] = (now, spot)
            last = None
            if seen_at is not None and now - seen_at <= 2 * p.move_retry_wait_s:
                last = math.dist(here, before)  # 오래된 자리는 쓰지 않는다
            if met is not None and (not keeping or more is not None):
                continue
            if self._parked_by_hold(m, job, other):
                continue  # 규칙 2: 쥔 지점 앞에 서서 기다리는 운반 로봇은 만남으로 보지 않는다
            wanted = [n for n in self._wanted(other) if n in held]
            band = self._clean_band(other)
            hit = ""
            if wanted:
                hit = f"{other.name} waits for {wanted} it holds"
            elif not moving and band is not None and _path_gap(here, band) <= self._band_reach():
                hit = f"stands in {other.name}'s way"
            elif band is not None and len(rest) >= 2 and self._ways_meet(rest, band):
                hit = f"its way meets {other.name}'s way"
            elif (other.goal is not None and last is not None
                  and gap <= p.clean_yield_near_m and gap < last - 1e-3):
                # 서 있을 때도 본다: 다가오는 동안 새 다리를 보내지 않고 기다린다
                hit = f"{other.name} closes in ({gap:.2f} m)"
            if not hit:
                continue
            if met is None:
                met, why = other, hit
            if keeping and other.name != job.keep_for and more is None:
                more = (other, hit)
        return more if more is not None else (met, why)

    def _clean_rest(self, m, job) -> list:
        """지금 다리에서 아직 가지 않은 꺾은선(지금 위치부터)."""
        here = (m.x, m.y)
        pts = job.leg.points if job.leg is not None else ()
        if len(pts) < 2:
            return [here]
        i = min(range(len(pts) - 1), key=lambda j: point_segment_distance(here, pts[j], pts[j + 1]))
        return [here, *pts[i + 1:]]

    # ---- 비키기(4-6): 만나면 줄을 거두고 진행점을 남긴 뒤 띠 밖으로 비킨다 ----
    def _clean_watch_meeting(self, m, job, now: float) -> bool:
        """만나서 비키기를 했거나 비키는 중이면 True."""
        if job.stage not in (LINES, BACK, EDGE):
            return False
        going_out = (job.leg is not None and job.leg.kind in (YIELD, EDGE_BACK, BOX_BACK)
                     and job.goal_id is not None)
        changed = self._yield_end_in_the_way(job) if going_out else None
        if changed is not None:
            # 집으로 가는 중에 보낸 비키기 다리도 거둔다. 그 뒤는 집으로 가기 쪽이 다시 정한다
            end = job.leg.points[-1]
            self._clean_cancel(m, job)
            self._event("INFO", "CLEAN_YIELD", f"gives up the way to ({end[0]:.3f}, {end[1]:.3f}) "
                        f"for {changed.name}: its way changed, that point is in it", m.name)
        if job.homing:
            return False
        if going_out and changed is None:
            return True
        other, why = self._clean_meeting(m, job)
        if other is None:
            job.dead_mark = job.dead_since = None
            # 비켜 준 로봇의 남은 길에서 벗어났을 때만 만남 시계를 지운다(선 채 만남과 같은 기준)
            last = self._robots.get(job.yield_for)
            if last is None or self._clear_of(m, last):
                job.yield_for, job.yield_since, job.tuck_for = "", None, ""
                job.yield_way = None
            return False
        self._clean_make_way(m, other, why)
        return True

    def _clean_make_way(self, m, other, why: str) -> bool:
        """청소 로봇 m을 운반 로봇 other의 길에서 비키게 한다. 비켰거나 비키러 가면 True."""
        job, now, p = self._cleaners[m.name], self._clock(), self.params
        if not self.running or not m.available or m.mode_wait or self._localizing(m):
            return False  # 모드가 맞기 전 청소 로봇에는 비킬 goal도 내지 않는다 (RQ-F2)
        if job.stage not in (LINES, BACK, EDGE):
            return False
        if (job.leg is not None and job.leg.kind in (YIELD, EDGE_BACK, BOX_BACK)
                and job.goal_id is not None):
            return True
        if job.homing:
            return job.goal_id is not None or self._clean_yield_on_the_way_home(m, job, other, why)
        keep = p.clean_keep_line
        if keep:
            # 규칙 2: 교착 감시, 이어 가는 줄은 거두지 않음, 선 채로는 clean_retry_s마다 다시 봄
            if self._clean_deadlock(m, job, other, why, now):
                return True
            if (job.goal_id is not None and job.goal_id == job.keep_goal
                    and job.keep_for == other.name):
                return True
            if job.goal_id is None and now < job.hold_until and job.hold_for == other.name:
                return True
        # 붙어 서서 기다리는 것은 옆으로 지나갈 로봇에게만이다. 쥔 지점을 기다리는 로봇에게는 비킨다
        at_spot = self._tucked(m, job)
        tucked = at_spot and not set(self._wanted(other)) & set(self.grants.nodes_of(m.name))
        if job.yield_since is None or (job.yield_for != other.name and not tucked):
            # 붙어 선 동안에는 만나는 로봇이 바뀌어도 시계를 잇는다
            job.yield_for, job.yield_since = other.name, now
        elif now - job.yield_since >= (p.clean_tuck_wait_s if tucked else p.clean_yield_wait_s):
            if self._met_on_a_changed_way(m, job, other):
                # 비킨 길에서는 벗어났고 바뀐 길에서 다시 만났다: 집으로 가지 않고 시계를 새로 잰다
                job.yield_since, why = now, f"{why}, its way changed"
                job.yield_way = (other.name, tuple(self._clean_band(other, full=True) or ()))
            elif keep:
                # 규칙 2: 집으로 가지 않고 다시 비키거나 줄을 잇거나 선다(오래 막히면 교착 감시가 맡는다)
                job.yield_since = now
            else:
                return self._clean_go_home(m, job, f"{other.name} still meets it "
                                           f"{now - job.yield_since:.0f} s after yielding ({why})",
                                           other.name)
        if tucked:
            return True
        clear = self._clear_of(m, other)
        if job.goal_id is None and clear:
            return True
        line = job.leg.line if job.leg is not None and job.leg.kind == LINE else -1
        if job.goal_id is not None:
            self._clean_cancel(m, job)
        self._clean_requeue(m, job)
        job.yields += 1
        job.yield_way = (other.name, tuple(self._clean_band(other, full=True) or ()))
        if clear:
            self._event("INFO", "CLEAN_YIELD", f"stops for {other.name}: {why}", m.name)
            return True
        # 가장자리 선 위면 지나온 선을 따라 재연결 점까지 먼저 후진한다
        if self._clean_edge_off(m, job, now, f" for {other.name}: {why}"):
            return True
        # 좁은 통로에서는 한쪽 면으로 붙어 서서 옆으로 지나가게 한다. 붙어 선 자리를 내줄 때는 다시 붙지 않는다
        if not at_spot and self._clean_tuck(m, job, other, why, line):
            return True
        # 먼저 몸 방향 그대로 후진해 빠지고, 안 되면 비킬 점으로 간다
        leg = self._clean_backup_leg(m, other)
        if leg is not None and self._clean_take(m, leg):
            leg = None
        how = "backs up" if leg is not None else "goes"
        if leg is None:
            leg = self._clean_yield_leg(m, other)
        refusal = "no place out of its way" if leg is None else self._clean_take(m, leg)
        if refusal and keep:
            return self._clean_keep_or_hold(m, job, other, line, why, refusal)
        if refusal:
            return self._clean_go_home(m, job, f"cannot yield to {other.name}: {refusal}",
                                       other.name)
        end = leg.points[-1]
        self._event("INFO", "CLEAN_YIELD", f"{how} for {other.name} to ({end[0]:.3f}, "
                    f"{end[1]:.3f}): {why}", m.name)
        self._clean_send(m, job, leg)
        job.away_from = other.name
        return True

    # ---- 규칙 2(좁은 곳): 비킬 자리가 없으면 지금 줄을 이어 가거나, 운반 로봇 길의 지점을 쥐어 그 앞에 세운다 ----
    def _clean_keep_or_hold(self, m, job, other, line: int, why: str, refusal: str) -> bool:
        """지금 줄이 운반 로봇에서 멀어지며 그 길 밖에서 끝나면 그 줄을 이어 간다. 아니면 그 로봇 길에서 청소 로봇에
        가까이 오기 전 구간의 지점을 쥐어 구역 예약으로 그 앞에 세우고 선다. 쥘 지점도 없으면 main처럼 집으로 간다."""
        k = line if line >= 0 else job.hold_line
        leg, no = None, "not on a line"
        if k >= 0 and job.queue and job.queue[0] == k:
            leg = self._line_leg(m, job, k)
            no = ("the joined path is not clear" if leg is None
                  else self._keep_refusal(m, leg, other))
            if not no:
                # 집으로 피하는 다리와 같은 겹침 검사 뒤 쥔다
                leg, no = self._clean_admit(m, leg, other.name)
        if not no:
            # 이어 가는 줄이 그 지점을 지날 수 있다: 바로 놓지 않고 줄의 다른 지점처럼 _clean_release가 놓는다
            self._clean_hold_drop(m, job, f"keeps line {k}, lets go with the line", release=False)
            job.queue.pop(0)
            job.wait_line = job.wait_since = None
            job.hold_line = -1
            self._event("INFO", "CLEAN_KEEP_LINE", f"keeps line {k} to leave {other.name}'s way: "
                        f"{why}", m.name)
            self._clean_send(m, job, leg)
            job.keep_goal, job.keep_for = job.goal_id, other.name
            return True
        node, none = self._hold_point(m, other)
        now = self._clock()
        if node and (node != job.hold_node or other.name != job.hold_for):
            self._clean_hold_drop(m, job, f"holds {node} for {other.name} instead")
            if self.grants.take(m.name, (), [node]):
                job.hold_node, job.hold_since = node, now
                job.hold_mark, job.hold_moved = ((m.x, m.y), (other.x, other.y)), False
                job.hold_route = other.route
                self._event("INFO", "CLEAN_HOLD", f"holds {node} so {other.name} waits before it: "
                            f"{why} ({refusal}; {no})", m.name)
            else:
                self.grants.stop_waiting(m.name)
                node, none = "", f"cannot take {node}"
        if not node:
            self._clean_hold_drop(m, job, f"no point to hold for {other.name}")
            return self._clean_go_home(
                m, job, f"cannot yield to {other.name}: {refusal}; {no}; {none}", other.name)
        job.hold_line, job.hold_for = k, other.name
        job.hold_until = now + self.params.clean_retry_s
        return True

    def _hold_point(self, m, other) -> tuple[str, str]:
        """운반 로봇 other의 남은 경로에서 청소 로봇에 띠 거리 안으로 처음 들어오는 edge를 찾고, 그 edge가 든 구간
        (운반 로봇이 한 번에 받는 묶음)에서 청소 로봇이 쥘 수 있는 지점 가운데 청소 로봇에 가장 가까운 것.
        그 구간을 못 받으면 운반 로봇은 앞 구간 끝(띠 밖)에서 기다린다. (지점, 못 고른 까닭)."""
        route, site = other.route, self.site
        if route is None:
            return "", f"{other.name} has no route"
        here = (m.x, m.y)
        if math.dist((other.x, other.y), here) <= self._band_reach():
            return "", f"{other.name} is already near"
        first = self._near_edge(m, other)
        if first is None:
            return "", f"{other.name}'s route does not pass near"
        if first < route.granted:
            return "", f"{other.name} already holds the way past it"
        start = route.granted
        while (end := stretch_end(site, route.edges, start)) <= first:
            start = end
        free = [edge.b for edge in route.edges[start:end] if self._holdable(m, edge.b)]
        if not free:
            return "", f"no free shared point before it on {other.name}'s way"
        return min(free, key=lambda n: math.dist(here, site.node_pose(n))), ""

    def _clean_foresee(self, other, route, end: int | None = None) -> str:
        """규칙 2 미리 보기: 운반 로봇 other가 route의 다음 구간(route.granted부터)을 받기 직전에 부른다. 그 구간이
        다리를 가는 청소 로봇 곁을 지나고 청소 로봇이 비킬 자리가 없으면, 청소 로봇이 그 구간의 지점을 먼저 쥐어
        운반 로봇을 그 앞에 세운다(만난 뒤에는 이미 받은 구간이라 쥘 수 없다). 청소 로봇은 하던 일을 잇는다.
        이미 그 운반 로봇 때문에 지점을 쥐었는데 그 지점을 비켜 청소 로봇 곁을 지나는 구간이면 받지 못하게
        그 지점을 낸다(그 지점을 기다리는 것으로 적는다). end: _take가 합쳐 받는 구간의 끝."""
        if not self.params.clean_keep_line or other.name in self._cleaners:
            return ""
        now, reach = self._clock(), self._band_reach()
        for name, job in self._cleaners.items():
            m = self._robots.get(name)
            if m is None or not m.placed:
                continue
            first = self._near_edge(m, other, route)
            if end is None:
                end = stretch_end(self.site, route.edges, route.granted)
            passes = (first is not None and route.granted <= first < end
                      and math.dist((m.x, m.y), (other.x, other.y)) > reach)
            if job.hold_node and job.hold_for == other.name:
                if passes and job.hold_node not in [e.b for e in route.edges[route.granted:end]]:
                    self.grants.note_waiting(other.name, [job.hold_node])
                    return job.hold_node
                continue
            # 다리를 가는 중에만 미리 쥔다(서서 기다리는 중이면 서로 기다리게 될 수 있다)
            if (not passes or job.hold_node or job.homing or job.goal_id is None
                    or job.stage not in (LINES, EDGE) or not self.running or not m.available
                    or self._localizing(m)):
                continue
            if job.leg is not None and job.leg.kind in (YIELD, EDGE_BACK, BOX_BACK):
                continue
            key = (other.name, route.goal, route.granted, first)
            seen = job.foresee_seen
            if now < seen.get(key, 0.0):
                continue
            # 받으려는 경로로 본다. 지금 달리는 조각의 실제 경로(plan)는 그 경로와 맞지 않으므로 쓰지 않는다
            old = other.route, other.plan
            other.route, other.plan = route, None
            try:
                place = (self._clean_backup_leg(m, other) is not None
                         or self._clean_yield_leg(m, other) is not None)
                node = "" if place else self._hold_point(m, other)[0]
            finally:
                other.route, other.plan = old
            if place:
                # 비킬 자리가 있으면 main처럼 만난 뒤 비킨다. 이 판단만 clean_retry_s 동안 다시 하지 않는다
                seen.clear()
                seen[key] = now + self.params.clean_retry_s
                continue
            if not node:
                continue
            if not self.grants.take(m.name, (), [node]):
                self.grants.stop_waiting(m.name)
                continue
            job.hold_node, job.hold_for, job.hold_since = node, other.name, now
            job.hold_mark, job.hold_moved = ((m.x, m.y), (other.x, other.y)), False
            job.hold_route = route
            self._event("INFO", "CLEAN_HOLD", f"holds {node} so {other.name} waits before it: "
                        f"its next stretch passes it (no place out of its way)", m.name)
        return ""

    def _near_edge(self, m, other, route=None):
        """운반 로봇의 남은 경로(지금 자리부터 edge 꺾은선)에서 청소 로봇에 띠 거리 안으로 처음 들어오는 edge 번호.
        route를 주면 그 경로로 본다(아직 받지 않은 새 경로)."""
        route = other.route if route is None else route
        here, reach = (m.x, m.y), self._band_reach()
        if route is None:
            return None
        prev = (other.x, other.y)
        for j in range(route.done, len(route.edges)):
            pts = route.edges[j].points
            if _path_gap(here, [prev, *pts[1:]] if j == route.done else pts) <= reach:
                return j
            prev = tuple(pts[-1])
        return None

    def _holdable(self, m, node: str) -> bool:
        spec = self.site.nodes.get(node)
        if spec is None or spec.zone is None or self.site.zones[spec.zone].kind != SHARED:
            return False
        return self.grants.node_holder(node) in ("", m.name)

    def _parked_by_hold(self, m, job, other) -> bool:
        """규칙 2로 쥔 지점을 기다리며 받은 구간을 다 쓰고 띠 거리 밖에 서 있는 운반 로봇인가.
        아직 앞 구간을 달리거나 가까워지면 다시 만남이다."""
        route = other.route
        return (bool(job.hold_node) and other.name == job.hold_for
                and job.hold_node in self._wanted(other)
                and (route is None or route.done >= route.granted)
                and math.dist((m.x, m.y), (other.x, other.y)) > self._band_reach())

    def _clean_hold_watch(self, m, job, now: float) -> bool:
        """쥔 지점: 청소 로봇이 그 운반 로봇의 길에서 벗어나거나 그 로봇이 그 지점을 더는 지나지 않으면 놓는다
        (집으로 가는 중에도 같다, 그때는 clean_deadlock_s 뒤 놓는다). 교착 감시: clean_deadlock_s 넘게 그 로봇을
        세운 채 길에서 못 벗어나면 쥔 채 집으로 간다(집으로 갔으면 True)."""
        node = job.hold_node
        if not node:
            return False
        other = self._robots.get(job.hold_for)
        why = ""
        if job.stage == HOME:
            why = "at home"
        elif self.grants.node_holder(node) != m.name:
            why = "no longer held"
        else:
            route = None if other is None else other.route
            if route is None and other is not None and node in self._wanted(other):
                route = job.hold_route  # 새 경로를 아직 못 받고 그 지점을 기다린다
            if route is None or node not in route.nodes_left():
                why = f"{job.hold_for} no longer passes it"
            elif self._near_edge(m, other, route) is None:
                why = f"out of {other.name}'s way"
        if why:
            self._clean_hold_drop(m, job, why)
            return False
        if job.homing:
            # 이미 집으로 가는 중: 길에서 벗어나면 위에서 놓는다. 집 다리를 못 보내 갇혀도 끝없이 세우지 않는다
            if job.hold_home is None:
                job.hold_home = now
            if now - job.hold_home >= self.params.clean_deadlock_s:
                self._clean_hold_drop(m, job, f"still in its way {now - job.hold_home:.0f} s "
                                      "after going home")
            return False
        here, there = job.hold_mark
        if (math.dist(here, (m.x, m.y)) > DEADLOCK_MOVE_M
                or math.dist(there, (other.x, other.y)) > DEADLOCK_MOVE_M):
            job.hold_moved = True
        held = now - job.hold_since
        if held < self.params.clean_deadlock_s:
            return False
        name = other.name
        if not job.hold_moved:
            # 교착 감시(기준 문서와 같은 정의): 두 로봇 모두 clean_deadlock_s 동안 움직이지 않았다
            self._event("WARN", "CLEAN_DEADLOCK", f"{name} and it stood still {held:.0f} s "
                        "while meeting, goes home", m.name)
            why = f"deadlock with {name} (held {node})"
        else:
            # 움직였지만 그 로봇의 길에서 못 벗어났다: 더 세우지 않고 main처럼 집으로 간다
            why = f"held {node} for {name} {held:.0f} s and is still in its way"
        # 집으로 가는 동안에도 그 길에서 벗어날 때까지 쥔다(위에서 놓는다)
        self._clean_go_home(m, job, why, name)
        return True

    def _clean_hold_drop(self, m, job, why: str, release: bool = True) -> None:
        """규칙 2로 쥔 지점을 놓는다. 지금 다리가 쓰는 지점이거나 release가 거짓이면 다리 끝에서 놓는다."""
        node, name = job.hold_node, job.hold_for
        if not node:
            return
        job.hold_node, job.hold_since, job.hold_mark, job.hold_moved = "", None, None, False
        job.hold_home, job.hold_route = None, None
        if self.grants.node_holder(node) != m.name:
            return
        if release and not (job.goal_id is not None and job.leg is not None
                            and node in job.leg.nodes):
            self.grants.release_node(m.name, node)
            job.entered.discard(node)
        self._event("INFO", "CLEAN_HOLD_END", f"lets go of {node} for {name}: {why}", m.name)

    def _keep_refusal(self, m, leg, other) -> str:
        """_clean_admit 앞에 더 보는 까닭: 공유 구역 밖, 남이 쥔 지점, 그 운반 로봇에게 다가감, 그 길 안에서 끝남."""
        pts = leg.points
        if self._clean_off_floor(leg):
            return "the line leaves the shared floor"
        for node in leg.nodes:
            if self._held_against(m, node, pts, ""):
                return f"{node} is held by {self.grants.node_holder(node)}"
        here, pos = (m.x, m.y), (other.x, other.y)
        if _path_gap(pos, pts) < math.dist(here, pos) - 1e-6:
            return f"the line closes in on {other.name}"
        band = self._clean_band(other, full=True)
        if band is not None and _path_gap(pts[-1], band) <= self._band_reach():
            return f"the line ends in {other.name}'s way"
        return ""

    def _clean_deadlock(self, m, job, other, why: str, now: float) -> bool:
        """교착 감시: 만난 채 두 로봇이 clean_deadlock_s 서 있으면 CLEAN_DEADLOCK을 내고 집으로 간다(옛 동작)."""
        here, there = (m.x, m.y), (other.x, other.y)
        mark = job.dead_mark
        if (mark is None or mark[0] != other.name or math.dist(mark[1], here) > DEADLOCK_MOVE_M
                or math.dist(mark[2], there) > DEADLOCK_MOVE_M):
            job.dead_mark, job.dead_since = (other.name, here, there), now
            return False
        stood = now - job.dead_since
        if stood < self.params.clean_deadlock_s:
            return False
        job.dead_mark = job.dead_since = None
        self._event("WARN", "CLEAN_DEADLOCK", f"{other.name} and it stood still {stood:.0f} s "
                    "while meeting, goes home", m.name)
        self._clean_go_home(m, job, f"deadlock with {other.name} ({why})", other.name)
        return True

    # ---- 경로가 바뀐 만남: 보고받은 경로로 띠를 그릴 때만 본다 ----
    def _yield_end_in_the_way(self, job):
        """비키러 가는 끝 자리가 그 운반 로봇의 지금 띠 안이면 그 로봇. 아니면 None(붙어 서기 · 후진 다리는 보지 않는다)."""
        leg = job.leg
        if (not self.params.clean_band_from_plan or leg.kind != YIELD
                or leg.target in (TUCK, BACKUP)):
            return None
        other = self._robots.get(job.away_from)
        band = self._clean_band(other, full=True) if other is not None else None
        if band is None or _path_gap(leg.points[-1], band) > self._band_reach():
            return None
        return other

    def _met_on_a_changed_way(self, m, job, other) -> bool:
        """마지막으로 비키기를 정한 때의 띠에서는 벗어났는데 지금 띠 안에 서 있는가."""
        if not self.params.clean_band_from_plan or job.yield_way is None:
            return False
        name, old = job.yield_way
        band = self._clean_band(other, full=True)
        if name != other.name or not old or band is None:
            return False
        here, reach = (m.x, m.y), self._band_reach()
        return _path_gap(here, old) > reach and _path_gap(here, band) <= reach

    # ---- 붙어 서기: 좁은 통로에서 한쪽 면으로 붙어 운반 로봇의 Nav2가 옆으로 지나가게 한다 ----
    def _tucked(self, m, job) -> bool:
        """붙어 설 자리 둘레에 서 있는가(다리가 끝났다)."""
        return (job.tuck is not None and job.goal_id is None
                and math.dist((m.x, m.y), job.tuck.spot) <= self.params.arrival_tolerance_m)

    def _clean_tuck(self, m, job, other, why: str, line: int) -> bool:
        """붙어 서러 가면 True. 같은 운반 로봇에게는 한 번만 붙는다(못 가면 원래 비키기로)."""
        found = None if job.tuck_for == other.name else self._clean_tuck_leg(m, other)
        if found is None or self._clean_take(m, found[0]):
            return False
        leg, spot = found
        rejoin = self._tuck_rejoin(m, job, spot, line)
        self._clean_send(m, job, leg)
        job.tuck, job.tuck_rejoin, job.tuck_for = spot, rejoin, other.name
        self._event("INFO", "CLEAN_YIELD", f"tucks in for {other.name} at ({spot.spot[0]:.3f}, "
                    f"{spot.spot[1]:.3f}), {spot.rows} rows left beside: {why}", m.name)
        return True

    def _clean_tuck_leg(self, m, other):
        """통로의 좌표가 큰 쪽 면에 붙어 통로와 나란히 서는 다리와 설 자리. 없으면 None."""
        plan, p, site = self._clean_plan, self.params, self.site
        if p.clean_tuck_rows <= 0:
            return None
        here, pos = (m.x, m.y), (other.x, other.y)
        mine = set(self.grants.nodes_of(m.name))
        rest = [o for o in self._robots.values() if o is not m and o is not other and o.placed]
        # 운반 로봇이 기다리거나 앞으로 지날 지점
        route = other.route
        coming = set(self._wanted(other)) | {
            getattr(edge, "b", None) for edge in (route.edges[route.done:] if route else ())}
        along_x = abs(math.cos(m.yaw)) >= abs(math.sin(m.yaw))
        for axis in ((0, 1) if along_x else (1, 0)):
            spot = tuck.plan(plan.solids, plan.grid.box, here, m.yaw, axis,
                             clear=p.clean_tuck_clear_m, radius=plan.params.robot_radius_m,
                             rows=p.clean_tuck_rows)
            if spot is None:
                continue
            pts = list(spot.path)
            # 가는 길이 운반 로봇이나 다른 로봇에 가까우면 쓰지 않는다
            if (_path_gap(pos, pts) <= p.clean_yield_near_m
                    or any(_path_gap((o.x, o.y), pts) <= p.clean_conflict_reach_m for o in rest)):
                continue
            leg = self._leg(YIELD, TUCK, pts, spot.yaw)
            # 운반 로봇이 지날 지점 둘레에 서면 그 지점을 쥔 채 길을 막는다
            if self._clean_off_floor(leg) or coming & set(leg.nodes):
                continue
            # 막다른 자리의 입구처럼 붙어 선 뒤에도 놓지 못할 지점을 기다리면 붙어도 길이 열리지 않는다
            if any(plan.shut_in(spot.spot, site.node_pose(n), p.clean_reach_m)
                   for n in coming & mine):
                continue
            # 선 몸에서 운반 로봇 쪽으로 찍히는 띠가 그 로봇이 갈 지점을 덮으면 계획이 닿지 못한다
            if any(tuck.lane_shuts(spot.spot, spot.yaw, pos, p.clean_tuck_lane_m, site.node_pose(n))
                   for n in coming if n):
                continue
            held = [(n, self.grants.node_holder(n)) for n in leg.nodes]
            if any(h not in ("", m.name)
                   and _path_gap(site.node_pose(n), pts) < math.dist(site.node_pose(n), here) - 1e-6
                   for n, h in held):
                continue
            return replace(leg, nodes=tuple(n for n, h in held if h in ("", m.name))), spot
        return None

    def _tuck_rejoin(self, m, job, spot, k: int):
        """붙기 전에 가던 줄 k로 돌아갈 계획 (k, 진행점, 복귀점, 복귀점까지 거리, 지나갈 길).
        줄 위에서 줄 방향으로 붙는 것이 아니면 None(줄은 진행점부터 그대로 다시 간다)."""
        if k < 0 or not job.queue or job.queue[0] != k:
            return None
        seg = job.segs[k]
        a, u, span = self._axis(seg)
        along = u[0] * math.cos(spot.yaw) + u[1] * math.sin(spot.yaw)
        if math.dist((m.x, m.y), a) > self.params.arrival_tolerance_m / 2 or along < 0.99:
            return None
        s_back = min(max(self._along(a, u, spot.back), 0.0), span)
        back = (a[0] + u[0] * s_back, a[1] + u[1] * s_back)
        return k, seg, back, s_back, [*spot.path, back]

    def _tuck_arrived(self, m, job) -> None:
        """붙어 설 자리에 닿았다: 가던 줄을 복귀점부터로 줄이고, 건너뛰는 구간에서 덜 닦인 곳을 빈틈으로 남긴다."""
        rejoin, job.tuck_rejoin = job.tuck_rejoin, None
        if rejoin is None or job.tuck is None:
            return
        k, seg, back, s_back, trail = rejoin
        # 가는 동안 그 줄이 바뀌었으면 그대로 둔다
        if not job.queue or job.queue[0] != k or k >= len(job.segs) or job.segs[k] != seg:
            return
        self._clean_note_gaps(m, job, k, Detour(k, seg[0], back, 0.0, s_back, trail=trail))
        job.segs[k] = (back, seg[1])
        job.tuck_line = k

    @staticmethod
    def _tuck_drop(job) -> None:
        """가다 만 붙기는 붙어 선 것이 아니다."""
        job.tuck, job.tuck_line, job.tuck_rejoin = None, -1, None

    def _clean_yield_on_the_way_home(self, m, job, other, why: str) -> bool:
        """집으로 가는 길이 막혀 선 동안에도 그 운반 로봇의 길 위면 비킬 점을 clean_retry_s마다 다시 찾는다."""
        now = self._clock()
        if now < job.yield_try_at or self._clear_of(m, other):
            return False
        job.yield_try_at = now + self.params.clean_retry_s
        return self._clean_yield_home_now(m, job, other, why)

    def _clean_yield_home_now(self, m, job, other, why: str) -> bool:
        """집으로 가다 선 자리에서 그 운반 로봇에게 비킬 다리를 찾아 보낸다. 보냈으면 True."""
        if self._clear_of(m, other):
            return False
        leg = self._clean_yield_leg(m, other)
        if leg is None or self._clean_take(m, leg):
            return False
        job.yields += 1
        end = leg.points[-1]
        self._event("INFO", "CLEAN_YIELD", f"for {other.name} to ({end[0]:.3f}, {end[1]:.3f}) "
                    f"on the way home: {why}", m.name)
        self._clean_send(m, job, leg)
        job.away_from = other.name
        return True

    def _clear_of(self, m, other) -> bool:
        """지금 자리가 그 로봇의 띠 밖이고 그 로봇이 기다리는 지점을 쥐지 않았는가."""
        here = (m.x, m.y)
        band = self._clean_band(other, full=True) or [(other.x, other.y)]
        if _path_gap(here, band) <= self._band_reach():
            return False
        return not set(self._wanted(other)) & set(self.grants.nodes_of(m.name))

    def _clean_idle_meeting(self, m, job) -> None:
        """보낼 다리가 없어 선 청소 로봇이 운반 로봇의 남은 길 위에 있으면 미리 비킨다."""
        if job.stage not in (LINES, BACK, EDGE):
            return
        here, reach = (m.x, m.y), self._band_reach()
        others = [o for o in self._robots.values()
                  if o is not m and o.name not in self._cleaners and o.placed
                  and o.health.fault != OUT_OF_SERVICE]
        # 집으로 가다 선 채 쥔 지점을, 경로를 아직 못 받은 로봇이 기다리면 그 로봇에게 비킨다(서로 기다림 방지).
        # 시도 간격은 따로 세고(아래 띠로 보는 시도를 미루지 않는다), 한 번에 기다리는 로봇을 모두 본다
        now = self._clock()
        if (job.homing and now >= job.held_try_at and self.running and m.available
                and not self._localizing(m)):
            held = set(self.grants.nodes_of(m.name))
            waiting = [(o, [n for n in self._wanted(o) if n in held]) for o in others
                       if o.route is None]
            waiting = [(o, wanted) for o, wanted in waiting if wanted]
            if waiting:
                job.held_try_at = now + self.params.clean_retry_s
            for other, wanted in waiting:
                if self._clean_yield_home_now(m, job, other,
                                              f"{other.name} waits for {wanted} it holds"):
                    return
        for other in others:
            if other.route is None:
                continue
            band = self._clean_band(other, full=True)
            if band is not None and _path_gap(here, band) <= reach:
                self._clean_make_way(m, other, f"waits on {other.name}'s way to "
                                     f"{other.route.goal}")
                return

    def _clean_yield_leg(self, m, other):
        """청소 격자에서 띠와 떨어진, 가는 길이 가장 짧은 점까지 A* 다리. 운반 로봇 앞을 가로지르면 쓰지 않는다."""
        plan, p, site = self._clean_plan, self.params, self.site
        here, pos = (m.x, m.y), (other.x, other.y)
        band = self._clean_band(other, full=True) or [pos]
        way = self._clean_way(other, full=True)
        # 실제 경로로 그린 띠는 첫 구간이 여러 점이다
        first = way[1] if way is not None and way[0] == band else 1
        reach = self._band_reach()
        ahead = self._band_ahead(band) if first == 1 else self._band_ahead(band, first)
        # 가까운 순서는 곧은 거리가 아니라 청소 격자 위로 가는 거리다(진열대 건너편은 멀다)
        steps = plan.steps(here)
        js, iz = plan.free.nonzero()
        ranked = sorted((float(steps[j, i]), math.dist(here, q), q) for j, i in zip(js, iz)
                        if math.isfinite(steps[j, i])
                        for q in [(float(plan.grid.xs[i]), float(plan.grid.ys[j]))])
        spots = [q for _, _, q in ranked]
        rest = [o for o in self._robots.values() if o is not m and o is not other and o.placed]
        body, start_gap = 2 * p.footprint_radius_m, math.dist(here, pos)
        tries = 0
        for spot in spots:
            if _path_gap(spot, band) <= reach + p.clean_yield_margin_m or any(
                    math.dist(spot, (o.x, o.y)) <= p.clean_conflict_reach_m for o in rest):
                continue
            # 지점을 못 쥐는 거리에서 그 지점의 띠 안에 서면, 그 지점을 쥐고 오는 로봇에게 길이 막힌다
            if self._beside_unheld_node(spot, reach):
                continue
            tries += 1
            if tries > YIELD_TRIES:
                return None
            try:
                sent, checked = plan.way(here, spot, self._box_away(self._cleaners[m.name]))
            except ValueError:
                continue
            if len(sent) < 2 or not plan.clear(checked):
                continue
            # 꺾인 운반 로봇 길은 첫 구간 뒤도 곧 지난다
            if len(ahead) >= 2 and any(segments_cross(a, b, c, d) for a, b in pairwise(sent)
                                       for c, d in pairwise(ahead)):
                continue
            if min(point_segment_distance(pos, a, b)
                   for a, b in pairwise(sent)) < min(body, start_gap) - 1e-6:
                continue
            if any(_path_gap((o.x, o.y), sent) <= p.clean_conflict_reach_m for o in rest):
                continue
            leg = self._leg(YIELD, "clean_yield", sent, None)
            if any(site.nodes[n].zone is None or site.zones[site.nodes[n].zone].kind != SHARED
                   for n in leg.nodes):
                continue
            # 남이 쥔 지점은 경로가 지금 자리보다 그 지점에 다가가면 막는다. 다만 비켜 주는
            # 그 로봇이 쥔 지점은 그 로봇이 지점에서 clean_conflict_ahead_m 밖이면 쥐지 않고 지난다
            held = [(n, self.grants.node_holder(n)) for n in leg.nodes]
            if any(h not in ("", m.name)
                   and (h != other.name or self._near_its_node(h, n))
                   and _path_gap(site.node_pose(n), sent) < math.dist(site.node_pose(n), here) - 1e-6
                   for n, h in held):
                continue
            return replace(leg, nodes=tuple(n for n, h in held if h in ("", m.name)))
        return None

    def _beside_unheld_node(self, spot, reach: float) -> bool:
        """자리가 공유 구역 지점에서 clean_reach_m 밖(쥐지 못함)이면서 띠 반폭 reach 안인가."""
        site, hold = self.site, self.params.clean_reach_m
        return any(node.zone is not None and site.zones[node.zone].kind == SHARED
                   and hold < math.dist(site.node_pose(name), spot) <= reach
                   for name, node in site.nodes.items())

    def _clean_backup_leg(self, m, other):
        """몸 방향 그대로 clean_backup_max_m 안에서 띠 밖(여유 포함)까지 후진하는 다리. 못 하면 None."""
        plan, p, site = self._clean_plan, self.params, self.site
        here, pos = (m.x, m.y), (other.x, other.y)
        band = self._clean_band(other, full=True) or [pos]
        need = self._band_reach() + p.clean_yield_margin_m
        back = (-math.cos(m.yaw), -math.sin(m.yaw))
        rest = [o for o in self._robots.values() if o is not m and o is not other and o.placed]
        step = plan.grid.res
        for n in range(1, math.floor(p.clean_backup_max_m / step + 1e-9) + 1):
            end = (here[0] + back[0] * n * step, here[1] + back[1] * n * step)
            if _path_gap(end, band) <= need:
                continue
            # 뒤가 막혔거나, 운반 로봇에 지금보다 다가가거나, 띠를 가로지르면 더 가도 같다
            if (not plan.clear([here, end])
                    or point_segment_distance(pos, here, end) < math.dist(here, pos) - 1e-6
                    or any(segments_cross(here, end, a, b) for a, b in pairwise(band))
                    or any(_path_gap((o.x, o.y), [here, end]) <= p.clean_conflict_reach_m
                           for o in rest)):
                return None
            leg = self._leg(YIELD, BACKUP, [here, end], None)
            if self._clean_off_floor(leg):
                return None
            held = [(n, self.grants.node_holder(n)) for n in leg.nodes]
            if any(h not in ("", m.name)
                   and _path_gap(site.node_pose(n), [here, end])
                   < math.dist(site.node_pose(n), here) - 1e-6 for n, h in held):
                return None
            return replace(leg, nodes=tuple(n for n, h in held if h in ("", m.name)))
        return None

    def _near_its_node(self, holder: str, node: str) -> bool:
        other = self._robots.get(holder)
        return other is None or (math.dist((other.x, other.y), self.site.node_pose(node))
                                 <= self.params.clean_conflict_ahead_m)

    # ---- 집 자리 피난(3-6): 돌아오기 다리로 입구까지 간 뒤 후진. 그 길도 막히면 세우고 경고 ----
    def _clean_go_home(self, m, job, why: str, leaving: str = "") -> bool:
        if job.goal_id is not None:
            self._clean_cancel(m, job)
        self._clean_requeue(m, job)
        job.homing, job.stage, job.back_nav = True, BACK, False
        job.yield_for, job.yield_since, job.tuck_for = "", None, ""
        job.yield_way = None
        job.escape_from = leaving
        self._event("WARN", "CLEAN_HOME", f"goes home to {job.home}: {why}", m.name)
        if self._clean_edge_off(m, job, self._clock(), " on the way home"):
            return True
        leg = self._clean_ready(m, self._back_leg(m, job, leaving), leaving)
        if leg is None:
            self._clean_note_stuck(m, job, self._clock())
            return False
        job.stuck_since, job.stuck_noted = None, False
        self._clean_send(m, job, leg)
        return True

    def _clean_note_stuck(self, m, job, now: float) -> None:
        if job.stuck_since is None:
            job.stuck_since = now
        if job.stuck_noted or now - job.stuck_since < self.params.clean_stuck_s:
            return
        job.stuck_noted = True
        job.stuck_count += 1
        self._event("WARN", "CLEAN_STUCK", f"cannot go home to {job.home} for "
                    f"{now - job.stuck_since:.0f} s, stands still ({job.stuck_count} times)",
                    m.name)

    # ---- 거둔 줄·우회를 진행점부터 바퀴 목록 맨 앞에 다시 둔다 ----
    def _clean_requeue(self, m, job) -> None:
        leg, d = job.leg, job.detour
        if leg is not None and leg.kind in (EDGE, EDGE_BACK):
            # 가장자리 다리는 처음(재연결 점)부터 다시 간다
            job.leg = None
            k = leg.line
            if leg.kind == EDGE and k not in job.edge_done and k not in job.edge_queue:
                if k in job.edge_waiting:
                    job.edge_waiting.remove(k)
                job.edge_queue.insert(0, k)
            return
        if leg is None or leg.kind not in (LINE, DETOUR):
            return
        job.leg, job.detour = None, None
        k, p = leg.line, self.params
        a, u, span = self._axis(job.segs[k])
        if leg.kind == DETOUR and d is not None:
            s = d.s0
        else:
            here = self._along(a, u, (m.x, m.y))
            off = abs((m.x - a[0]) * u[1] - (m.y - a[1]) * u[0])
            on_line = off <= p.arrival_tolerance_m / 2 and here >= -p.arrival_tolerance_m / 2
            s = min(max(here, 0.0), span) if on_line else 0.0
        if k in job.waiting:
            job.waiting.remove(k)
        if k in job.queue:
            job.queue.remove(k)
        if span - s < self._clean_plan.grid.res:
            job.done.append(k)
            self._event("INFO", "CLEAN_LINE_DONE", f"line {k} ({len(job.done)}/"
                        f"{len(job.segs)})", m.name)
            return
        if s > 1e-6:
            job.segs[k] = ((a[0] + u[0] * s, a[1] + u[1] * s), job.segs[k][1])
        job.queue.insert(0, k)

    def _held_against(self, m, node: str, pts, leaving: str) -> bool:
        """남이 쥔 지점이 다리를 막는가. 집으로 피하는 다리는 그 지점에 다가갈 때만 막힌다."""
        holder = self.grants.node_holder(node)
        if holder in ("", m.name) or not self._hold_counts(holder, node):
            return False
        return not leaving or self._nears(node, pts)

    def _hold_counts(self, holder: str, node: str) -> bool:
        """남이 쥔 지점을 볼 대상인가. ahead면 그 로봇 지금 위치에서 직선 clean_conflict_ahead_m 안만."""
        mode, other = self.params.clean_hold_check, self._robots.get(holder)
        if mode == OFF:
            return False
        if mode == ALL or other is None:
            return True
        gap = math.dist((other.x, other.y), self.site.node_pose(node))
        return gap <= self.params.clean_conflict_ahead_m

    def _base_near(self, other, pts, reach: float) -> bool:
        route, mode = other.route, self.params.clean_base_check
        if route is None or len(pts) < 2 or mode == OFF:
            return False
        edges = route.edges[route.done:route.granted]
        nav = self._nav_plan(other)
        if mode == AHEAD:
            # 지금 위치에서 base를 따라 clean_conflict_ahead_m까지만 본다
            if nav is not None and nav[0] <= route.granted:
                edges = [_Way(nav[2]), *edges[nav[0] - route.done:]]
            near = _ahead((other.x, other.y), edges, self.params.clean_conflict_ahead_m)
            return any(_segments_gap(a, b, c, d) <= reach
                       for c, d in pairwise(near) for a, b in pairwise(pts))
        if nav is not None and nav[0] <= route.granted:
            if any(_segments_gap(a, b, c, d) <= reach
                   for c, d in pairwise(nav[2]) for a, b in pairwise(pts)):
                return True
            edges = edges[nav[0] - route.done:]
        for edge in edges:
            for c, d in pairwise(edge.points):
                if any(_segments_gap(a, b, c, d) <= reach for a, b in pairwise(pts)):
                    return True
        return False

    def _base_line(self, other) -> list:
        """받은 구간(base)을 이은 꺾은선. clean_base_check가 off거나 경로가 없으면 빈 목록."""
        route = other.route
        if route is None or self.params.clean_base_check == OFF:
            return []
        pts = []
        for q in self._base_points(other):
            if not pts or math.dist(pts[-1], q) > 1e-9:
                pts.append(tuple(q))
        return pts

    def _base_points(self, other) -> list:
        """base의 점들. 지금 nav_goal 조각은 로봇이 보고한 실제 경로로 바꾼다."""
        route = other.route
        edges = route.edges[route.done:route.granted]
        nav = self._nav_plan(other)
        if nav is None or nav[0] > route.granted:
            return [q for edge in edges for q in edge.points]
        return [*nav[2], *(q for edge in edges[nav[0] - route.done:] for q in edge.points)]

    def _nears(self, node: str, pts) -> bool:
        """다리가 출발 자리보다 그 지점에 다가가는가."""
        pose = self.site.node_pose(node)
        return _path_gap(pose, pts) < math.dist(pose, pts[0]) - 1e-6

    def _clean_take(self, m, leg) -> str:
        floor = self._clean_plan.floor
        if self.grants.take(m.name, [floor], list(leg.nodes)):
            return ""
        self.grants.stop_waiting(m.name)
        return f"cannot take {floor} or {list(leg.nodes)}"

    # ---- 미루기와 포기 ----
    def _clean_defer(self, m, job, k: int, why: str) -> None:
        if k == job.nav_line:
            job.nav_until = None  # 미룬 줄은 돌아오면 시작점 상한을 새로 센다
        count = job.deferrals.get(k, 0) + 1
        job.deferrals[k] = count
        job.retry_at = self._clock() + self.params.clean_retry_s
        if count > self.params.clean_defer_limit:
            job.skipped.append(k)
            self._event("WARN", "CLEAN_LINE_SKIPPED", f"line {k} gives up this lap after "
                        f"{count - 1} deferrals: {why}", m.name)
            return
        job.waiting.append(k)
        self._event("INFO", "CLEAN_LINE_DEFERRED", f"line {k} ({count}): {why}", m.name)

    # ---- 보내기 ----
    def _clean_send(self, m, job, leg) -> None:
        if m.mode_wait:
            return  # 모드가 맞기 전에는 청소 goal을 내지 않는다. 맞은 뒤 다음 차례에 다시 고른다 (RQ-F2)
        goal_id = self._next_goal_id()
        job.box_quit = False
        self._tuck_drop(job)
        if leg.kind in (BAY_IN, EDGE_BACK, BOX_BACK) or leg.target == BACKUP:
            if leg.kind == BAY_IN:
                edge = self._clean_plan.in_edge
            else:
                pts = tuple(leg.points)
                edge = Edge("", leg.target, RETREAT, "", pts, (self._clean_plan.floor,),
                            sum(math.dist(a, b) for a, b in pairwise(pts)))
            self._out.append(retreat_command(self.params, m.name, goal_id, [edge], m.x, m.y))
            mode = RETREAT
        elif leg.kind in (DETOUR, BACK_NAV, LINE_NAV):
            (x, y), yaw = leg.points[-1], leg.end_yaw
            # controller는 goal마다 고르지 않는다(청소 로봇 Nav2 설정이 정한다)
            self._out.append(MoveCmd(m.name, goal_id, leg.target, x, y, yaw, (), True, NAV_GOAL,
                                     self._goal_priority(m)))
            mode = NAV_GOAL
        else:
            pts = leg.points
            yaws = [heading(a, b) for a, b in pairwise(pts)]
            end_yaw = leg.end_yaw if leg.end_yaw is not None else (yaws[-1] if yaws else m.yaw)
            path = tuple((x, y, yaw) for (x, y), yaw in zip(pts, [*yaws, end_yaw], strict=True))
            self._out.append(MoveCmd(m.name, goal_id, leg.target, pts[-1][0], pts[-1][1],
                                     end_yaw, path, True, FOLLOW_PATH, self._goal_priority(m)))
            mode = FOLLOW_PATH
        self._set_goal(m, Goal(CLEAN, goal_id, 0, leg.target, mode))
        job.goal_id, job.leg, job.blocked_since, job.arrival_by = goal_id, leg, None, None
        if leg.kind == LINE_NAV and (job.nav_until is None or job.nav_line != leg.line):
            # 다시 보내거나 사이에 다른 다리가 끼어도 상한은 줄마다 처음 보낸 때부터 센다
            job.nav_line, job.nav_until = leg.line, self._clock() + self.params.clean_box_nav_s
        if leg.kind == EDGE:
            job.edge_trail = tuple(self._clean_plan.edges[leg.line])
        if leg.kind == LINE:
            job.rejoins.pop(leg.line, None)  # 새 시작점에 닿아 남은 줄을 보냈다
        m.phase = CLEANING
        what = (f"{leg.kind} {leg.line}" if leg.kind in (LINE, DETOUR, EDGE, LINE_NAV)
                else leg.kind)
        self._event("INFO", "CLEAN_SENT", f"{what} to {leg.target}, holds {list(leg.nodes)}",
                    m.name)

    # ---- 결과 ----
    def _clean_result(self, m, goal_id, success: bool, reason: str) -> None:
        job = self._cleaners[m.name]
        if not self._live(m, job, goal_id) or job.arrival_by is not None:
            return
        far = math.dist((m.x, m.y), job.leg.points[-1]) > self.params.arrival_tolerance_m
        if success and far:
            # 운반 로봇과 같다: 끝에서 먼 성공은 도착 보고를 arrival_settle_s 기다린다
            job.arrival_by = self._clock() + self.params.arrival_settle_s
            m.heard_since_success = False
            return
        self._clean_end(m, job, success, reason)

    def _clean_arrival(self, m, job, now: float) -> None:
        """성공 뒤 도착 기다림: 끝 둘레에서 새 보고가 오면 끝내고, 시간이 지나면 실패로 본다."""
        if (m.heard_since_success
                and math.dist((m.x, m.y), job.leg.points[-1]) <= self.params.arrival_tolerance_m):
            self._clean_end(m, job, True, "")
        elif now >= job.arrival_by:
            self._clean_end(m, job, False, NOT_AT_TARGET)

    def _clean_end(self, m, job, success: bool, reason: str) -> None:
        leg = job.leg
        if not success:
            job.swept_key, job.swept_n = None, 0  # 실패가 끼면 이어진 쓸기 검사 멈춤은 끊긴다
        if not success and leg is not None and leg.target == TUCK:
            self._tuck_drop(job)
        self._clear_goal(m)
        job.goal_id, job.arrival_by = None, None
        self._clean_release(m, job, ended=True)
        if success:
            job.leg = None
            m.attempts = 0
            m.not_sent_warned = False
            self._clean_leg_done(m, job, leg)
        elif reason == HEARTBEAT_LOST:
            m.retry_at = self._clock() + self.params.move_retry_wait_s
        elif leg.kind == EDGE:
            job.leg = None
            self._edge_defer(m, job, leg.line, reason or "failed")
        elif leg.kind == EDGE_BACK:
            job.leg = None
            job.stuck_count += 1
            m.retry_at = self._clock() + self.params.clean_retry_s
            self._event("WARN", "CLEAN_STUCK", f"cannot back off the edge ({reason or 'failed'}), "
                        f"stands still and tries again in {self.params.clean_retry_s:.0f} s "
                        f"({job.stuck_count} times)", m.name)
        elif leg.kind == LINE_NAV:
            job.leg = None
            self._nav_skip(m, job, leg.line,
                           f"Nav2 goal to the line start failed ({reason or 'failed'})")
        elif leg.kind == BOX_BACK:
            job.leg = None
            job.stuck_count += 1
            job.box_stuck += 1
            m.retry_at = self._clock() + self.params.clean_retry_s
            self._event("WARN", "CLEAN_STUCK", "cannot back out of the box gap "
                        f"({reason or 'failed'}), stands still and tries again in "
                        f"{self.params.clean_retry_s:.0f} s ({job.stuck_count} times)", m.name)
        elif leg.kind in (LINE, DETOUR):
            job.leg = None
            if leg.kind == DETOUR:
                job.detour = None
                self._event("WARN", "CLEAN_DETOUR_FAILED", f"line {leg.line}: {reason}", m.name)
            self._clean_defer(m, job, leg.line, reason or "failed")
        else:
            self._goal_failed(m, reason or "failed")

    def _clean_leg_done(self, m, job, leg) -> None:
        job.swept_key, job.swept_n = None, 0  # 다리를 마쳤으면 이어진 쓸기 검사 멈춤은 끊긴다
        if leg.kind != BOX_BACK:
            job.box_line = None
        if leg.kind == OUT:
            job.stage = LINES
        elif leg.kind == LINE:
            job.done.append(leg.line)
            self._event("INFO", "CLEAN_LINE_DONE", f"line {leg.line} ({len(job.done)}/"
                        f"{len(job.segs)})", m.name)
        elif leg.kind == DETOUR:
            self._clean_rejoin(m, job, leg)
        elif leg.kind == EDGE:
            job.edge_done.append(leg.line)
            job.edge_trail = None
            self._event("INFO", "CLEAN_EDGE_LEG_DONE", f"edge {leg.line} ({len(job.edge_done)}/"
                        f"{len(self._clean_plan.edges)})", m.name)
        elif leg.kind == EDGE_BACK:
            job.edge_trail = None
        elif leg.kind == BOX_BACK:
            job.box_stuck = 0
        elif leg.kind == LINE_NAV:
            job.box_nav, job.nav_until = False, None
        elif leg.kind == BACK_NAV:
            job.back_nav = False
        elif leg.kind == YIELD:
            if leg.target == TUCK:
                self._tuck_arrived(m, job)
            return
        elif leg.kind == BACK and self._clean_plan.in_edge is not None:
            job.stage = BAY_IN
        elif job.homing and (job.queue or job.waiting or job.skipped or job.gaps or job.retry
                             or (self._edge_due(job) and (job.edge_queue or job.edge_waiting))):
            self._clean_refuge(m, job)
        else:
            job.homing = False
            self._clean_lap_done(m, job)

    def _clean_refuge(self, m, job) -> None:
        """피난으로 집 자리에 닿음: 바퀴는 끝내지 않고 남은 줄을 쥔 채 잠시 쉰다."""
        job.homing, job.refuge = False, True
        job.stage = HOME
        job.home_until = self._clock() + self.params.clean_yield_wait_s
        m.node, m.off_node = job.home, None
        m.phase = PARKED
        self._event("INFO", "CLEAN_AT_HOME", f"waits at {job.home}, "
                    f"{len(job.queue) + len(job.waiting)} lines left in lap {job.lap}", m.name)

    def _clean_lap_done(self, m, job) -> None:
        job.stage = HOME
        m.node, m.off_node = job.home, None
        m.phase = PARKED
        self._clean_lap_report(m, job, f"at {job.home}")

    def _clean_lap_report(self, m, job, where: str) -> None:
        plan = self._clean_plan
        for k in list(job.retry):  # 다시 가기 전에 바퀴가 끝났다
            job.retry.remove(k)
            self._clean_uncleaned(m, job, k, 0.0, "the lap ended before its lap-end retry" + self._box_note(m, job))
        deferred = sum(job.deferrals.values())
        # 못 닦은 줄은 닦은 앞부분만 덮음에 넣는다
        segs = [job.segs[k] for k in job.done] + [
            job.segs[k] for k in job.uncleaned if math.dist(*job.segs[k]) > 1e-6] + job.cleaned
        left = f", uncleaned {sorted(job.uncleaned)}" if job.uncleaned else ""
        self._event("INFO", "CLEAN_LAP_DONE",
                    f"lap {job.lap} in {self._clock() - job.lap_since:.1f} s: "
                    f"{len(job.done)}/{len(job.segs)} lines, {deferred} deferrals, "
                    f"skipped {sorted(job.skipped)}, {len(job.gaps)} gaps, covered "
                    f"{plan.covered(segs):.3f} of the clean grid, "
                    f"{where}{self._edge_note(job)}{left}", m.name)

    def _live(self, m, job, goal_id) -> bool:
        """지금 달리는 그 goal의 소식인가. 거둔 goal의 늦은 소식은 버린다."""
        return job.goal_id == goal_id and m.goal is not None and m.goal.id == goal_id

    def _clean_rejected(self, m, goal_id, reason: str) -> None:
        job = self._cleaners[m.name]
        if not self._live(m, job, goal_id):
            return
        self._clear_goal(m)
        job.goal_id = None
        job.swept_key, job.swept_n = None, 0  # 거절이 끼면 이어진 쓸기 검사 멈춤은 끊긴다
        self._clean_release(m, job, ended=True)
        self._goal_failed(m, reason)

    def _clean_not_sent(self, m, goal_id) -> None:
        job = self._cleaners[m.name]
        if not self._live(m, job, goal_id):
            return
        self._clear_goal(m)
        job.goal_id = None
        self._clean_release(m, job, ended=True)
        m.retry_at = self._clock() + self.params.move_retry_wait_s
        if not m.not_sent_warned:
            m.not_sent_warned = True
            self._event("WARN", "GOAL_NOT_SENT", "the action server is not ready, sends it again",
                        m.name)

    def _clean_lost(self, m, goal_id) -> None:
        job = self._cleaners[m.name]
        if self._live(m, job, goal_id):
            self._clear_goal(m)
            job.goal_id = None
            self._clean_release(m, job, ended=True)

    # ---- 상태 보고: 지나간 지점 놓기, 우회 위치 기록, BLOCKED 기다림 ----
    def _clean_report(self, m, now: float) -> None:
        job = self._cleaners[m.name]
        # 바깥에서 거둔 goal(STOP, 멈춤 감시)은 도착 판정과 막힘 처리에 쓰지 않는다
        self._clean_reap(m, job)
        self._clean_release(m, job, ended=False)
        self._watch_outside(m)
        leg = job.leg
        if (job.detour is not None and leg is not None and leg.kind == DETOUR
                and job.detour.trail[-1] != (m.x, m.y)):
            job.detour.trail.append((m.x, m.y))
        if job.arrival_by is not None:
            self._clean_arrival(m, job, now)
            return
        # BLOCKED 보고 때부터 센다. 스스로 비키는 중(RECOVERING)이면 세지 않는다
        if m.report.robot_state != BLOCKED or job.goal_id is None or not self.running:
            job.blocked_since = job.blocked_at = None
            job.blocked_swept = False
            return
        if self._swept_report(m, leg):
            job.blocked_swept = True
        s = self._clean_progress(m, job)
        if job.blocked_since is None:
            job.blocked_since, job.blocked_at = now, s
            self._event("INFO", "BLOCKED_WAIT", f"stands before something on the way to "
                        f"{leg.target}", m.name)
        elif s is not None and job.blocked_at is not None and s - job.blocked_at > PROGRESS_M:
            # 보고만 잠시 남은 것(hold): 진행점이 나아갔으니 기다림을 끝낸다
            job.blocked_since, job.blocked_at = now, s
            return
        if now - job.blocked_since < self.params.clean_blocked_s or m.mode_wait:
            return  # 모드가 맞기 전에는 우회 goal을 내지 않고 그대로 기다린다 (RQ-F2)
        self._count_swept(job, leg)
        self._clean_cancel(m, job)
        why = f"blocked for {self.params.clean_blocked_s:.0f} s"
        if leg.kind == LINE:
            job.leg = None
            if self.params.clean_box_skip:
                self._clean_box(m, job, leg.line, why)
            else:
                self._clean_detour(m, job, leg.line, why)
        elif leg.kind == DETOUR:
            job.leg = None
            self._clean_detour_again(m, job, why)
        elif leg.kind == EDGE:
            # 가장자리에서는 우회하지 않는다: 미루고 지나온 선을 따라 물러난다
            job.leg = None
            self._edge_defer(m, job, leg.line, why)
        elif leg.kind == LINE_NAV:
            job.leg = None
            self._nav_skip(m, job, leg.line, why, quit=self._nav_quit_on())
        elif leg.kind in (EDGE_BACK, BOX_BACK):
            job.leg = None
            job.stuck_count += 1
            if leg.kind == BOX_BACK:
                job.box_stuck += 1
            m.retry_at = now + self.params.clean_retry_s
            what = "back off the edge" if leg.kind == EDGE_BACK else "back out of the box gap"
            self._event("WARN", "CLEAN_STUCK", f"cannot {what} ({why}), stands still "
                        f"and tries again in {self.params.clean_retry_s:.0f} s "
                        f"({job.stuck_count} times)", m.name)
        elif not self._swept_skip(m, job, leg, now):
            job.back_nav = leg.kind in (BACK, BACK_NAV)
            m.retry_at = now + self.params.move_retry_wait_s

    # ---- 같은 다리 쓸기 검사 BLOCKED 건너뛰기(clean_swept_skip_after, 사용자 결정 12-12) ----
    @staticmethod
    def _swept_report(m, leg) -> bool:
        """이 BLOCKED 보고가 지금 다리에서 회전 쓸기 검사로 선 것인가(detail `ROTATE_SWEPT leg=<목표>`)."""
        words = m.report.detail.split()
        return (leg is not None and bool(words) and words[0] == ROTATE_SWEPT
                and f"leg={leg.target}" in words[1:])

    @staticmethod
    def _count_swept(job, leg) -> None:
        """BLOCKED 기다림이 끝날 때 센다: 쓸기 검사 멈춤이면 같은 다리에서 이어진 수를 늘리고, 아니면 0으로."""
        key = (leg.kind, leg.target)
        if job.blocked_swept:
            job.swept_n = job.swept_n + 1 if job.swept_key == key else 1
            job.swept_key = key
        else:
            job.swept_key, job.swept_n = None, 0
        job.blocked_swept = False

    def _swept_skip(self, m, job, leg, now: float) -> bool:
        """같은 다리를 다시 보내는 자리(나가기 · 집으로 가는 Nav2 다리)에서만 건너뛴다.
        나가기는 줄로, 집으로 가는 Nav2 다리는 고정 경로 집 다리로 간다."""
        after = self.params.clean_swept_skip_after
        if (not after or leg.kind not in (OUT, BACK_NAV) or job.swept_key != (leg.kind, leg.target)
                or job.swept_n < after):
            return False
        job.swept_skips += 1
        self._event("WARN", "CLEAN_LEG_SKIP", f"skips {leg.kind} to {leg.target} after {job.swept_n} "
                    f"swept blocks in a row (rotate guard), skip {job.swept_skips}", m.name)
        job.swept_key, job.swept_n = None, 0
        if leg.kind == OUT:
            job.stage = LINES
        job.back_nav = False
        m.retry_at = now + self.params.move_retry_wait_s
        return True

    def _clean_cancel(self, m, job) -> None:
        """지금 goal(줄이든 우회든)을 거둔다. 늦게 온 결과는 goal 번호로 버려진다."""
        if job.goal_id is not None and job.leg is not None and job.leg.target == TUCK:
            self._tuck_drop(job)
        self._cancel_goal(m)
        job.goal_id, job.arrival_by = None, None
        job.blocked_since, job.blocked_at = None, None
        job.blocked_swept = False
        self._clean_release(m, job, ended=True)

    # ---- 줄 위 진행점: 줄 축에 내린 거리 ----
    @staticmethod
    def _axis(seg):
        a, b = seg
        span = math.dist(a, b)
        u = ((b[0] - a[0]) / span, (b[1] - a[1]) / span) if span > 1e-6 else (1.0, 0.0)
        return a, u, span

    @staticmethod
    def _along(a, u, q) -> float:
        return (q[0] - a[0]) * u[0] + (q[1] - a[1]) * u[1]

    def _clean_progress(self, m, job):
        leg = job.leg
        if leg is None or leg.kind not in (LINE, DETOUR):
            return None
        a, u, span = self._axis(job.segs[leg.line])
        return min(max(self._along(a, u, (m.x, m.y)), 0.0), span)

    # ---- 우회: 사람·물건이면 줄 앞쪽 복귀점까지 Nav2 goal, 운반 로봇이면 미룬다 ----
    def _clean_detour(self, m, job, k: int, why: str) -> None:
        p = self.params
        a, u, span = self._axis(job.segs[k])
        if span <= 1e-6:
            self._clean_defer(m, job, k, why)
            return
        here = self._along(a, u, (m.x, m.y))
        off = abs((m.x - a[0]) * u[1] - (m.y - a[1]) * u[0])
        s = min(max(here, 0.0), span)
        seen = m.report.obstacle
        if seen:
            point = tuple(seen[:2])
            s_obs = max(self._along(a, u, point), s)
        else:
            s_obs = s + p.clean_block_look_m
            point = (a[0] + u[0] * s_obs, a[1] + u[1] * s_obs)
        blocker = self._blocker(m, point)
        if blocker:
            self._clean_defer(m, job, k, f"{why} by {blocker}")
            return
        # 줄에 닿기 전에 막히면 줄 시작점까지 돌아간다(못 쓴 칸 없음)
        if off > p.arrival_tolerance_m / 2 or here < -p.arrival_tolerance_m / 2:
            self._clean_go_around(m, job, k, None, 0.0, point, why)
            return
        self._clean_go_around(m, job, k, s, s_obs + p.footprint_radius_m
                              + p.clean_detour_margin_m, point, why)

    def _blocker(self, m, point) -> str:
        """막힌 자리에서 near_m 안에 선 운반 로봇 이름. 없으면 빈 문자열."""
        for other in self._robots.values():
            if (other is not m and other.name not in self._cleaners and other.placed
                    and math.dist(point, (other.x, other.y)) <= self.params.near_m):
                return other.name
        return ""

    # ---- 규칙 1(상자): 막힌 줄은 다시 시도하지 않고 남은 부분을 못 닦음으로 적는다 ----
    def _clean_box(self, m, job, k: int, why: str) -> None:
        """운반 로봇 탓이면 지금처럼 미룬다. 아니면 상자 점을 기억하고, 몸 틈 안이면 똑바로 물러난다."""
        p = self.params
        a, u, span = self._axis(job.segs[k])
        along = self._along(a, u, (m.x, m.y))
        off = abs((m.x - a[0]) * u[1] - (m.y - a[1]) * u[0])
        seen = m.report.obstacle
        if seen:
            point = tuple(seen[:2])
        else:
            ahead = min(max(along, 0.0), span) + p.clean_block_look_m
            point = (a[0] + u[0] * ahead, a[1] + u[1] * ahead)
        blocker = self._blocker(m, point)
        if blocker:
            self._clean_defer(m, job, k, f"{why} by {blocker}")
            return
        job.boxes.append(point)
        job.box_line = k
        on_line = off <= p.arrival_tolerance_m / 2 and along >= -p.arrival_tolerance_m / 2
        s = min(max(along, 0.0), span) if on_line else 0.0
        where = f", box at ({point[0]:.3f}, {point[1]:.3f})"
        if on_line and self._rejoin_on() and k not in job.rejoined:
            self._rejoin_start(m, job, k, s, point, why)
        elif on_line or not self._retry_later(m, job, k, f"{why} on the way to its start{where}"):
            self._clean_uncleaned(m, job, k, s, why + self._retried_note(job, k) + where)
        job.box_nav = True
        self._clean_box_backup(m, job, point)

    # ---- 줄 복귀(clean_box_rejoin): 상자 너머 후보를 로봇 costmap으로 골라 Nav2 goal로 가서 남은 줄을 잇는다 ----
    def _rejoin_on(self) -> bool:
        p = self.params
        return p.clean_box_skip and p.clean_box_nav and p.clean_box_rejoin

    @staticmethod
    def _rejoin_asking(job):
        """확인 답을 기다리는 복귀(한 번에 하나뿐: 기다리는 동안 다른 줄로 가지 않는다). 없으면 None."""
        return next((r for r in job.rejoins.values() if r.check), None)

    def _rejoin_start(self, m, job, k: int, s: float, point, why: str) -> None:
        a, u, _ = self._axis(job.segs[k])
        s_obs = max(self._along(a, u, point), s)
        r = job.rejoins[k] = Rejoin(k, a, s, s_obs + self.params.check_radius_m, why, point)
        job.rejoined.append(k)
        self._rejoin_ask(m, job, r)

    def _rejoin_ask(self, m, job, r) -> None:
        """후보(정적 지도 빈칸, 본 상자에서 check_radius_m 밖)를 줄을 따라 골라 로봇에게 묻는다. 없으면 못 닦음."""
        a, b = r.a, job.segs[r.line][1]
        _, u, span = self._axis((a, b))
        s = self._rejoin_s(job, a, u, span, r.s)
        if s is None:
            self._rejoin_fail(m, job, r, "no clear point beyond the box on the line")
            return
        r.s, r.check, r.asked_at = s, _REJOIN_IDS(), self._clock()
        q = (a[0] + u[0] * s, a[1] + u[1] * s)
        self._out.append(CheckClearCmd(m.name, r.check, q[0], q[1], self.params.check_radius_m))

    def _rejoin_s(self, job, a, u, span: float, s: float):
        plan, reach = self._clean_plan, self.params.check_radius_m
        while s <= span + 1e-9:
            q = (a[0] + u[0] * s, a[1] + u[1] * s)
            cell = plan.grid.cell(q)
            if (cell is not None and plan.free[cell[1], cell[0]]
                    and all(math.dist(q, box) >= reach - 1e-9 for box in job.boxes)):
                return min(s, span)
            s += plan.grid.res
        return None

    def _rejoin_waits(self, m, job, now: float) -> bool:
        """확인 답을 기다리는 동안은 다른 줄로 가지 않는다. REJOIN_ANSWER_S가 지나면 답 없음으로 본다."""
        r = self._rejoin_asking(job)
        if r is None:
            return False
        if now - r.asked_at < REJOIN_ANSWER_S - 1e-9:
            return True
        self._rejoin_answer(m.name, r.check, NO_ANSWER)
        return self._rejoin_waits(m, job, now)

    def _rejoin_answer(self, robot, check_id, answer) -> bool:
        """줄 복귀 확인 답이면 처리하고 True. 비었으면 그 지점으로, 막힘 · 모름이면 한 칸 앞, 답 없음이면 못 닦음.
        REJOIN_ANSWER_S가 지나 온 답은 답 없음으로 본다."""
        job = self._cleaners.get(robot)
        r = next((q for q in job.rejoins.values() if q.check and q.check == check_id), None) if job else None
        if r is None:
            return False
        m = self._robots[robot]
        r.check = 0
        if self._clock() - r.asked_at >= REJOIN_ANSWER_S - 1e-9:  # 기다림 만료와 같은 경계
            answer = NO_ANSWER
        if answer == CLEAR:
            self._rejoin_go(m, job, r)
        elif answer == NO_ANSWER:
            self._rejoin_fail(m, job, r, "the robot did not answer the clear check in time")
        else:
            r.s += self._clean_plan.grid.res
            self._rejoin_ask(m, job, r)
        return True

    def _rejoin_go(self, m, job, r) -> None:
        """고른 지점을 줄의 새 시작점으로 두고 맨 앞에 넣는다(다음 다리는 Nav2 goal). 건너뛴 구간을 적는다."""
        k = r.line
        a, b = r.a, job.segs[k][1]
        _, u, _ = self._axis((a, b))
        lo = r.s0 if r.skipped_to is None else r.skipped_to
        p0, q = (a[0] + u[0] * lo, a[1] + u[1] * lo), (a[0] + u[0] * r.s, a[1] + u[1] * r.s)
        if r.skipped_to is None and r.s0 > 1e-6:
            job.cleaned.append((a, p0))  # 막히기 전에 닦은 앞부분
        job.segs[k] = (q, b)
        r.skipped_to, r.going = r.s, True
        for left in (job.queue, job.waiting):
            if k in left:
                left.remove(k)
        job.queue.insert(0, k)
        job.box_nav = True
        where = f", box at ({r.box[0]:.3f}, {r.box[1]:.3f})"
        self._event("INFO", "CLEAN_REJOIN", f"line {k}: rejoins at ({q[0]:.3f}, {q[1]:.3f}) by a Nav2 goal, "
                    f"clear on the robot's costmap{where}", m.name)
        self._event("INFO", "CLEAN_LINE_SKIPPED", f"line {k} ({p0[0]:.3f}, {p0[1]:.3f})-({q[0]:.3f}, "
                    f"{q[1]:.3f}), {r.s - lo:.2f} m skipped around the box{where}", m.name)

    def _rejoin_move(self, m, job, k: int, why: str) -> bool:
        """복귀 지점 Nav2 goal이 막히면 본 장애물 너머(없으면 한 칸 앞)부터 다시 고른다. 횟수를 다 쓰면 False."""
        r = job.rejoins.get(k)
        if r is None or not r.going:
            return False
        if r.moves >= self.params.clean_box_rejoin_moves:
            del job.rejoins[k]
            return False
        a, u, _ = self._axis((r.a, job.segs[k][1]))
        s, reach = r.s + self._clean_plan.grid.res, self.params.check_radius_m
        seen = m.report.obstacle
        # 줄 축 가까이(check_radius_m 안)에서 새로 본 면만 상자로 보고 그 너머부터 고른다
        if seen and abs((seen[0] - a[0]) * u[1] - (seen[1] - a[1]) * u[0]) <= reach:
            point = (float(seen[0]), float(seen[1]))
            job.boxes.append(point)
            s = max(s, self._along(a, u, point) + reach)
        r.moves, r.going, r.s = r.moves + 1, False, s
        for left in (job.queue, job.waiting):
            if k in left:
                left.remove(k)
        self._event("INFO", "CLEAN_REJOIN_MOVE", f"line {k}: {why} on the way to the rejoin point, "
                    f"looks further along the line ({r.moves} times)", m.name)
        self._rejoin_ask(m, job, r)
        return True

    def _rejoin_fail(self, m, job, r, why: str) -> None:
        """복귀 지점을 못 골랐다: 막힌 진행점(이미 건너뛴 구간 뒤)부터 끝까지 못 닦음으로 적는다."""
        job.rejoins.pop(r.line, None)
        k = r.line
        _, u, _ = self._axis((r.a, job.segs[k][1]))
        s = max(r.s0 - self._along(r.a, u, job.segs[k][0]), 0.0)
        where = f", box at ({r.box[0]:.3f}, {r.box[1]:.3f})"
        self._clean_uncleaned(m, job, k, s, f"{r.why} and {why}{self._retried_note(job, k)}{where}")

    def _clean_uncleaned(self, m, job, k: int, s: float, why: str) -> None:
        """줄 k의 s부터 끝까지를 못 닦음으로 적고 이 바퀴에 다시 보내지 않는다. 닦은 앞부분만 줄로 남긴다."""
        a, b = job.segs[k]
        _, u, span = self._axis((a, b))
        cut = (a[0] + u[0] * s, a[1] + u[1] * s)
        job.segs[k] = (a, cut)
        for left in (job.queue, job.waiting):
            if k in left:
                left.remove(k)
        job.uncleaned.append(k)
        self._event("WARN", "CLEAN_LINE_UNCLEANED", f"line {k} ({cut[0]:.3f}, {cut[1]:.3f})-"
                    f"({b[0]:.3f}, {b[1]:.3f}), {span - s:.2f} m left uncleaned: {why}", m.name)

    def _clean_box_backup(self, m, job, point) -> None:
        """상자 몸 틈(clean_box_clear_m) 안이면 몸 방향 그대로 그 밖까지 후진을 보낸다. 못 하면 CLEAN_STUCK."""
        plan, p = self._clean_plan, self.params
        here, need = (m.x, m.y), p.clean_box_clear_m
        if math.dist(here, point) > need:
            return
        back = (-math.cos(m.yaw), -math.sin(m.yaw))
        step = plan.grid.res
        why = f"backing up {p.clean_backup_max_m:.2f} m does not leave it"
        for n in range(1, math.floor(p.clean_backup_max_m / step + 1e-9) + 1):
            end = (here[0] + back[0] * n * step, here[1] + back[1] * n * step)
            if math.dist(end, point) <= need:
                continue
            leg, why = self._box_back_leg(m, here, end)
            if not why:
                self._event("INFO", "CLEAN_BOX_BACKUP", f"backs up {n * step:.2f} m from the box "
                            f"at ({point[0]:.3f}, {point[1]:.3f}) to ({end[0]:.3f}, "
                            f"{end[1]:.3f})", m.name)
                self._clean_send(m, job, leg)
                return
            break
        job.stuck_count += 1
        job.box_stuck += 1
        m.retry_at = self._clock() + p.clean_retry_s
        self._event("WARN", "CLEAN_STUCK", f"cannot back out of the box gap at ({point[0]:.3f}, "
                    f"{point[1]:.3f}): {why}, stands still and tries again in "
                    f"{p.clean_retry_s:.0f} s ({job.stuck_count} times)", m.name)

    def _clean_box_out(self, m, job) -> bool:
        """줄 · 가장자리 단계에서 상자 몸 틈 안에 서 있으면 줄을 보내지 않고 물러나기부터 한다(밖으로 나온 뒤 길을 짠다)."""
        if not self.params.clean_box_skip or job.stage not in (LINES, EDGE) or job.box_quit:
            return False
        here, need = (m.x, m.y), self.params.clean_box_clear_m
        inside = [q for q in job.boxes if math.dist(here, q) <= need and q not in job.box_left]
        if not inside:
            return False
        cap = self.params.clean_box_stuck_max
        if cap and job.box_stuck >= cap:
            self._box_give_up(m, job, inside)
            return False
        self._clean_box_backup(m, job, min(inside, key=lambda q: math.dist(here, q)))
        return True

    def _box_give_up(self, m, job, inside) -> None:
        """상한만큼 못 물러났으면 그 틈은 그만 물러난다. 막힌 다리의 줄이 아직 남았으면 그 줄만 못 닦음으로 넘긴다.

        그 줄이 이미 못 닦음 · 바퀴 끝 재시도로 넘어갔으면 다른 줄은 건드리지 않는다.
        """
        box = min(inside, key=lambda q: math.dist((m.x, m.y), q))
        tries = job.box_stuck
        job.box_left.extend(inside)
        job.box_stuck, job.box_nav = 0, True
        asking = self._rejoin_asking(job)  # 확인을 기다리는 복귀 줄이 막힌 줄이다
        k = asking.line if asking is not None else job.box_line
        open_line = asking is not None or k in job.queue or k in job.waiting
        job.box_line = None
        if k is None:
            what = ""
        elif open_line:
            what = f", line {k} left uncleaned"
        else:
            what = f", line {k} {self._line_fate(job, k)}, no other line given up"
        self._event("WARN", "CLEAN_BOX_GIVE_UP", f"cannot leave the box gap at ({box[0]:.3f}, "
                    f"{box[1]:.3f}) after {tries} tries{what}", m.name)
        if asking is not None:
            asking.check = 0
            self._rejoin_fail(m, job, asking, f"cannot leave the box gap after {tries} tries")
        elif open_line:
            job.rejoins.pop(k, None)
            self._clean_uncleaned(m, job, k, 0.0, f"cannot leave the box gap after {tries} tries, "
                                  f"box at ({box[0]:.3f}, {box[1]:.3f})")

    @staticmethod
    def _line_fate(job, k: int) -> str:
        if k in job.retry:
            return "already waits for the lap-end retry"
        if k in job.uncleaned:
            return "is already left uncleaned"
        if k in job.done:
            return "is already done"
        return "is no longer in the queue"

    def _box_back_leg(self, m, here, end) -> tuple:
        """(후진 다리, 못 가는 까닭). 뒤가 막힘, 공유 구역 밖, 다른 로봇, 남이 쥔 지점에 다가감이면 까닭."""
        site, pts = self.site, [here, end]
        if not self._clean_plan.clear(pts):
            return None, "no room behind"
        leg = self._leg(BOX_BACK, "clean_box_back", pts, None)
        if self._clean_off_floor(leg):
            return None, "behind is not the shared floor"
        for o in self._robots.values():
            if (o is not m and o.placed
                    and _path_gap((o.x, o.y), pts) <= self.params.clean_conflict_reach_m):
                return None, f"{o.name} stands behind"
        held = [(n, self.grants.node_holder(n)) for n in leg.nodes]
        for n, h in held:
            pose = site.node_pose(n)
            if h not in ("", m.name) and _path_gap(pose, pts) < math.dist(pose, here) - 1e-6:
                return None, f"{n} is held by {h}"
        leg = replace(leg, nodes=tuple(n for n, h in held if h in ("", m.name)))
        return leg, self._clean_take(m, leg)

    def _clean_detour_again(self, m, job, why: str) -> None:
        """복귀점 전에 다시 막히면 복귀점을 한 번 더 앞으로 옮기고, 그래도 막히면 미룬다."""
        d, p = job.detour, self.params
        if d is None or d.moves >= 1 or d.s_back <= d.s0:
            k = d.line if d is not None else job.leg.line
            job.detour = None
            self._event("WARN", "CLEAN_DETOUR_FAILED", f"line {k}: {why} again", m.name)
            self._clean_defer(m, job, k, why)
            return
        self._clean_go_around(m, job, d.line, d.s0, d.s_back + p.footprint_radius_m
                              + p.clean_detour_margin_m, None, why, d)

    def _clean_go_around(self, m, job, k, s0, s_from, point, why, last=None) -> None:
        p = self.params
        a, u, span = self._axis(job.segs[k])
        s_back = self._return_s(a, u, span, s_from)
        if s_back is None:
            job.detour = None
            self._event("WARN", "CLEAN_DETOUR_FAILED", f"line {k}: no free return point", m.name)
            self._clean_defer(m, job, k, why)
            return
        back = (a[0] + u[0] * s_back, a[1] + u[1] * s_back)
        if s0 is None:
            s0 = s_back
        start = (a[0] + u[0] * s0, a[1] + u[1] * s0)
        leg = self._leg(DETOUR, f"clean_detour_{k}", [(m.x, m.y), back], math.atan2(u[1], u[0]),
                        k)
        half = p.footprint_radius_m + p.clean_detour_margin_m / 2
        strip = [(m.x, m.y), start, back]
        leg = replace(leg, nodes=tuple(dict.fromkeys(
            (*leg.nodes, *(name for name in self.site.nodes
                           if _path_gap(self.site.node_pose(name), strip) <= half)))))
        refusal = self._strip_refusal(strip, half)
        if not refusal:
            leg, refusal = self._clean_admit(m, leg)
        if refusal:
            job.detour = None
            self._event("WARN", "CLEAN_DETOUR_FAILED", f"line {k}: {refusal}", m.name)
            self._clean_defer(m, job, k, why)
            return
        trail = last.trail if last is not None else [(m.x, m.y)]
        job.detour = Detour(k, start, back, s0, s_back, last.moves + 1 if last else 0, trail)
        around = f"around ({point[0]:.2f}, {point[1]:.2f})" if point else "further"
        self._event("INFO", "CLEAN_DETOUR", f"line {k} {why}: {around} to ({back[0]:.3f}, "
                    f"{back[1]:.3f})", m.name)
        self._clean_send(m, job, leg)

    def _strip_refusal(self, strip, half: float) -> str:
        """우회 띠가 dock·lane 구역이나 금지 구역에 닿으면 그 까닭."""
        for rect in keepout_rects(self.site, 0.0):
            for c, d in pairwise(strip):
                if segment_rect_distance(c, d, rect) <= half:
                    return f"the detour strip touches the keepout {rect}"
        return ""

    def _return_s(self, a, u, span: float, s: float):
        """줄 위 s부터 끝까지 격자 칸 간격으로 걸으며 처음 만나는 청소 격자 빈칸까지 거리."""
        plan = self._clean_plan
        while s <= span + 1e-9:
            cell = plan.grid.cell((a[0] + u[0] * s, a[1] + u[1] * s))
            if cell is not None and plan.free[cell[1], cell[0]]:
                return s
            s += plan.grid.res
        return None

    # ---- 우회가 끝나면 덮이지 않은 줄 칸만 빈틈으로 적고 복귀점부터 남은 줄을 잇는다 ----
    def _clean_rejoin(self, m, job, leg) -> None:
        d, job.detour = job.detour, None
        k = leg.line
        if d is not None:
            self._clean_note_gaps(m, job, k, d)
        a, b = job.segs[k]
        here = d.back if d is not None else a
        if math.dist(here, b) <= 1e-3:
            job.done.append(k)
            self._event("INFO", "CLEAN_LINE_DONE", f"line {k} ({len(job.done)}/"
                        f"{len(job.segs)})", m.name)
            return
        job.segs[k] = (here, b)
        job.queue.insert(0, k)

    def _clean_note_gaps(self, m, job, k: int, d) -> None:
        """줄 k에서 건너뛴 구간(d.s0~d.s_back) 가운데 덜 닦인 곳을 다음 바퀴의 빈틈으로 남긴다."""
        if d.s_back <= d.s0:
            return
        for gap in self._uncovered(job.segs[k], d):
            job.gaps.append(gap)
            (x0, y0), (x1, y1) = gap
            self._event("INFO", "CLEAN_GAP", f"line {k} ({x0:.3f}, {y0:.3f})-({x1:.3f}, "
                        f"{y1:.3f}), {math.dist(*gap):.2f} m left for the next lap", m.name)

    def _uncovered(self, seg, d) -> list:
        """진행점~복귀점 줄 칸 가운데 받은 위치의 청소 폭에 안 든 칸을 이은 구간들."""
        plan = self._clean_plan
        a, u, _ = self._axis(seg)
        half, step = plan.params.clean_width_m / 2, plan.grid.res
        n = max(1, math.ceil((d.s_back - d.s0) / step - 1e-9))
        runs, lo = [], None
        for i in range(n + 1):
            s = min(d.s0 + i * step, d.s_back)
            q = (a[0] + u[0] * s, a[1] + u[1] * s)
            if not d.trail or _path_gap(q, d.trail) > half:
                lo = s if lo is None else lo
                hi = s
            elif lo is not None:
                runs.append((lo, hi))
                lo = None
        if lo is not None:
            runs.append((lo, hi))
        out = []
        for lo, hi in runs:
            lo, hi = max(lo - step / 2, d.s0), min(hi + step / 2, d.s_back)
            out.append(((a[0] + u[0] * lo, a[1] + u[1] * lo), (a[0] + u[0] * hi, a[1] + u[1] * hi)))
        return out

    def _clean_release(self, m, job, ended: bool) -> None:
        """몸이 둘레에 든 지점은 기록하고, 들었다 나온 지점은 놓는다. goal이 끝나면 둘레 밖은 모두 놓는다.
        그 지점 둘레를 지나야만 나갈 수 있는 막다른 자리에서는 놓지 않는다(놓으면 남이 입구에 선다)."""
        reach, here, plan = self.params.clean_reach_m, (m.x, m.y), self._clean_plan
        for node in self.grants.nodes_of(m.name):
            if node == job.hold_node:
                continue  # 규칙 2로 쥔 지점은 _clean_hold_watch가 놓는다
            if self._gap(m, node) <= reach:
                job.entered.add(node)
            elif node in job.entered or ended:
                if plan is not None and plan.shut_in(here, self.site.node_pose(node), reach):
                    # 막다른 자리를 벗어난 첫 보고에서 놓는다
                    job.entered.add(node)
                    continue
                self.grants.release_node(m.name, node)
                job.entered.discard(node)

    # ---- 조회 ----
    def clean_view(self, robot) -> dict:
        job = self._cleaners.get(robot)
        if job is None:
            return {}
        return {"lap": job.lap, "stage": job.stage, "line": job.leg.line if job.leg else -1,
                "done": list(job.done), "deferred": sorted(job.waiting),
                "skipped": sorted(job.skipped), "lines": len(job.segs), "gaps": len(job.gaps),
                "yields": job.yields, "stuck": job.stuck_count,
                "edges": len(self._clean_plan.edges), "edges_done": list(job.edge_done)}
