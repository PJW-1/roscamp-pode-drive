# ---- 판정 이름 ----
import math
from dataclasses import dataclass

FRESH, SAME, OFF, OTHER = "fresh", "same", "off", "other"
KEEP, BLOCKED, SILENT, SHORTER = "keep", "blocked", "silent", "shorter"
OPEN, UNKNOWN = "open", "unknown"


# ---- 규칙 값 ----
@dataclass(frozen=True)
class Rules:
    same_route_m: float = 0.20
    off_route_m: float = 0.30
    shorter_m: float = 0.30
    shorter_ratio: float = 0.2
    same_goal_m: float = 0.05


DEFAULT = Rules()


# ---- 전역 비용 지도 격자 ----
@dataclass(frozen=True)
class Grid:
    origin_x: float
    origin_y: float
    yaw: float
    resolution: float
    width: int
    height: int
    data: object


# ---- 꺾은선의 길이와 거리 ----
def length(line) -> float:
    return sum(math.dist(a, b) for a, b in zip(line, line[1:], strict=False))


def _to_segment(p, a, b) -> float:
    dx, dy = b[0] - a[0], b[1] - a[1]
    span = dx * dx + dy * dy
    t = 0.0 if span == 0.0 else ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / span
    t = min(1.0, max(0.0, t))
    return math.dist(p, (a[0] + t * dx, a[1] + t * dy))


def distance_to(line, p) -> float:
    if len(line) == 1:
        return math.dist(p, line[0])
    return min(_to_segment(p, a, b) for a, b in zip(line, line[1:], strict=False))


def _nearest(line, p) -> int:
    return min(range(len(line)), key=lambda i: math.dist(line[i], p))


# ---- 처음 보기: 지켜 둔 길의 남은 부분과 새 길 ----
def first_look(kept, kept_goal, new, goal, rules: Rules = DEFAULT) -> tuple[str, int]:
    if not kept or not new or kept_goal is None:
        return FRESH, 0
    if math.dist(kept_goal, goal) >= rules.same_goal_m:
        return FRESH, 0
    start = _nearest(kept, new[0])
    rest = kept[start:]
    if len(rest) < 2:
        return FRESH, start
    if distance_to(rest, new[0]) > rules.off_route_m:
        return OFF, start
    if max(distance_to(rest, p) for p in new) < rules.same_route_m:
        return SAME, start
    return OTHER, start


# ---- 다음 보기: 다른 길이면 막힘과 길이를 본다 ----
def second_look(rest, new, valid, rules: Rules = DEFAULT) -> str:
    if valid is None:
        return SILENT
    if not valid:
        return BLOCKED
    old = length(rest)
    if length(new) < old - max(rules.shorter_m, rules.shorter_ratio * old):
        return SHORTER
    return KEEP


# ---- 막힘: 남은 길의 칸 가운데 planner가 지나가지 못하는 칸 ----
def check_route(grid, route, blocked_cost: int = 99):
    if grid is None or abs(grid.yaw) > 1e-9:
        return UNKNOWN
    for x, y in route[:-1]:
        mx = math.floor((x - grid.origin_x) / grid.resolution)
        my = math.floor((y - grid.origin_y) / grid.resolution)
        if not (0 <= mx < grid.width and 0 <= my < grid.height):
            return x, y, None
        cost = grid.data[my * grid.width + mx]
        if cost >= blocked_cost:
            return x, y, cost
    return OPEN


def distance_ahead(route, found):
    """길의 시작(로봇)에서 막힌 점까지 길을 따라 잰 거리. 막힘이 아니면 None."""
    if not _blocked(found):
        return None
    return length(route[:route.index(found[:2]) + 1])


# ---- 묵은 비용 지도 ----
def stale(received_s: float, now_s: float, timeout_s: float) -> bool:
    return now_s - received_s > timeout_s


# ---- 시간 조건(스위치 timed, 기본 꺼짐) ----
HELD, NO_RETURN, REMEMBERED = "held", "no return", "remembered"
NEAR = "near"  # 가까운 막힘이라 hold_s 대신 near_hold_s만 기다리고 바꿈
NOTES = {HELD: "the block has not lasted hold_s yet",
         NO_RETURN: "the route it left has not been clean for hold_s",
         REMEMBERED: "the new plan passes a spot that was blocked within memory_s",
         NEAR: "the block is within near_block_m"}


@dataclass(frozen=True)
class Timing:
    # 12-14 실물 bag: 전역 costmap 약 2 s 간격, 요청 약 1.1 s 간격(docs/keeper_timed_1214/)
    hold_s: float = 2.0
    return_s: float = 10.0
    memory_s: float = 20.0
    memory_m: float = 0.10
    near_block_m: float = 0.0  # 0이면 끔
    near_skip_m: float = 0.10  # 이보다 가까운 막힘은 로봇이 선 자리로 보고 hold_s를 따른다
    near_hold_s: float = 0.5  # 가까운 막힘을 인정하는 시간(막힌 지도를 받은 때부터)

    def __post_init__(self):
        for name in ("hold_s", "return_s", "memory_s", "memory_m", "near_block_m",
                     "near_skip_m", "near_hold_s"):
            value = getattr(self, name)
            if not value >= 0.0:  # NaN도 거른다
                raise ValueError(f"{name} must be 0 or more, got {value}")


def _blocked(found) -> bool:
    return isinstance(found, tuple)


class Timed:
    """시간 조건 셋의 상태. 시각은 모두 같은 시계의 초."""

    def __init__(self, timing: Timing = Timing(), rules: Rules = DEFAULT):
        self.timing, self.rules = timing, rules
        self.spots = []  # (x, y, 마지막으로 본 시각)
        self._blocked_since = None  # 막힘을 처음 본 요청
        self._shown_since = None  # 그 막힘이 처음 보인 지도를 받은 때
        self._left = None  # (떠난 길, 바꾼 시각)
        self._clean_since = None

    # ---- 지켜 둔 길이 바뀜 ----
    def same(self):
        self._blocked_since = self._shown_since = None

    def fresh(self):
        self.same()
        self._left = self._clean_since = None

    def changed(self, verdict, left, now_s):
        self.same()
        if verdict in (BLOCKED, SHORTER) and len(left) >= 2:
            self._left = (list(left), now_s)
            self._clean_since = now_s if verdict == SHORTER else None
        else:
            self._left = self._clean_since = None

    def answered(self, look, verdict, rest, now_s):
        """답을 돌려준 요청만 알린다(rest = 그때의 남은 길)."""
        if look == SAME:
            self.same()
        elif look not in (OFF, OTHER):
            self.fresh()
        elif verdict != KEEP:
            self.changed(verdict, rest, now_s)

    # ---- ② 떠난 길의 남은 부분(return_s 동안만) ----
    def left_rest(self, robot, now_s):
        if self._left is None or now_s - self._left[1] >= self.timing.return_s:
            return None
        line = self._left[0]
        return line[_nearest(line, robot):]

    def _returning(self, new, left) -> bool:
        far = [p for p in new if math.dist(p, new[0]) > self.rules.off_route_m]
        return bool(far) and max(distance_to(left, p) for p in far) < self.rules.same_route_m

    # ---- ③ 막혔던 자리 ----
    def _spot(self, found, now_s):
        if not _blocked(found) or found[2] is None:
            return
        here = (found[0], found[1])
        self.spots = [s for s in self.spots if math.dist(s[:2], here) > self.timing.memory_m]
        self.spots.append((*here, now_s))

    # ---- 앞 요청 뒤에 온 지도를 온 순서대로: 막힘이 처음 보인 때를 잡고, 깨끗하면 지운다 ----
    def seen(self, found, map_s):
        if found == OPEN:
            self._shown_since = None
        elif _blocked(found) and self._shown_since is None:
            self._shown_since = map_s

    # ---- 가까운 막힘: 로봇이 선 자리가 아니고 near_hold_s 동안 이어짐 ----
    def _near(self, ahead, now_s) -> bool:
        t = self.timing
        return (t.near_block_m > 0.0 and ahead is not None
                and t.near_skip_m <= ahead <= t.near_block_m
                and now_s - self._shown_since >= t.near_hold_s)

    # ---- 판정 하나에 시간 조건 걸기(map_s = 전역 지도를 받은 때, 모르면 now_s) ----
    def judge(self, verdict, found, new, now_s, left_found=UNKNOWN, ahead=None, map_s=None):
        t = self.timing
        self.spots = [s for s in self.spots if now_s - s[2] < t.memory_s]
        self._spot(found, now_s)
        self._spot(left_found, now_s)
        if _blocked(found) or verdict == BLOCKED:
            if self._blocked_since is None:
                self._blocked_since = now_s
            if self._shown_since is None:
                self._shown_since = now_s if map_s is None else map_s
        elif found == OPEN:
            self.same()
        left = self.left_rest(new[0], now_s) if new else None
        if left is not None:
            if _blocked(left_found):
                self._clean_since = None
            elif left_found == OPEN and self._clean_since is None:
                self._clean_since = now_s
        if verdict == BLOCKED and now_s - self._blocked_since < t.hold_s:
            return (verdict, NEAR) if self._near(ahead, now_s) else (KEEP, HELD)
        # ②는 "짧음" 되돌아감에만 건다. 지금 길이 hold_s 넘게 막혔으면 바로 바꾼다(반응 hold_s + 1 s)
        if verdict == SHORTER and left is not None and self._returning(new, left):
            if self._clean_since is None or now_s - self._clean_since < t.hold_s:
                return KEEP, NO_RETURN
        if verdict == SHORTER and any(distance_to(new, s[:2]) <= t.memory_m for s in self.spots):
            return KEEP, REMEMBERED
        return verdict, None


# ---- 요청 하나의 판정(노드와 bag 재생이 같이 쓴다) ----
@dataclass(frozen=True)
class Choice:
    look: str  # first_look 결과
    verdict: str  # FRESH · SAME이면 그대로, KEEP이면 남은 길을 돌려줌, 그 밖은 새 길로 바꿈
    start: int  # 남은 길이 시작하는 지켜 둔 길의 점
    found: object  # 남은 길 막힘(OPEN · UNKNOWN · (x, y, 값))
    note: str | None  # 시간 조건이 바꿈을 막은 까닭(HELD · NO_RETURN · REMEMBERED) 또는 NEAR


def choose(kept, kept_goal, new, goal, grid, grid_old: bool, now_s: float,
           rules: Rules = DEFAULT, blocked_cost: int = 99, timed=None, maps=()) -> Choice:
    # maps: 앞 요청 때의 지도와 그 뒤에 온 지도 [(격자, 받은 때)], 끝이 grid
    look, start = first_look(kept, kept_goal, new, goal, rules)
    if look not in (OFF, OTHER):
        return Choice(look, look, start, UNKNOWN, None)
    rest = kept[start:]
    found = UNKNOWN
    if look == OFF:
        verdict = OFF
    else:
        found = UNKNOWN if grid_old else check_route(grid, rest, blocked_cost)
        valid = None if found == UNKNOWN else found == OPEN
        verdict = second_look(rest, new, valid, rules)
    note = None
    if timed is not None:
        left = timed.left_rest(new[0], now_s)
        left_found = (UNKNOWN if left is None or grid_old
                      else check_route(grid, left, blocked_cost))
        if found != UNKNOWN and timed.timing.near_block_m > 0.0:
            for shown, at_s in maps[:-1]:
                timed.seen(check_route(shown, rest, blocked_cost), at_s)
        verdict, note = timed.judge(verdict, found, new, now_s, left_found,
                                    distance_ahead(rest, found),
                                    maps[-1][1] if maps else None)
    return Choice(look, verdict, start, found, note)
