"""단계 4(README 2.4) 판정에 더한 셈. judge.py가 부른다. 시각은 모두 Gazebo 시각(sim 초)이다: bag 수신 · controller_server
로그의 벽시계는 SimClock(참 자세 머리글 시각과 수신 시각의 짝)으로 옮기고, person.csv는 sim 시각 칸을 쓴다.
- 감싸개 상태(closing_guard/state): 마지막 글이 STALE_S(0.5 s)보다 오래되면 idle(pode_fsm과 같은 규칙)
- (e) 서로 막힘: 두 로봇이 1.0 m 안, 서로의 정면 ±60° 안, 둘 다 goal을 가진 채(RobotState.current_goal이 있고 state가
  MOVING · RECOVERING · BLOCKED · WAITING), 둘 다 서서(참 자세 속도 < 0.01 m/s) 15 s 넘게 함께
- (f) 정체 잘못 처리: 감싸개가 stop · dodge · wait인 동안 pode_fsm이 RECOVERING으로 들거나 local_yield가 생김, 또는
  controller_server가 "Failed to make progress". 감싸개 구간 시작에서 10 s(FSM) · 20 s(진행 검사) 뒤의 것은 따로 센다
- 기록만: 사람과 닿음(몸 다각형과 사람 원 0.005 m 이하), 멈춤 · 비키기 횟수, 마주 본 만남(0.6 m 안, 서로 정면 ±60°)"""
import math
import re
from bisect import bisect_right

STALE_S = 0.5
HOLD = ("stop", "dodge", "wait")
GOAL_STATES = ("MOVING", "RECOVERING", "BLOCKED", "WAITING")
FRONT = math.radians(60.0)
STEP = 0.1
PROGRESS = re.compile(r"\[(\d+\.\d+)\] \[(pode\d)\.controller_server\]: .*Failed to make progress")
CLOSING = re.compile(r"\[(\d+\.\d+)\] \[(pode\d)\.controller_server\]: (CLOSING_\w+)(.*)")


# ---- 시계 ----
class SimClock:
    """(수신 벽시계, Gazebo 시각) 짝으로 벽시계를 sim 시각으로 옮긴다(앞뒤 짝 사이를 곧게 잇고, 끝 밖은 끝 짝에서 1:1)."""

    def __init__(self, pairs):
        self.pairs = sorted(pairs)
        self.walls = [p[0] for p in self.pairs]

    def __call__(self, wall):
        if not self.pairs:
            return wall
        k = bisect_right(self.walls, wall)
        if k == 0:
            return self.pairs[0][1] - (self.pairs[0][0] - wall)
        if k == len(self.pairs):
            return self.pairs[-1][1] + (wall - self.pairs[-1][0])
        (w0, s0), (w1, s1) = self.pairs[k - 1], self.pairs[k]
        return s0 + (s1 - s0) * (wall - w0) / (w1 - w0) if w1 > w0 else s0


# ---- 감싸개 상태 ----
def state_at(rows, t, stale=STALE_S):
    """rows [(t, 글)]에서 t의 값(마지막 글이 stale보다 오래되면 "idle")."""
    k = bisect_right([r[0] for r in rows], t) - 1
    if k < 0 or (stale is not None and t - rows[k][0] > stale):
        return "idle"
    return rows[k][1]


def hold_spans(rows, stale=STALE_S):
    """감싸개가 stop · dodge · wait인 구간 [(시작, 끝, {종류: 횟수})]. 사이가 stale보다 벌어지면 끊는다."""
    spans, cur = [], None
    for i, (t, s) in enumerate(rows):
        nxt = rows[i + 1][0] if i + 1 < len(rows) else t + stale
        end = min(nxt, t + stale)
        if s in HOLD:
            if cur and t <= cur[1] + 1e-9:
                cur[1] = end
                if cur[3] != s:
                    cur[2][s] = cur[2].get(s, 0) + 1
                cur[3] = s
            else:
                cur = [t, end, {s: 1}, s]
                spans.append(cur)
        else:
            cur = None
    return [(a, b, kinds) for a, b, kinds, _ in spans]


def counts(rows):
    """멈춤 · 비키기로 들어간 횟수와 머문 시간."""
    out = {"stop": 0, "dodge": 0, "stop_s": 0.0, "dodge_s": 0.0, "wait_s": 0.0}
    prev, prev_t = "idle", None
    for i, (t, s) in enumerate(rows):
        before = prev if prev_t is not None and t - prev_t <= STALE_S else "idle"
        if s in ("stop", "dodge") and before != s:
            out[s] += 1
        if s in HOLD:
            nxt = rows[i + 1][0] if i + 1 < len(rows) else t + STALE_S
            out[f"{s}_s"] += min(nxt - t, STALE_S)
        prev, prev_t = s, t
    return {k: round(v, 1) if isinstance(v, float) else v for k, v in out.items()}


# ---- (f) 정체 잘못 처리 ----
def entries(fsm):
    """pode_fsm이 양보 · 복구로 든 시각들: state가 RECOVERING이 되거나 local_yield가 비었다가 생김."""
    out, was = [], False
    for t, state, step, _ in fsm:
        now = state == "RECOVERING" or bool(step)
        if now and not was:
            out.append((t, state, step))
        was = now
    return out


def misjudged(guard, fsm, progress_times, fsm_cap=10.0, progress_cap=20.0, join_s=1.0):
    """상한은 감싸개 구간이 join_s(1 s, pode_fsm 정체 규칙 · 진행 검사 뒤 1 s 봐주기) 안으로 다시 이어진 사슬의 처음부터 잰다
    (잠깐 idle이 끼어도 봐준 시간이 새로 시작되지 않게)."""
    spans = hold_spans(guard)
    first, chain = [], None
    for a, b, _ in spans:
        chain = chain if chain is not None and a - first[-1][1] <= join_s else a
        first.append((chain, b))

    def inside(t):
        return next((first[k][0] for k, (a, b, _) in enumerate(spans) if a <= t <= b), None)
    out = {"fsm": [], "fsm_after_cap": [], "progress": [], "progress_after_cap": [], "progress_within_1s_after": []}
    for t, state, step in entries(fsm):
        a = inside(t)
        if a is not None:
            out["fsm_after_cap" if t - a > fsm_cap else "fsm"].append(round(t, 1))
    for t in progress_times:
        a = inside(t)
        if a is not None:
            out["progress_after_cap" if t - a > progress_cap else "progress"].append(round(t, 1))
        elif any(b < t <= b + 1.0 for _, b, _ in spans):
            out["progress_within_1s_after"].append(round(t, 1))
    return out


def log_events(text):
    """controller_server 로그: 로봇마다 진행 검사 실패 시각, CLOSING_* 줄 수와 비키기 종류."""
    progress, closing = {}, {}
    for m in PROGRESS.finditer(text):
        progress.setdefault(m[2], []).append(float(m[1]))
    for m in CLOSING.finditer(text):
        c = closing.setdefault(m[2], {})
        c[m[3]] = c.get(m[3], 0) + 1
        if m[3] == "CLOSING_DODGE":
            k = re.search(r"kind=(\S+)", m[4])
            key = f"kind={k[1] if k else '?'}"
            c[key] = c.get(key, 0) + 1
    return progress, closing


# ---- 자세 ----
def resample(track, step=STEP):
    """참 자세 [(t, x, y, yaw)]를 step의 배수 시각 칸 {n: (x, y, yaw, 속도)}로. 속도는 앞뒤 0.5 s 사이 옮긴 거리로 잰다."""
    if len(track) < 2:
        return {}
    times = [p[0] for p in track]
    out = {}
    for n in range(math.ceil(times[0] / step), math.floor(times[-1] / step) + 1):
        t = n * step
        k = max(0, min(bisect_right(times, t) - 1, len(track) - 1))
        a = track[max(0, bisect_right(times, t - 0.5) - 1)]
        b = track[min(len(track) - 1, bisect_right(times, t + 0.5))]
        speed = math.dist(a[1:3], b[1:3]) / (b[0] - a[0]) if b[0] > a[0] else 0.0
        out[n] = (*track[k][1:4], speed)
    return out


def facing(p, q, cone=FRONT):
    """p가 q를 정면 ±cone 안에 둠."""
    bearing = math.atan2(q[1] - p[1], q[0] - p[0])
    return abs(math.remainder(bearing - p[2], math.tau)) <= cone


def episodes(flags, gap=1.0, step=STEP):
    """칸 번호 목록에서 이어진 구간 [(시작 s, 길이 s)]. gap 초 안의 끊김은 잇는다."""
    out = []
    for n in sorted(flags):
        if out and n * step - (out[-1][0] + out[-1][1]) <= gap:
            out[-1][1] = n * step - out[-1][0]
        else:
            out.append([n * step, 0.0])
    return [(round(a, 1), round(d, 1)) for a, d in out]


def pairs(truth, fsm, near_m=1.0, meet_m=0.6, still=0.01, block_s=15.0):
    """(e) 서로 막힘 구간과 마주 본 만남. truth {로봇: [(t, x, y, yaw)]}, fsm {로봇: [(t, state, local_yield, goal)]}."""
    grid = {r: resample(tr) for r, tr in truth.items()}
    stamps = {r: [f[0] for f in rows] for r, rows in fsm.items()}
    robots = sorted(grid)
    block, meet = [], []
    for i, a in enumerate(robots):
        for b in robots[i + 1:]:
            stuck, faced = [], []
            for n, p in grid[a].items():
                q = grid[b].get(n)
                if q is None or math.dist(p[:2], q[:2]) > near_m or not (facing(p, q) and facing(q, p)):
                    continue
                if math.dist(p[:2], q[:2]) <= meet_m:
                    faced.append(n)
                t = n * STEP
                goals = all(has_goal(fsm.get(r, []), t, stamps.get(r)) for r in (a, b))
                if goals and p[3] < still and q[3] < still:
                    stuck.append(n)
            block += [(f"{a}:{b}", s, d) for s, d in episodes(stuck, gap=STEP * 1.5) if d > block_s]
            meet += [(f"{a}:{b}", s, d) for s, d in episodes(faced)]
    return block, meet


def has_goal(fsm, t, stamps=None):
    k = bisect_right(stamps if stamps is not None else [f[0] for f in fsm], t) - 1
    return k >= 0 and fsm[k][1] in GOAL_STATES and bool(fsm[k][3])


# ---- 사람 ----
def person_track(path):
    """person.csv -> ([(sim 시각, x, y)], Gazebo가 받지 못한 자세 수). 받지 못한 줄(ok 0)은 빼서 그 자리에 있었다고 치지 않는다."""
    import gzip
    out, missed = [], 0
    with (gzip.open(path, "rt", encoding="utf-8") if str(path).endswith(".gz") else open(path, encoding="utf-8")) as f:
        head = next(f).strip().split(",")
        for line in f:
            row = dict(zip(head, line.strip().split(","), strict=True))
            if row.get("ok", "1") != "1":
                missed += 1
                continue
            out.append((float(row["sim_t"]), float(row["x"]), float(row["y"])))
    return out, missed


def person_hits(track, person, body, to_world, inside, seg_dist, r=0.04, limit=0.005):
    """몸 다각형과 사람 원 사이가 limit 이하로 들어간 시각들(sim 시각, track · person이 같은 시계)."""
    times = [p[0] for p in person]
    out, below = [], False
    for t, x, y, yaw in track:
        k = bisect_right(times, t) - 1
        if k < 0 or t - times[k] > 0.5:
            below = False
            continue
        c = person[k][1:3]
        poly = to_world(body, x, y, yaw)
        d = 0.0 if inside(c, poly) else max(0.0, min(seg_dist(c, a, b) for a, b in zip(poly, poly[1:] + poly[:1],
                                                                                      strict=False)) - r)
        if d <= limit and not below:
            out.append(round(t, 2))
        below = d <= limit
    return out


# ---- 뜬 값 ----
SHIM = "pode_closing_guard::ClosingGuardShim"
GUARD_PC = "pode_closing_guard::GuardProgressChecker"
ROTATION = "nav2_rotation_shim_controller::RotationShimController"


def live_values(text):
    out = {}
    for line in text.splitlines():
        parts = line.split(" ", 2)
        if len(parts) == 3:
            m = re.search(r"value is: (\S+)", parts[2])
            out[(parts[0], parts[1].split(":", 1)[1])] = m[1] if m else None
    return out


def live_problems(text, arm, carriers=("pode1", "pode2"), cleaner="pode3"):
    """칸이 바라는 플러그인이 실제로 떴는지. 틀린 것 목록(비면 맞음)."""
    got, bad = live_values(text), []
    if not got:
        return ["no live params"]
    a3g = "FollowPathMPPI_G_settle_A3_e_f_g"
    for r in (*carriers, cleaner):
        want = {f"{a3g}.plugin": ROTATION if arm == "off" else SHIM}
        pose = "nav2_controller::PoseProgressChecker" if r in carriers else "nav2_controller::SimpleProgressChecker"
        if arm == "off":
            want["progress_checker.plugin"] = pose
        else:
            want.update({f"{a3g}.closing_guard_mode": arm, f"{a3g}.closing_guard_inner_controller": ROTATION,
                         "progress_checker.plugin": GUARD_PC, "progress_checker.closing_guard_inner_progress_checker": pose})
        if r in carriers:
            want["progress_checker.movement_time_allowance"] = "3.0"
            want["GridBased.plugin"] = "nav2_smac_planner::SmacPlanner2D"
        bad += [f"{r} {k}={got.get((r, k))} (want {v})" for k, v in want.items() if got.get((r, k)) != v]
    return bad
