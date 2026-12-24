"""judge.py가 부르는 셈(ROS 없이 돈다): 사람과의 거리, 스스로 비킨 구간, 관제에 넘긴 보고, 지점 쥐기, 실제로 뜬 값.
시각은 모두 Gazebo 시각(sim 초)이다. SimClock만 벽시계를 받아 sim 시각으로 옮긴다."""
import gzip
import json
import math
import re
import sys
from bisect import bisect_right
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "tools/nav_bench"))
import metrics as mt  # noqa: E402
import movers as mv  # noqa: E402

BODY = mt.footprint()  # 바퀴까지 든 Nav2 발자국(반폭 5.6 cm). 벽 · 상자 접촉과 같은 몸
PERSON_R = 0.04
TOUCH_M = 0.005  # 이만큼 안이면 닿은 것으로 센다(사람 자리를 0.05 s마다 적는다)
ANSWERS = ("ZONE_MARKED_BLOCKED", "REROUTE", "CLEAN_LINE_DEFERRED", "CLEAN_LINE_SKIPPED")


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


def covers(times, end, hole=5.0, start=None):
    """기록이 start(주면) 전에 시작해 end까지 hole 초 넘는 빈틈 없이 이어졌는지."""
    near = [t for t in times if t <= end]
    return bool(near) and (start is None or near[0] <= start) and all(b - a <= hole for a, b in zip(near, [*near[1:], end], strict=True))


# ---- 사람 ----
def person_track(path):
    """person.csv -> ([(sim 시각, x, y)], Gazebo가 받지 못한 자세 수). 받지 못한 줄(ok 0)은 뺀다."""
    out, missed = [], 0
    with (gzip.open(path, "rt", encoding="utf-8") if str(path).endswith(".gz") else open(path, encoding="utf-8")) as f:
        head = next(f).strip().split(",")
        for line in f:
            cells = line.strip().split(",")
            if len(cells) != len(head):  # 끊긴 마지막 줄
                continue
            row = dict(zip(head, cells, strict=True))
            if row["ok"] != "1":
                missed += 1
                continue
            out.append((float(row["sim_t"]), float(row["x"]), float(row["y"])))
    return out, missed


def person_near(track, person, body=BODY):
    """몸 다각형과 사람 원 사이의 최소 거리(cm)와 그 시각, TOUCH_M 안으로 들어간 시각들. track [(t, x, y, yaw)]."""
    times = [p[0] for p in person]
    low, touches, below = (math.inf, None), [], False
    for t, x, y, yaw in track:
        k = bisect_right(times, t) - 1
        if k < 0 or t - times[k] > 0.5:
            below = False
            continue
        c, poly = person[k][1:3], mv.to_world(body, x, y, yaw)
        d = 0.0 if mv._inside(c, poly) else max(0.0, min(
            mv._seg_dist(c, a, b) for a, b in zip(poly, poly[1:] + poly[:1], strict=True)) - PERSON_R)
        if d < low[0]:
            low = (d, round(t, 1))
        if d <= TOUCH_M and not below:
            touches.append(round(t, 1))
        below = d <= TOUCH_M
    return {"min_cm": round(low[0] * 100, 1) if track and low[1] is not None else None, "min_at_s": low[1],
            "touches": len(touches), "touch_s": touches}


# ---- RobotState ----
def _spans(rows, want):
    """잇달아 want를 만족한 보고 묶음 [[보고, ...]]와 묶음을 끝낸 보고의 시각(끝까지면 마지막 보고)."""
    out = []
    for i, row in enumerate(rows):
        if not want(row):
            continue
        if i and want(rows[i - 1]):
            out[-1][0].append(row)
        else:
            out.append([[row], row[0]])
        out[-1][1] = rows[i + 1][0] if i + 1 < len(rows) else row[0]
    return out


def yield_spans(fsm):
    """RECOVERING이고 local_yield가 찬 구간. fsm [(t, state, local_yield, obstacle_kind)]. 사람 · 로봇 앞 양보와 정체 복구가
    같은 칸을 쓰므로 여기서는 까닭을 가르지 않는다."""
    spans = [(round(g[0][0], 1), round(end - g[0][0], 1), list(dict.fromkeys(r[2] for r in g)))
             for g, end in _spans(fsm, lambda r: r[1] == "RECOVERING" and bool(r[2]))]
    return {"n": len(spans), "total_s": round(sum(s[1] for s in spans), 1), "spans": spans}


def handovers(fsm, events, slack=0.2):
    """BLOCKED · 사람 · local_yield "handover" 보고(로봇이 다 기다리고 관제에 넘김)와 그 뒤 관제의 첫 사건까지 걸린 시간.
    다음 넘김이 시작되기 전의 사건만 답으로 본다. slack은 수신 시각을 sim 시각으로 옮길 때의 어긋남."""
    groups = [g for g, _ in _spans(fsm, lambda r: r[1] == "BLOCKED" and r[3] == "person" and r[2] == "handover")]
    starts, out = [g[0][0] for g in groups], []
    for g, after in zip(groups, [*starts, math.inf][1:], strict=True):
        t0 = g[0][0]
        hit = next(((t, code) for t, _, code, _ in events if code in ANSWERS and t0 - slack <= t < after - slack), None)
        out.append({"t": round(t0, 1), "reports": len(g), "answer": hit and hit[1],
                    "answer_after_s": hit and round(max(0.0, hit[0] - t0), 2)})
    return {"reports": sum(map(len, groups)), "first_s": out[0]["t"] if out else None, "each": out}


# ---- 관제 기록 ----
def records(path):
    """fleet_record.jsonl(또는 .gz)의 줄마다 dict. 파일이 없으면 비고, 끊긴 줄은 뺀다."""
    if not path.exists():
        path = path.with_name(path.name + ".gz")
    if not path.exists():
        return
    with (gzip.open(path, "rt", encoding="utf-8") if path.suffix == ".gz" else open(path, encoding="utf-8")) as f:
        for line in f:
            try:
                yield json.loads(line)
            except ValueError:  # 끊긴 마지막 줄
                continue


def shipped(path):
    """관제가 출고로 알린 주문과 시각(sim 초). 모니터 요약이 없는 판에서도 센다."""
    out = {}
    for r in records(path):
        if r.get("out") == "ReportOrderCmd" and r.get("status") == "SHIPPED":
            out.setdefault(r["order_id"], r["t"])
    return out


def fleet_events(path):
    """fleet_record.jsonl(또는 .gz)의 사건 [(t, 로봇, code, detail)]."""
    out = []
    for r in records(path):
        if r.get("out") == "EventOut":
            out.append((r["t"], r["robot"], r["code"], r["detail"]))
    return out


def node_holds(events):
    """지점 쥐기(yield_takes_nodes): 쥔 사건 "holds <지점> ..."과, 남이 쥔 지점이라 알리기만 한 "stands on <지점>, which ..."."""
    mine = [(t, d) for t, _, code, d in events if code == "LOCAL_YIELD"]
    return {"held": sum(d.startswith("holds ") for _, d in mine), "only_told": sum(d.startswith("stands on ") for _, d in mine),
            "each": [(round(t, 1), d) for t, d in mine if d.startswith(("holds ", "stands on "))]}


# ---- pode_fsm 로그: 규칙이 끼어든 때 ----
DODGE = re.compile(r"\[(\d+\.\d+)\] \[(pode\d)\.pode_fsm\]: PERSON_DODGE (on |off |handover |)(?:mode=(\w+)|why=(\w+) after=([\d.]+)s)")


def dodges(text, robot):
    """규칙이 직접 몬 구간: 끼어든 수, 나온 대응별 수, 넘긴 수, 모두 더한 시간, 그만둔 까닭별 수. yields와 달리 사람 앞만 센다."""
    out = {"n": 0, "modes": {}, "handed": 0, "drove_s": 0.0, "ended": {}}
    for _, who, what, mode, why, after in DODGE.findall(text):
        if who != robot:
            continue
        out["n"] += what == "on "
        out["handed"] += what == "handover "
        if mode and what != "handover ":
            out["modes"][mode] = out["modes"].get(mode, 0) + 1
        if why:
            out["ended"][why] = out["ended"].get(why, 0) + 1
            out["drove_s"] = round(out["drove_s"] + float(after), 1)
    return out


# ---- 라이다의 움직임만으로 사람으로 본 것(person_dodge_movers): 참 위치로 무엇이었는지 가린다 ----
MOVER = re.compile(r"\[(\d+\.\d+)\] \[(pode\d)\.pode_fsm\]: (?:(PERSON_MOVER) at=|PERSON_DODGE on mode=\w+ person=)"
                   r"\((-?[\d.]+),(-?[\d.]+)\)(?(3)| by=lidar)")
MATCH_M = 0.06  # 물체의 테두리에서 이만큼 안이면 그 물체다: 로봇의 위치 추정 오차(4 cm쯤)와 가까운 면으로 어림한 중심의 오차


def what_is_at(xy, person, robots):
    """xy에 참으로 있던 것: "person" · 다른 로봇의 이름 · "still"(움직이는 것이 없음). person (x, y) 또는 None, robots {이름: (x, y)}."""
    near = [(math.dist(xy, person) - PERSON_R, "person")] if person else []
    near += [(math.dist(xy, at) - 0.085, name) for name, at in robots.items()]  # 몸이 도는 반지름
    gap, name = min(near, default=(math.inf, "still"))
    return name if gap <= MATCH_M else "still"


def movers(text, robot, person_at, robots_at, sim=float):
    """found: 새로 사람으로 본 수, drove: 그것 때문에 규칙이 끼어든 수. 각각 사람 · 다른 로봇 · 가만히 있는 것으로 나눈다.
    person_at(t) · robots_at(t): sim 시각의 참 위치. 기록이 빈 것(None)이 있어 가만히 있는 것인지 알 수 없으면 "unknown".
    sim: 로그의 벽시계를 sim 시각으로."""
    out = {k: {"person": 0, "robot": 0, "still": 0, "unknown": 0} for k in ("found", "drove")} | {"each": []}
    for wall, who, found, x, y in MOVER.findall(text):
        if who != robot:
            continue
        t, xy = sim(float(wall)), (float(x), float(y))
        person, robots = person_at(t), {n: at for n, at in robots_at(t).items() if n != robot}
        what = what_is_at(xy, person, {n: at for n, at in robots.items() if at})
        if what == "still" and None in (person, *robots.values()):
            what = "unknown"
        out["found" if found else "drove"][what if what in ("person", "still", "unknown") else "robot"] += 1
        out["each"].append((round(t, 1), "found" if found else "drove", *xy, what))
    return out


# ---- 뜬 값 ----
def live_problems(text, dodge, movers=None, loc_watch=None, margin=None, carriers=("pode1", "pode2"), cleaner="pode3"):
    """로봇마다 켠 값이 실제로 떴는지(live_params.txt). 틀린 것 목록(비면 맞음). None인 스위치는 보지 않는다(그 스위치가 생기기 전의 판)."""
    got = {}
    for line in text.splitlines():
        parts = line.split(" ", 2)
        if len(parts) == 3:
            m = re.search(r"value is: (\S+)", parts[2])
            got[parts[0], parts[1].split(":", 1)[1]] = m[1] if m else None
    if not got:
        return ["no live params"]
    bad = []
    for r in (*carriers, cleaner):
        want = {"vision_link": "True", "person_dodge": str(bool(dodge))}
        if movers is not None:
            want["person_dodge_movers"] = str(bool(movers))
        if loc_watch is not None:
            want["loc_watch"] = str(loc_watch == "1")
        if margin is not None:  # 선 로봇 둘레 여유는 청소 로봇이 계획할 때만
            want["pass_margin_m"] = str(float(margin) if r == cleaner else 0.0)
        if r in carriers:
            want.update({"progress_checker.plugin": "nav2_controller::PoseProgressChecker",
                         "progress_checker.movement_time_allowance": "3.0", "GridBased.plugin": "nav2_smac_planner::SmacPlanner2D"})
        bad += [f"live params: {r} {k}={got.get((r, k))} (want {v})" for k, v in want.items() if got.get((r, k)) != v]
    return bad
