"""곧은 후진으로 안 풀리는 자리를 씨앗을 정해 무작위로 찾는다(계산만). find_spots.py <종류 left|right|between|zigzag|front> <초> [씨앗]  (README.md 2절)
바탕: 동쪽 남쪽 진열대의 북쪽 면이나 북쪽 진열대의 남쪽 면에 몸 옆이 붙어, 중심이 BLOCKED_M 안이라 계획기가 출발하지 못하는 자세. 거기에 상자를 놓는다.
움직임 목록(fixed_moves.MOVES)과 어느 칸의 결과도 보지 않고, way_out.py의 고르게 나눈 격자만 쓴다."""
import math
import random
import sys
import time

import way_out as w
from fleet_core.agent_recovery import drive
from fleet_core.agent_recovery.view import inside_held

fl, hc = w.fl, w.hc
BACKS = [leg for leg in w.MOVES if leg.way < 0]
NEAR_M = 0.05  # 상자와 몸의 틈(pick.py의 규칙 그대로). 6 cm보다 좁으면 관제 검사(여유 3 cm)가 가장 짧은 후진(3 cm)도 거절한다
STRAIGHT = [drive.Leg(-1, m / 100) for m in range(3, 16)]
# 한 단계로 할 수 있는 것을 촘촘히: 후진 1 cm · 5도, 전진 5 cm · 10도, 돌아서 전진 15도. 지그재그 자리는 이 가운데 하나로도 못 나가야 한다
SINGLES = [drive.Leg(way, m / 100, math.radians(b)) for way, ms, step in ((-1, range(3, 16), 5), (1, range(10, 31, 5), 10)) for m in ms
           for b in range(-90, 91, step) if abs(math.radians(b)) <= m / 100 / drive.BEND_R_M]
SINGLES += [drive.Leg(1, m / 100, 0.0, math.radians(t)) for m in (10, 20) for t in range(-180, 181, 15) if abs(t) >= 20]


def base(kind, rng):
    """진열대에 2 ~ 4 mm까지 붙고 중심이 BLOCKED_M 안인 자세. 기울기는 +면 앞이 진열대 쪽이다."""
    while True:
        south, east = rng.random() < 0.5, rng.random() < 0.7
        tilt = math.radians(rng.uniform(-28, -21) if kind == "front" else rng.uniform(16, 45))
        c, s = math.cos(tilt), math.sin(tilt)
        off = max(px * s + abs(py) * c for px, py in fl.BODY) + rng.uniform(0.002, 0.004)
        # 앞으로 빠지는 자리는 뒤 모서리가 먼저 닿아 중심이 더 멀다: 출발 칸이 막히는 것은 believed로 만든다(README.md 2절)
        if off <= (0.073 if kind == "front" else w.BLOCKED_M):
            break
    x = rng.uniform(1.30, 1.50) if south else rng.uniform(1.10, 1.50)
    yaw = (0.0 if east else math.pi) + tilt * (-1 if south == east else 1)
    return round(x, 3), round((0.404 + off) if south else (0.754 - off), 3), round(math.degrees(math.remainder(yaw, math.tau)))


def box(rng, pose, side, gap):
    """로봇 바로 뒤에서 옆으로 side만큼 비킨 상자. 몸과의 틈이 gap이 될 때까지 앞뒤로 민다. 방향은 로봇을 따르거나 옆으로 눕힌 것."""
    yaw = math.radians(pose[2])
    c, s = math.cos(yaw), math.sin(yaw)
    turn = pose[2] + rng.choice((0, 90)) + rng.choice((0, 0, -20, 20))
    body, near, far = fl.body_at(pose[0], pose[1], yaw), 0.05, 0.40

    def at(d):
        return pose[0] - c * d - s * side, pose[1] - s * d + c * side
    for _ in range(14):
        mid = (near + far) / 2
        if fl.gap(fl.rect_at(*at(mid), *fl.BOX[:2], math.radians(turn)), body) < gap:
            near = mid
        else:
            far = mid
    x, y = at(far)
    return {"kind": "box", "at": [round(x, 3), round(y, 3), round((turn + 90) % 180 - 90)]}


def make(kind, rng):
    pose = base(kind, rng)
    if kind == "zigzag":  # 바로 뒤에 하나, 그 뒤 반대쪽에 하나
        side, yaw = rng.choice((-1, 1)), math.radians(pose[2])
        first = box(rng, pose, side * rng.uniform(0.03, 0.12), rng.uniform(NEAR_M + 0.001, NEAR_M + 0.045))
        d, lat, c, s = rng.uniform(0.18, 0.42), -side * rng.uniform(0.02, 0.20), math.cos(yaw), math.sin(yaw)
        turn = pose[2] + rng.choice((0, 90, 20, -20, 70, 110))
        return {"pose": list(pose), "objects": [first, {"kind": "box", "at": [round(pose[0] - c * d - s * lat, 3), round(pose[1] - s * d + c * lat, 3), round((turn + 90) % 180 - 90)]}]}
    if kind != "between":
        behind = {"left": rng.uniform(0.02, 0.12), "right": -rng.uniform(0.02, 0.12)}.get(kind, rng.uniform(-0.10, 0.10))
        case = {"pose": list(pose), "objects": [box(rng, pose, behind, rng.uniform(NEAR_M + 0.001, NEAR_M + 0.009))]}
        if kind == "front":  # 믿는 자리가 진열대 쪽으로 1.5 cm 틀림: 위치 확인이 틀렸다고 보는 크기보다 작다
            case["believed"] = [0.0, -0.015 if pose[1] < 0.579 else 0.015]
        return case
    # 가까운 상자는 바로 뒤에, 다른 상자는 뒤 반대쪽이나 옆 · 앞에
    side = rng.choice((-1, 1))
    put = [box(rng, pose, side * rng.uniform(0.04, 0.12), rng.uniform(NEAR_M + 0.001, NEAR_M + 0.009))]
    if rng.random() < 0.5:
        put.append(box(rng, pose, -side * rng.uniform(0.02, 0.14), rng.uniform(0.07, 0.18)))
    else:
        yaw, a, r = math.radians(pose[2]), rng.uniform(-math.pi / 2, math.pi / 2), rng.uniform(0.14, 0.24)
        put.append({"kind": "box", "at": [round(pose[0] + r * math.cos(yaw + a), 3), round(pose[1] + r * math.sin(yaw + a), 3), rng.choice((0, 30, 60, 90, -30, -60))]})
    return {"pose": list(pose), "objects": put}


def fits(case, boxes):
    x, y, deg = case["pose"]
    pose, own = (x, y, math.radians(deg)), w.solids(case, boxes)[1]
    lay = list(boxes.values())
    return (fl.clear_of(fl.body_at(*pose), {}, boxes=lay, static_m=0.0015, box_m=0.005, fixed_m=None)
            and all(fl.clear_of(p, {"r": pose}, boxes=lay, robot_m=NEAR_M, static_m=0.0) for p in own)
            and all(fl.gap(a, b) > 0.005 for i, a in enumerate(own) for b in own[i + 1:]))


def right_kind(kind, case, site, boxes):
    polys, _ = w.solids(case, boxes)
    x, y, deg = case["pose"]
    pose, truth = (x, y, math.radians(deg)), w.Truth(polys)

    def out(leg):
        end = drive.place(pose, drive.road(leg)[-1])
        return truth.ok(pose, leg) and truth.room(end) >= w.OPEN_M
    off = case.get("believed") or (0.0, 0.0)
    f = hc.frame(site, pose, (x + off[0], y + off[1], pose[2]), polys)
    # 10 cm 곧은 후진은 몸이 실제로 닿는다. 지그재그가 아니면 곧은 후진은 어느 길이로도 관제 검사를 통과하지 못한다
    if truth.ok(pose, drive.Leg(-1, 0.10)) or (kind != "zigzag" and any(not drive.check(f, (leg,), inside_held) for leg in STRAIGHT)):
        return False
    free = [leg for leg in BACKS if out(leg)]
    passes = [leg for leg in BACKS if not drive.check(f, (leg,), inside_held)]
    if kind == "front":
        return not passes
    if kind in ("between", "zigzag"):  # 움직일 수는 있지만, 한 단계로는 돌 수 있는 자리에 못 간다(관제 검사로. between은 way_out.py의 성긴 격자, zigzag은 촘촘한 격자)
        ones = w.MOVES if kind == "between" else SINGLES
        return bool(passes) and not any(truth.room(drive.place(pose, drive.road(leg)[-1])) >= w.RING_M and not drive.check(f, (leg,), inside_held) for leg in ones)
    return len({leg.bend > 0 for leg in passes if leg.bend}) == 1 and bool(set(passes) & set(free))


def one_way(legs):
    return all(leg.way < 0 for leg in legs) and not (any(leg.bend > 0 for leg in legs) and any(leg.bend < 0 for leg in legs))


def one_side(case, site, boxes, checked):
    """같은 쪽으로만 꺾어 물러나서(세 단계까지) 나갈 수 있는가."""
    return any(w.search(case, site, boxes, checked, cap=2500, moves=[m for m in BACKS if m.bend * way >= 0]) for way in (1, -1))


def main():
    kind, limit, seed = sys.argv[1], float(sys.argv[2]), int((sys.argv[3:] or ["1"])[0])
    rng, t0, tried, site = random.Random(seed), time.time(), 0, w.load_fleet_map("v7")
    layouts = {lay: w.boxes_of(lay) for lay in (1, 2, 3)}
    while time.time() - t0 < limit:
        case = make(kind, rng)
        tried += 1
        if not all(fits(case, b) for b in layouts.values()) or not right_kind(kind, case, site, layouts[1]):
            continue
        if kind == "zigzag":  # 참 몸으로는 나가지만 방향을 바꿔야 하고, 그 첫 단계는 관제 검사도 받는다
            got = w.search(case, site, layouts[1], False, most=4, cap=3000)
            if got and (one_way(got[0]) or not w.search(case, site, layouts[1], True, most=1, first=got[0][0]) or one_side(case, site, layouts[1], False)):
                got = None
        else:
            got = w.search(case, site, layouts[1], True, most=3 if kind == "between" else 2, cap=2500)
            if got and kind == "between" and (one_way(got[0]) or one_side(case, site, layouts[1], True)):
                got = None
        if got:
            print(kind, tried, case["pose"], [o["at"] for o in case["objects"]], drive.write(got[0]), [round(v, 2) for v in got[1]], flush=True)
    print(kind, "tried", tried)


if __name__ == "__main__":
    main()
