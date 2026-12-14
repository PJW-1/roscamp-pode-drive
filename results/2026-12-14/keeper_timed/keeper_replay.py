# ---- 키퍼 재생기: bag의 plan · 전역 costmap을 요청마다 키퍼 판정에 넣는다 ----
# 판정 함수 decide(state, new, goal, grid, now_s) -> (돌려줄 길, 판정, 이유, 새 state)
# 시간 조건 판정은 같은 꼴의 함수를 replay(decide=...)에 넘겨 갈아 끼운다.
import math
from dataclasses import dataclass

import route_8e95427a as route
from route_8e95427a import (
    BLOCKED,
    KEEP,
    OFF,
    OPEN,
    OTHER,
    Grid,
    Rules,
    check_route,
    first_look,
    length,
    second_look,
    stale,
)

COSTMAP_TIMEOUT_S = 3.0
BLOCKED_COST = 99
CHANGES = (OFF, BLOCKED, route.SHORTER, route.SILENT)


# ---- 키퍼 상태(노드의 _kept · _kept_goal) ----
@dataclass(frozen=True)
class KeepState:
    kept: tuple = ()
    kept_goal: tuple | None = None


# ---- 재생 격자: route.Grid + 받은 시각 ----
@dataclass(frozen=True)
class GridAt:
    grid: Grid
    received_s: float


def to_grid(g) -> GridAt:
    return GridAt(Grid(origin_x=g["ox"], origin_y=g["oy"], yaw=g["yaw"], resolution=g["res"],
                       width=g["w"], height=g["h"], data=g["data"]), g["t"])


# ---- 8e95427a 판정(node.py _choose 그대로, 시간은 now_s) ----
def decide(state: KeepState, new, goal, grid: GridAt | None, now_s: float,
           rules: Rules = route.DEFAULT):
    kept = list(state.kept)
    look, start = first_look(kept, state.kept_goal, new, goal, rules)
    if look not in (OFF, OTHER):
        return new, look, {"text": look}, KeepState(tuple(new), goal)
    rest = kept[start:]
    info = {"start": start, "new_len": length(new), "old_len": length(rest), "rest": rest}
    if look == OFF:
        verdict = OFF
        info["text"] = "the robot is off the kept route"
    else:
        g = grid.grid if grid is not None else None
        old = grid is not None and stale(grid.received_s, now_s, COSTMAP_TIMEOUT_S)
        found = route.UNKNOWN if old else check_route(g, rest, BLOCKED_COST)
        valid = None if found == route.UNKNOWN else found == OPEN
        verdict = second_look(rest, new, valid, rules)
        info["text"] = verdict
        if old:
            info["text"] = f"costmap older than {COSTMAP_TIMEOUT_S:g} s"
        if verdict == BLOCKED:
            info["blocked"] = found
            info["text"] = f"blocked at ({found[0]:.2f}, {found[1]:.2f}) cost {found[2]}"
    if verdict == KEEP:
        return rest, KEEP, info, KeepState(tuple(rest), state.kept_goal)
    return new, verdict, info, KeepState(tuple(new), goal)


# ---- 요청마다 재생 ----
def replay(d, decide_fn=decide):
    grids = d["grid"]
    gi = -1
    state = KeepState()
    rows = []
    for i, p in enumerate(d["plan"]):
        now = p["t"]
        while gi + 1 < len(grids) and grids[gi + 1]["t"] <= now:
            gi += 1
        grid = to_grid(grids[gi]) if gi >= 0 else None
        new = p["pts"]
        goal = new[-1]
        out, verdict, info, state = decide_fn(state, new, goal, grid, now)
        bag = d["kept"][i]["pts"]
        match = (len(out) == len(bag) and math.dist(out[0], bag[0]) < 0.01
                 and math.dist(out[-1], bag[-1]) < 0.01)
        rows.append(dict(i=i, t=now - d["t0"], t_abs=now, verdict=verdict, info=info,
                         new=new, out=out, match=match, grid_i=gi,
                         grid_age=(now - grids[gi]["t"]) if gi >= 0 else None))
    return rows
