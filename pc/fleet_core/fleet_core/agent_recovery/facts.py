# ---- 모델에 알려 주는 지금 상황의 사실(스위치 agent_facts, 기본 끔. 사용자 지시 12-28) ----
# 모델은 로봇을 몰던 것이 아니라 막힌 뒤에 불려 온다. 곁에 무엇이 얼마나 가까이 어디까지 이어져 있는지, 관제 검사가 무엇에 얼마까지
# 봐주는지, 거절된 단계는 무엇에 어디가 얼마나 걸렸는지를 숫자로 준다. 어느 쪽으로 몇 cm 움직이라는 답은 넣지 않는다.
# 검사를 새로 만들지 않는다: 숫자는 검사가 쓰는 칸 · 몸 모양 · 문턱(local_map · known_map · geometry)에서 그대로 꺼낸다.
from __future__ import annotations

import math

import numpy as np

from . import known_map
from .geometry import DIRS
from .local_map import (
    BODY,
    BODY_REACH_M,
    MOVED_M,
    NEARER_M,
    OUTLINE,
    OUTLINE_STEP_M,
    TOUCH_M,
    _per_thing,
    _signed_gap,
    _turned,
)

LOOK_M = 0.35  # 몸에서 이 안의 것만 알려 준다
END_M = 0.6  # 물체의 끝은 회전 중심에서 이 안에서 보이는 데까지만 적는다
THINGS_MAX = 6
JOIN_M = 0.03  # 이만큼 안에 이어진 칸은 한 물체로 묶는다(두 칸 남짓)
SHELF, WALL, ROBOT, OTHER = "shelf", "arena wall", "robot", "object not on the map"
WALLS = 4  # local_map._things의 번호: 0 ~ 3은 벽, 그 뒤는 진열대
COMES_M = 0.001  # 한 단계에서 이보다 더 가까워져야 다가가는 것으로 센다
CIRCLE_KEEP_M = 0.015  # geometry.Scene.path_ok가 원과 원 사이에 남기는 것(MARGIN_M - 5 mm)


def views(near) -> tuple:
    return getattr(near, "views", None) or (near,)


def side_of(p) -> str:
    """회전 중심에서 본 방향(여덟)."""
    return DIRS[round(math.atan2(p[1], p[0]) / (math.pi / 4)) % len(DIRS)]


def _said(name: str, where) -> str:
    return f"the {name} at its {side_of(where)}" if name in (SHELF, WALL, OTHER) else name


# ---- 칸마다 무엇인가 ----
def _robots(f) -> list:
    """(이름, 내 몸 틀에서 본 몸 겉면 점)."""
    return [(f"{ROBOT} {o.name}", _turned(_turned(OUTLINE, o.yaw) + (o.x - f.pose[0], o.y - f.pose[1]), -f.pose[2])) for o in f.others]


def _seen(f, view) -> list:
    """이 장에서 보이는 물체마다 (이름, 열쇠, 칸 중심들). 다른 로봇의 몸에서 MOVED_M 안의 칸은 그 로봇의 것이다(따로 센다)."""
    out = []
    for k in np.unique(view._thing[view._thing >= 0]):
        out.append((WALL if k < WALLS else SHELF, int(k), view._solid[view._thing == k]))
    loose = view._solid[view._thing < 0]
    for _, body in _robots(f):
        if len(loose):
            loose = loose[np.hypot(*(loose[:, None, :] - body[None, :, :]).transpose(2, 0, 1)).min(axis=1) > MOVED_M]
    if len(loose):
        loose = loose[_signed_gap(loose, BODY) < LOOK_M + 0.1]
    while len(loose):
        mine = np.zeros(len(loose), bool)
        mine[0] = True
        while True:
            near = np.hypot(*(loose[:, None, :] - loose[mine][None, :, :]).transpose(2, 0, 1)).min(axis=1) <= JOIN_M
            if (near == mine).all():
                break
            mine = near | mine
        out.append((OTHER, None, loose[mine]))
        loose = loose[~mine]
    return out


# ---- 곁의 물체 ----
def near_things(f) -> list | None:
    """몸에서 LOOK_M 안의 물체마다 무엇 · 어느 쪽 · 틈 · 보이는 양 끝 · 회전 중심까지 · 더 다가가도 되는 거리. 둘레를 모르면 None."""
    if f.near is None:
        return None
    found: list = []
    for view in views(f.near):
        for name, key, cells in _seen(f, view):
            gaps = _signed_gap(cells, BODY)
            _merge(found, name, key, cells, float(gaps.min()) - view.cell_m, float(np.hypot(cells[:, 0], cells[:, 1]).min()) - view.cell_m,
                   cells[gaps.argmin()])
    _add_known(f, found)
    for name, body in _robots(f):
        gaps = _signed_gap(body, BODY)
        _merge(found, name, name, body, float(gaps.min()) - OUTLINE_STEP_M / 2, float(np.hypot(body[:, 0], body[:, 1]).min()), body[gaps.argmin()])
    keep = _circle_keep(f)
    for t in found:  # 로봇끼리는 중심 사이도 본다: 더 엄한 쪽을 알려 준다
        for o in f.others:
            if t["key"] == f"{ROBOT} {o.name}":
                t["limit"] = math.dist(f.pose[:2], (o.x, o.y)) - f.scene.body_m - o.body_m - keep
    out = [_told(t) for t in sorted(found, key=lambda t: t["gap"]) if t["gap"] < LOOK_M]
    return out[:THINGS_MAX]


def _merge(found: list, name, key, cells, gap: float, centre: float, at) -> None:
    """같은 물체를 여러 장에서 보면 가장 가까운 것으로."""
    same = next((t for t in found if t["name"] == name and (t["key"] == key if key is not None else _joined(t["cells"], cells))), None)
    if same is None:
        found.append({"name": name, "key": key, "cells": cells, "gap": gap, "centre": centre, "at": at})
        return
    if gap < same["gap"]:
        same.update(gap=gap, at=at)
    same["centre"] = min(same["centre"], centre)
    if key is None:
        same["cells"] = np.vstack((same["cells"], cells))


def _circle_keep(f) -> float:
    """다른 로봇 · 사람의 원과 남겨야 하는 거리(geometry.Scene.path_ok와 같은 셈: 지금 가장 가까운 원으로 정한다)."""
    start = f.scene._disc_gap(f.pose[:2])
    return max(min(start, CIRCLE_KEEP_M + 0.005) - 0.005, min(start, 0.0))


def _joined(a: np.ndarray, b: np.ndarray) -> bool:
    return bool(np.hypot(*(a[:, None, :] - b[None, :, :]).transpose(2, 0, 1)).min() <= JOIN_M)


def _add_known(f, found: list) -> None:
    """관제는 지도의 진열대 · 벽도 보고 자세로 따로 잰다(known_map): 더 가까운 쪽을 쓴다. 보이지 않아도 지도에 있으면 넣는다."""
    x0, y0, x1, y1 = f.site.bounds()
    body = known_map._body(f.pose)
    ends = {0: ((x0, y0), (x0, y1)), 1: ((x1, y0), (x1, y1)), 2: ((x0, y0), (x1, y0)), 3: ((x0, y1), (x1, y1))}
    gaps = {0: min(x for x, _ in body) - x0, 1: x1 - max(x for x, _ in body), 2: min(y for _, y in body) - y0, 3: y1 - max(y for _, y in body)}
    far = {0: f.pose[0] - x0, 1: x1 - f.pose[0], 2: f.pose[1] - y0, 3: y1 - f.pose[1]}
    for n, r in enumerate(f.site.shelves, start=WALLS):
        gaps[n], far[n] = known_map._apart(body, r), known_map._to_rect(f.pose[:2], r)
        low = f.pose[1] < (r[1] + r[3]) / 2  # 로봇 쪽 긴 면
        ends[n] = ((r[0], r[1 if low else 3]), (r[2], r[1 if low else 3])) if r[2] - r[0] >= r[3] - r[1] else (
            (r[0 if f.pose[0] < (r[0] + r[2]) / 2 else 2], r[1]), (r[0 if f.pose[0] < (r[0] + r[2]) / 2 else 2], r[3]))
    start = f.scene._fixed_gap(f.pose[:2])
    fixed = max(min(start, CIRCLE_KEEP_M + 0.005) - 0.005, min(start, 0.0) - NEARER_M)
    for k, gap in gaps.items():
        if gap >= LOOK_M:
            continue
        a, b = (np.array(p) for p in ends[k])
        line = _turned(a + (b - a) * np.linspace(0.0, 1.0, 101)[:, None] - f.pose[:2], -f.pose[2])
        name = WALL if k < WALLS else SHELF
        _merge(found, name, k, line, gap, far[k], line[np.hypot(line[:, 0], line[:, 1]).argmin()])
        # 진열대 · 벽도 몸을 원으로 한 번 더 본다: 더 엄한 쪽을 알려 준다
        next(t for t in found if t["name"] == name and t["key"] == k)["limit"] = far[k] - f.scene.body_m - fixed


def _told(t: dict) -> dict:
    cells = t["cells"]
    far = np.hypot(cells[:, 0], cells[:, 1])
    close = cells[far <= max(END_M, float(far.min()) + 0.05)]
    span = close - close.mean(axis=0)
    axis = np.linalg.svd(span, full_matrices=False)[2][0] if len(close) > 1 else np.array((1.0, 0.0))
    along = span @ axis
    a, b = sorted((close[along.argmax()], close[along.argmin()]), key=lambda p: (-p[0], -p[1]))
    return {"what": t["name"], "side": side_of(t["at"]), "gap_m": _down(t["gap"]), "may_close_m": _down(min(max(NEARER_M, t["gap"] - TOUCH_M), t.get("limit", math.inf))),
            "centre_m": _down(t["centre"]), "from": [round(float(v), 2) for v in a], "to": [round(float(v), 2) for v in b]}


def _down(v: float) -> float:
    return max(0.0, math.floor(v * 1000 + 1e-6) / 1000)


def from_body(pose, x: float, y: float) -> dict:
    c, s, dx, dy = math.cos(pose[2]), math.sin(pose[2]), x - pose[0], y - pose[1]
    return {"ahead_m": round(dx * c + dy * s, 2), "left_m": round(-dx * s + dy * c, 2)}


def what_happened(f) -> str:
    """어떻게 여기 서 있게 됐나. 관제가 아는 것만 적는다."""
    where = f" to {f.goal['node']}" if f.goal else ""
    how = {"plan_fail": f"it was driving{where} by itself and its planner found no way from where it stands",
           "blocked": f"it was driving{where} and reported that it stands before something",
           "still": f"it was driving{where} and made no progress for {f.still_s:.0f} s",
           "repeat_fail": f"its drive{where} failed twice with the same failure"}.get(f.trigger, f"it was driving{where} and stopped")
    tried = f"; {len(f.tried)} answers were tried since then and it is still not free" if f.tried else ""
    return f"{how}{tried}. Its drive is cancelled and it stands still until you answer"


# ---- 왜 안 되나: 검사와 같은 자세 · 같은 문턱으로, 처음 걸리는 자리를 찾는다 ----
def explain(f, rel) -> str:
    """drive.check가 거절한 단계(지금 몸 기준 자세들 rel)가 처음으로 무엇에 어떻게 걸리는가. 물체에 걸린 것이 아니면 빈 글."""
    hits = [h for h in (*_by_map(f, rel), *_by_site(f, rel), *_by_circles(f, rel)) if h is not None]
    if not hits:
        return ""
    k, part, what, now, then, need = min(hits, key=lambda h: h[0])
    gone = sum(math.dist(a[:2], b[:2]) for a, b in zip(rel[:k], rel[1:k + 1], strict=True))
    where = f"{100 * gone:.0f} cm into this step" if gone >= 0.005 else "at the start of this step"
    if part is None:
        return f"; {where} its turning centre comes within {100 * then:.1f} cm of the one of {what} ({100 * need:.1f} cm needed)"
    if now - NEARER_M < TOUCH_M:
        return (f"; {where} the {part} of its body comes {math.ceil(1e4 * (now - then)) / 100:.2f} cm closer to {what}, which is {100 * max(now, 0.0):.1f} cm "
                f"from the body when this step starts: at most {100 * (now - need):.2f} cm closer is allowed")
    return f"; {where} the {part} of its body comes within {100 * max(then, 0.0):.1f} cm of {what} ({100 * need:.1f} cm needed)"


def _part(p) -> str:
    """내 몸 겉면에서 p에 가장 가까운 곳의 이름."""
    return side_of(OUTLINE[np.hypot(*(OUTLINE - p).T).argmin()])


def _by_map(f, rel):
    """로봇의 지도로 보는 검사(NearView.sweep)."""
    if f.near is None:
        return
    for v, cells, things, now, seen, gaps in _swept(f, rel):
        floor = np.minimum(now - NEARER_M, TOUCH_M + v.cell_m)
        bad = (gaps < floor).any(axis=1)
        if not bad.any():
            continue
        k = int(bad.argmax())
        n = int((gaps[k] - floor).argmin())
        yield k, _part(seen[k, n]), _said(_name(f, v, cells[n], things[n]), cells[n]), now[n] - v.cell_m, gaps[k, n] - v.cell_m, floor[n] - v.cell_m


def _swept(f, rel, more: float = 0.0):
    """장마다 (장, 길 둘레의 칸, 칸의 물체, 지금 거리, 자세마다 그 몸에서 본 칸, 그때의 거리). more만큼 더 먼 칸까지 본다."""
    p = np.asarray(rel, dtype=float)
    c, s = np.cos(p[:, 2])[:, None], np.sin(p[:, 2])[:, None]
    for v in views(f.near):
        reach = BODY_REACH_M + TOUCH_M + v.cell_m + more
        low, high = np.minimum(p[:, :2].min(axis=0), 0.0) - reach, np.maximum(p[:, :2].max(axis=0), 0.0) + reach
        near = ((v._solid > low) & (v._solid < high)).all(axis=1)
        cells, things = v._solid[near], v._thing[near]
        if not len(cells):
            continue
        dx, dy = cells[:, 0] - p[:, 0][:, None], cells[:, 1] - p[:, 1][:, None]
        seen = np.stack((dx * c + dy * s, -dx * s + dy * c), axis=2)
        yield v, cells, things, _per_thing(_signed_gap(cells, BODY), things), seen, _signed_gap(seen.reshape(-1, 2), BODY).reshape(len(p), -1)


def _name(f, view, cell, thing) -> str:
    if thing >= 0:
        return WALL if thing < WALLS else SHELF
    return next((name for name, body in _robots(f) if np.hypot(*(body - cell).T).min() <= MOVED_M), OTHER)


def _sides(f) -> list:
    """지도의 벽 · 진열대마다 (이름, 몸까지의 거리, 점까지의 거리, 지금 자리에서 가장 가까운 점)."""
    x0, y0, x1, y1 = f.site.bounds()
    x, y, _ = f.pose
    sides = [(WALL, lambda b, far=far: min(map(far, b)), far, at) for far, at in (
        (lambda p: p[0] - x0, (x0, y)), (lambda p: x1 - p[0], (x1, y)), (lambda p: p[1] - y0, (x, y0)), (lambda p: y1 - p[1], (x, y1)))]
    return sides + [(SHELF, lambda b, r=r: known_map._apart(b, r), lambda p, r=r: _to_box(p, r),
                     (min(max(x, r[0]), r[2]), min(max(y, r[1]), r[3]))) for r in f.site.shelves]


def _on_map(pose, rel) -> list:
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + a * c - b * s, y + a * s + b * c, yaw + t) for a, b, t in rel]


def _by_site(f, rel):
    """지도의 진열대 · 벽으로 보는 검사(known_map.comes_closer)."""
    x, y, yaw = f.pose
    path, here = _on_map(f.pose, rel), known_map._body(f.pose)
    for name, measure, far, at in _sides(f):
        now = measure(here)
        floor = min(now - NEARER_M, TOUCH_M)
        for k, q in enumerate(path):
            body = known_map._body(q)
            if (then := measure(body)) < floor:
                part = side_of(BODY[min(range(len(body)), key=lambda i: far(body[i]))])
                yield k, part, _said(name, _turned(np.array([(at[0] - x, at[1] - y)]), -yaw)[0]), now, then, floor
                break


def _to_box(p, r) -> float:
    """점에서 네모까지(안이면 음수)."""
    deep = max(r[0] - p[0], p[0] - r[2], r[1] - p[1], p[1] - r[3])
    return deep if deep <= 0.0 else known_map._to_rect(p, r)


def _by_circles(f, rel):
    """다른 로봇 · 사람과 중심끼리 보는 검사(geometry.Scene.path_ok의 원)."""
    x, y, yaw = f.pose
    c, s, keep = math.cos(yaw), math.sin(yaw), _circle_keep(f)
    for k, (a, b, _) in enumerate(rel):
        p = (x + a * c - b * s, y + a * s + b * c)
        gap, (cx, cy, r) = min(((math.dist(p, d[:2]) - d[2] - f.scene.body_m, d) for d in f.scene.discs), default=(math.inf, (0.0, 0.0, 0.0)))
        if gap < keep:
            both = f.scene.body_m + r
            who = next((f"{ROBOT} {o.name}" for o in f.others if math.dist((o.x, o.y), (cx, cy)) < 1e-6), "a person")
            yield k, None, who, math.dist((x, y), (cx, cy)), gap + both, keep + both
            return


# ---- 통과한 길에서 가장 아슬아슬한 곳 ----
def tightest(stages) -> tuple | None:
    """stages(drive.stages: 단계 번호, 떠나는 자리의 Frame, 그 몸 기준 자세들)를 지나는 동안, 필요한 만큼을 빼고 남는 거리(m)가 가장 작은 곳과
    그 글. 검사처럼 단계마다 떠나는 자리에서 다시 잰다. 그 단계를 떠날 때 이미 3 cm 안에 있던 것(2 mm까지만 다가갈 수 있다는 규칙과
    near_things가 알려 준다)과, 그 단계에서 다가가지 않는 것(걸릴 수 없다)은 세지 않는다. 다가가는 것이 없으면 None."""
    spots = [(room, n, rel, k, part, what) for n, f, rel in stages
             for room, k, part, what in (*_far_on_map(f, rel), *_far_on_site(f, rel), *_far_circles(f, rel))]
    if not spots:
        return None
    room, n, rel, k, part, what = min(spots, key=lambda q: q[0])
    gone = sum(math.dist(p[:2], q[:2]) for p, q in zip(rel[:k], rel[1:k + 1], strict=True))
    return room, f"least {100 * gone:.0f} cm into step {n}, {f'between the {part} of its body and' if part else 'from'} {what}"


def _far_on_map(f, rel):
    if f.near is None:
        return
    for v, cells, things, now, seen, gaps in _swept(f, rel, LOOK_M):
        far = np.flatnonzero((now - NEARER_M >= TOUCH_M + v.cell_m) & (gaps.min(axis=0) < now - COMES_M))
        if len(far):
            k, n = np.unravel_index(int(gaps[:, far].argmin()), (len(rel), len(far)))
            n = far[n]
            yield float(gaps[k, n]) - TOUCH_M - v.cell_m, int(k), _part(seen[k, n]), _said(_name(f, v, cells[n], things[n]), cells[n])


def _far_on_site(f, rel):
    x, y, yaw = f.pose
    path, here = [known_map._body(q) for q in _on_map(f.pose, rel)], known_map._body(f.pose)
    for name, measure, far, at in _sides(f):
        if measure(here) - NEARER_M < TOUCH_M:
            continue
        gaps = [measure(b) for b in path]
        k = min(range(len(gaps)), key=gaps.__getitem__)
        if gaps[k] >= measure(here) - COMES_M:
            continue
        part = side_of(BODY[min(range(len(path[k])), key=lambda i, k=k, far=far: far(path[k][i]))])
        yield gaps[k] - TOUCH_M, k, part, _said(name, _turned(np.array([(at[0] - x, at[1] - y)]), -yaw)[0])


def _far_circles(f, rel):
    """몸을 원으로 보는 검사(geometry.Scene.path_ok): 진열대 · 벽과, 다른 로봇 · 사람."""
    path = _on_map(f.pose, rel)
    for gap, what in ((f.scene._fixed_gap, "a shelf or a wall"), *(((f.scene._disc_gap, "another robot or a person"),) if f.scene.discs else ())):
        if gap(f.pose[:2]) < CIRCLE_KEEP_M + 0.005:
            continue
        gaps = [gap(q[:2], math.inf) for q in path]
        k = min(range(len(gaps)), key=gaps.__getitem__)
        if gaps[k] < gap(f.pose[:2], math.inf) - COMES_M:
            yield gaps[k] - CIRCLE_KEEP_M, k, "", what


def lacks_room(f, needs_m: float) -> str:
    """돌 자리가 모자란 자리에서, 무엇이 회전 중심에 가장 가까운가."""
    things = near_things(f) or []
    if not things:
        return ""
    t = min(things, key=lambda t: t["centre_m"])
    name = t["what"] if t["what"].startswith(ROBOT) else f"the {t['what']} at its {t['side']}"
    return f"; there {name} would be {100 * t['centre_m']:.1f} cm from the turning centre ({100 * needs_m:.1f} cm needed)"
