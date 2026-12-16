"""12-14 실물 3단계: 청소 로봇이 집으로 못 돌아오고 선 일을 재생해 이어 본다(clean_route_legs).

자료: data/real-2026-12-14 results/2026-12-14/real_1214/runs/fleet_1214_s3.jsonl의 첫 줄과
13:01:46(t 1797220906.79) 전 입력만 gzip으로 담았다. 그때까지 관제를 재생해 상태를 만들고,
그 뒤로는 머리 없는 가짜 세계(ZoneWorld)가 명령을 따라 움직인다. 운반 로봇 pode3는 P-2에 서 있고,
pode1은 하던 주문대로 P-3에 들어가 선다. 장애물은 기록의 마지막 비용 지도(초마다 다시 넣음)와
세계의 물체 (1.395, 0.145)다.

- 지금 흐름(끔): 집 다리가 장애물 앞에서 서고, 출발점으로 가는 곧은 선 다리가
  'P-2 is held by pode3'로 계속 거절된다. 다리가 나가지 않으면 CLEAN_STUCK을 낸다.
- 켬: 지도 노드 길로 집 칸 입구(E-1)까지 Nav2 goal로 가고, 집 칸 들어가기로 P-1에 닿는다.
"""
from __future__ import annotations

import gzip
import json
import math
import sys
from pathlib import Path
from unittest import mock

import pytest
from fake_robots.world import Obstacle
from fake_robots.world.world import ZoneWorld
from fleet_core.common.commands import CancelCmd, DockCmd, MoveCmd, MoveOrderCmd, RetreatCmd
from fleet_core.traffic.zone.clean_avoid import CleanAvoid

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tools"))
import replay  # noqa: E402

RECORD = Path(__file__).parent / "data" / "fleet_1214_s3_head.jsonl.gz"
CLEANER, HOME, ENTRY = "pode2", "P-1", "E-1"
BOX = (1.395, 0.145)
RUN_S = 200.0
MOVES = (MoveCmd, MoveOrderCmd, RetreatCmd, DockCmd)


def _entries():
    with gzip.open(RECORD, "rt", encoding="utf-8") as f:
        return [json.loads(line) for line in f]


def _floor_of_that_day(traffic, c):
    plan = traffic._clean_plan
    cell = plan.grid.cell(c)
    return cell is not None and bool(plan.free[cell[1], cell[0]])


def _as_recorded():
    """기록을 만든 12-14 관제의 물체 판정(청소 격자 빈칸 위의 칸만, 줄을 보낸 뒤에만 봄).
    지금 판정은 물체 앞에서 더 일찍 멈춰 기록의 결과 입력과 어긋난다. 되짚는 동안에만 쓴다."""
    return mock.patch.multiple(CleanAvoid, _avoid_floor=_floor_of_that_day,
                               _avoid_before_line=lambda self, m, job, leg: False,
                               _avoid_objects=lambda self, m, lmap, before: lmap)


def _run(route_legs: bool):
    head, *rest = _entries()
    head["params"]["clean_route_legs"] = route_legs
    clock = [lambda: now[0]]
    now = [0.0]
    core = replay.start_core(head, lambda: clock[0]())
    live, costmap = {}, None
    with _as_recorded():
        for e in rest:
            now[0] = e["t"]
            if e["in"] == "on_costmap" and e["args"][0] == CLEANER:
                costmap = e["args"]
            for item in getattr(core, e["in"])(*replay._arguments(e)) or ():
                if isinstance(item, MoveOrderCmd) and item.update_id > 0:
                    live.setdefault(item.robot, []).append(item)
                elif isinstance(item, MOVES):
                    live[item.robot] = [item]
    tr = core.traffic
    w = ZoneWorld(layout=core.site, params=tr.params, robots=dict.fromkeys(tr.robots, HOME),
                  orders=[], cleaners=(CLEANER,), manager_factory=lambda *a, **k: core,
                  injections=[Obstacle(*BOX, 0.04)])
    w.t, start = now[0], now[0]
    clock[0] = lambda: w.t
    # 재생이 끝난 자리와 하던 goal을 가짜 로봇에 옮긴다
    for name, m in tr._robots.items():
        r = w.robots[name]
        r.x, r.y, r.yaw = m.x, m.y, m.yaw
        if m.goal is not None:
            for cmd in live[name]:
                w.send(cmd)
    m, job = tr._robots[CLEANER], tr._cleaners[CLEANER]
    refusals, fed = [], -math.inf
    while w.t < start + RUN_S:
        if w.t - fed >= 1.0:
            core.on_costmap(*costmap)
            fed = w.t
        w.step()
        if job.back_nav and m.goal is None and round((w.t - start) * 10) % 50 == 0:
            refusals.append(tr._clean_conflict(m, tr._back_leg(m, job)))
    return w, tr, start, refusals


def _sent(w, start):
    return [(t - start, c) for t, c in w.commands
            if isinstance(c, MOVES) and c.robot == CLEANER and t >= start]


def _events(w, robot=CLEANER):
    return [(t, e) for t, e in w.events if e.robot == robot]


@pytest.fixture(scope="module")
def off():
    return _run(False)


@pytest.fixture(scope="module")
def on():
    return _run(True)


def _back_nav_at(w):
    return next(t for t, e in _events(w) if e.code == "CLEAN_AVOID_STOP"
                and e.detail.startswith(f"back to {ENTRY}"))


def test_off_the_way_back_stays_refused_and_warns(off):
    w, tr, start, refusals = off
    stopped = _back_nav_at(w)
    # 집 다리가 장애물 앞에서 선 뒤로는 어떤 다리도 나가지 않는다
    after = [c for t, c in _sent(w, start) if t + start > stopped]
    assert after == []
    assert w.t - stopped >= 150.0
    # pode1이 E-3을 지나 P-3에 서는 동안은 E-3, 그 뒤로는 줄곧 P-2에 걸린다(5 s마다 본 것)
    assert set(refusals) <= {"E-3 is held by pode1", "P-2 is held by pode3"}
    assert len(refusals) >= 30 and set(refusals[-28:]) == {"P-2 is held by pode3"}
    stuck = [t for t, e in _events(w) if e.code == "CLEAN_STUCK"]
    assert any(t > stopped for t in stuck)
    m = tr._robots[CLEANER]
    assert math.dist((m.x, m.y), w.site.node_pose(HOME)) > 1.0


def test_on_goes_home_by_node_route_and_bay(on):
    w, tr, start, _ = on
    m, job = tr._robots[CLEANER], tr._cleaners[CLEANER]
    done = [(t, e) for t, e in _events(w) if e.code == "CLEAN_LAP_DONE"]
    assert done and done[-1][1].detail.endswith(f"at {HOME}")
    assert job.stage == "home" and math.dist((m.x, m.y), w.site.node_pose(HOME)) <= 0.05
    sent = _sent(w, start)
    # 줄 14 뒤로는 경로 다리(Nav2 goal로 E-1까지)와 집 칸 들어가기만 나간다
    legs = [c for _, c in sent if not (isinstance(c, MoveCmd) and c.goal_id == 67)]
    routes = [c for c in legs if isinstance(c, MoveOrderCmd)]
    assert routes and all(s.mode == "nav_goal" for c in routes for s in c.base)
    assert routes[-1].base[-1].end_node == ENTRY
    assert isinstance(legs[-1], RetreatCmd)
    assert not [e for _, e in _events(w) if e.code == "CLEAN_SENT"
                and e.detail.startswith(("back ", "back_nav "))]
    # 운반 로봇 둘은 P-2 · P-3에 서 있다
    for name, spot in (("pode3", "P-2"), ("pode1", "P-3")):
        r = w.robots[name]
        assert math.dist((r.x, r.y), w.site.node_pose(spot)) <= 0.05, name
    assert not [c for _, c in w.commands if isinstance(c, CancelCmd) and c.robot != CLEANER]
    assert w.violations == []
