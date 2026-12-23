"""pilot_live: ROS 메시지로 돌리는 추적 · 대응표가 가벼운 시뮬레이터의 사람을 추적하고 그 앞에서 서는지."""

import json
import math
import os
import subprocess
import sys
import time

import pytest
import torch

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, "..", "goal_reach")]
import arena_spec as arena  # noqa: E402
import pilot_live as pl  # noqa: E402
import track_gap as tg  # noqa: E402

START = (0.30, 0.55, 0.0)  # 가운데 통로의 서쪽 끝, 동쪽을 봄
LID = (-0.017, 0.0, 0.3)  # 라이다가 돌아가 달려 있어도 된다


def drive(person_at, seconds=12.0, odom0=(0.0, 0.0, 0.0), slip=0.0, blind=False, rays=360):
    """map 의 START 에서 통로를 따라 동쪽으로. person_at(t) → (x, y). 반환: 스텝마다 (t, x, y, yaw, 답)."""
    pilot = pl.LivePilot()
    pilot.path([[0.30, 0.55], [0.9, 0.55], [1.60, 0.55]])
    boxes = pilot.boxes
    x, y, yaw = START
    odom = odom0
    shift = [0.0]
    v = w = 0.0
    rows, late = [], []
    dt = 0.05
    for k in range(round(seconds / dt)):
        t = k * dt
        shift[0] = slip if t > 4.0 else 0.0  # 위치 추정이 한 번 튄다
        est = (x + shift[0], y, yaw)
        p = torch.tensor([person_at(t)], dtype=torch.float32)
        if k % 2 == 0:
            o = pl.compose((x, y, yaw), LID)
            r = arena.raycast_rects(torch.tensor([o[:2]]), torch.tensor([o[2]]), boxes[None], max_range=3.0)
            ang = o[2] + arena.ray_angles()[None]
            r = torch.minimum(r, tg.ray_cylinder(torch.tensor([o[:2]]), ang, p, 0.04))[0]
            ray = [None if r[round(j * 360 / rays) % 360] >= 3.0 else float(r[round(j * 360 / rays) % 360]) for j in range(rays)]
            pilot.scan(t, odom, est, ray, -math.pi, 2 * math.pi / rays, LID)
            b = pl.compose(pl.inverse((x, y, yaw)), (*p[0].tolist(), 0.0))
            d = math.hypot(b[0], b[1])
            if not blind and d < 1.04 and abs(math.atan2(b[1], b[0])) < math.radians(31):
                late.append((t + 0.2, t, odom, [["person", b[0] * (1 - 0.04 / d), b[1] * (1 - 0.04 / d)]]))
        while late and late[0][0] <= t:
            pilot.det(*late.pop(0)[1:])
        out = pilot.step(t, odom, est)
        rows.append((t, x, y, yaw, out))
        v += max(-0.1, min(0.1, out["v"] - v))
        w += max(-0.1, min(0.1, out["w"] - w))
        move = (v * dt * math.cos(w * dt / 2), v * dt * math.sin(w * dt / 2), w * dt)
        x, y, yaw = pl.compose((x, y, yaw), move)
        odom = pl.compose(odom, move)
    return rows


def test_it_drives_the_path_when_nobody_is_there():
    rows = drive(lambda t: (5.0, 5.0))
    assert rows[-1][1] > 1.5 and max(abs(r[2] - 0.55) for r in rows) < 0.01
    assert all(r[4]["person"] is None and r[4]["mode"] == "go" for r in rows)


@pytest.mark.parametrize("odom0", [(0.0, 0.0, 0.0), (3.0, -2.0, 2.5)])
def test_it_stops_for_a_person_standing_on_the_path_whatever_the_odom_frame(odom0):
    rows = drive(lambda t: (1.15, 0.55), odom0=odom0)
    out = [r[4] for r in rows if r[0] > 1.5]
    assert all(o["person"] is not None and math.dist(o["person"][:2], (1.15, 0.55)) < 0.03 for o in out)
    assert 1.15 - rows[-1][1] > 0.45 and out[-1]["mode"] == "help" and out[-1]["help"]


def test_the_person_moves_with_a_corrected_position_estimate():
    """위치 추정이 3 cm 고쳐지면 사람도 같은 map 에서 3 cm 옮겨진다: 로봇과의 사이는 그대로다."""
    rows = drive(lambda t: (1.15, 0.55), slip=0.03, seconds=8.0)
    a, b = ([r for r in rows if lo < r[0] < hi][-1][4]["person"] for lo, hi in ((3.0, 4.0), (7.0, 8.0)))
    assert b[0] - a[0] == pytest.approx(0.03, abs=0.01)


@pytest.mark.parametrize("rays", [360, 640, 811])
def test_it_backs_away_from_an_oncoming_person_whatever_the_lidar_resolution(rays):
    """Gazebo 와 실물의 라이다는 360 줄이 아니다. 회피 계산은 사람이 다가올 때에만 돈다."""
    rows = drive(lambda t: (max(1.3 - 0.10 * t, 0.2), 0.55), seconds=8.0, rays=rays)
    assert {"back", "side"} & {r[4]["mode"] for r in rows}
    assert min(r[4]["v"] for r in rows) < -0.05


def test_a_corrected_position_estimate_moves_what_the_table_remembers():
    pilot = pl.LivePilot()
    pilot.path([[0.30, 0.55], [1.60, 0.55]])
    pilot.step(0.0, (0.0, 0.0, 0.0), START)
    t = pilot.table
    t.anchor = torch.tensor([[1.15, 0.55]])
    t.band.p, t.band.first = torch.tensor([[1.15, 0.55]]), torch.tensor([[1.15, 0.45]])
    t.band.u, t.band.turn = torch.tensor([[0.0, 1.0]]), torch.tensor([[[1.15, 0.40], [1.15, 0.69]]])
    ends = (t.anchor[0].clone(), t.band.turn[0, 1].clone())
    fix = (START[0] + 0.03, START[1] - 0.01, START[2] + 0.1)
    pilot.step(0.05, (0.0, 0.0, 0.0), fix)
    move = pl.compose(fix, pl.inverse(START))
    for got, was in zip((t.anchor[0], t.band.turn[0, 1]), ends, strict=True):
        assert math.dist(got.tolist(), pl.compose(move, (*was.tolist(), 0.0))[:2]) < 1e-5
    assert math.atan2(*t.band.u[0].flip(0).tolist()) == pytest.approx(math.pi / 2 + 0.1, abs=1e-5)


def test_a_person_only_the_lidar_sees_is_not_a_person():
    assert all(r[4]["person"] is None for r in drive(lambda t: (1.15, 0.55), seconds=4.0, blind=True))


def test_the_server_answers_each_step_fast_enough():
    p = subprocess.Popen([sys.executable, os.path.join(HERE, "pilot_live.py")], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)

    def ask(**m):
        p.stdin.write(json.dumps(m) + "\n")
        p.stdin.flush()

    ask(k="start", cap=0.12, set="stop_m=0.5")
    assert json.loads(p.stdout.readline()) == {"ready": True}
    ask(k="path", p=[[0.3, 0.55], [1.6, 0.55]])
    ask(k="det", t=0.0, odom=[0, 0, 0], d=[])
    took = []
    for i in range(40):
        s = time.perf_counter()
        ask(k="scan", t=0.1 * i, odom=[0, 0, 0], map=START, r=[1.0] * 360, a0=-math.pi, da=math.pi / 180, lid=[-0.017, 0, 0]) if i % 2 == 0 else None
        ask(k="step", t=0.1 * i, odom=[0, 0, 0], map=START)
        out = json.loads(p.stdout.readline())
        took.append(time.perf_counter() - s)
    assert out["v"] > 0.1 and sorted(took)[len(took) // 2] < 0.05, sorted(took)[-5:]
    p.stdin.close()
    assert p.wait(10) == 0
