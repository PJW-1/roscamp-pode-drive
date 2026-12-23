"""규칙을 다듬는 가벼운 시뮬레이터 (Isaac 없이, CPU). 판정은 Isaac 과 Gazebo 에서 한다.

경로표 · 벽 · 진열대 · 사람의 움직임 · 라이다 · 충돌 판정은 Isaac env 와 같은 모듈을 쓰고, 로봇은 명령을 그대로
따라가는 점 (변화율 제한만 있음) 으로 둔다. 다른 로봇은 없다.
장면: cross = 틈에서 기다리다 나와 통로를 건너 오가는 사람 (Isaac xcross 와 같은 S+),
      along = 로봇의 길에서 옆으로 0 ~ 8 cm 치우친 줄을 따라 마주 걸어오는 사람. 양보하지 않고, 로봇의 출발점까지 가면 사라진다.
로봇: carry = 운반 로봇 (경로표의 경로), clean = 청소 로봇 (청소 바퀴의 2.5 m 토막).
    python learning/store_arena/lite_env.py --routes ROLLOUTS_NPZ --scene cross --robot carry --rule table
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys

import numpy as np
import torch

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, "..", "goal_reach")]
import arena_spec as arena  # noqa: E402
import cleaner_spec as cln  # noqa: E402
import mover_spec as ms  # noqa: E402
import person_sense  # noqa: E402
import person_table as pt  # noqa: E402
import route_spec as rs  # noqa: E402
import scan_follow as sf  # noqa: E402
import task_spec as ts  # noqa: E402
import track_gap as tg  # noqa: E402
import vision_sim as vsim  # noqa: E402

DT = 0.05
CAP = 0.12
STEP_M = 0.025  # 경로점 간격
CLEAN_LEG_M = 2.5
FOLLOW_M = 0.10  # 원래 주행이 보는 앞 점
LIMIT_S = 62.5
NEAR_R = ms.MOVERS[0].size[0]


def resample(p, step=STEP_M):
    p = np.asarray(p, float)
    s = np.concatenate(([0.0], np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))))
    q = np.linspace(0.0, s[-1], max(round(s[-1] / step), 1) + 1)
    return np.column_stack([np.interp(q, s, p[:, i]) for i in (0, 1)])


def carry_routes(npz):
    z = np.load(npz)
    n = z["npts"]
    ok = np.isfinite(z["path"][:, 0]).all(1)
    return z["path"][ok].astype(np.float32), n[ok], np.nan_to_num(z["obstacle_xy"][ok], nan=1e3), z["obstacle_sizes"]


def clean_routes(site):
    """청소 바퀴를 0.1 m 마다 떼어 낸 2.5 m 토막들 (상자 없음)."""
    lap = cln.clean_lap(site)
    pts = resample(lap.pts)
    k = round(CLEAN_LEG_M / STEP_M)
    loop = np.concatenate((pts, pts[1:]))
    legs = np.stack([loop[i : i + k + 1] for i in range(0, len(pts) - 1, 4)]).astype(np.float32)
    return legs, np.full(len(legs), k + 1), np.full((len(legs), 3, 2), 1e3), np.array([0.1, 0.15, 0.2])


class Lite:
    def __init__(self, n, scene, robot, routes_npz, seed, still=True, movers=0):
        self.n, self.scene, self.robot = n, scene, robot
        self.gen = torch.Generator().manual_seed(seed)
        site = arena.load_site()
        boxes = arena.arena_boxes(site=site)
        self.boxes = arena.boxes_tensor(boxes).float()
        self.bounds = site.bounds()
        path, npts, oxy, side = carry_routes(routes_npz) if robot == "carry" else clean_routes(site)
        self.path, self.npts = torch.as_tensor(path), torch.as_tensor(npts).long()
        idx = torch.arange(self.path.shape[1])[None]
        last = self.path[torch.arange(len(self.path)), self.npts - 1]
        self.path = torch.where((idx < self.npts[:, None])[..., None], self.path, last[:, None])
        self.cum = torch.cat((torch.zeros(len(self.path), 1), (self.path[:, 1:] - self.path[:, :-1]).norm(dim=-1).cumsum(1)), 1)
        half = torch.as_tensor(side, dtype=torch.float32)[None, :, None] / 2
        oxy = torch.as_tensor(oxy, dtype=torch.float32)
        self.oxy, self.side = oxy, side
        self.rects = torch.cat((self.boxes.expand(len(oxy), -1, 4), torch.cat((oxy - half, oxy + half), -1)), 1)
        start, goal = self.path[:, 0], last
        shelves = arena.boxes_tensor([b for b in boxes if b.kind == "shelf"]).float()
        spec = arena.ArenaSpec()
        self.sp = ms.splus_routes(self.path, self.cum, self.npts, ms.find_openings(shelves, self.bounds), self.rects,
                                  self.bounds, start, goal, NEAR_R, spec)
        self.sense = person_sense.PersonSense(n, DT, 4, 0, self.boxes, "cpu", seed + 11, bounds=self.bounds if still else None,
                                               params=sf.FollowParams(movers=int(movers)))
        self.kinds = torch.tensor([vsim.PERSON, vsim.CART, vsim.CART, vsim.CART]).expand(n, -1)
        f = torch.zeros
        self.xy, self.yaw, self.cmd = f(n, 2), f(n), f(n, 2)
        self.prog = f(n, dtype=torch.long)
        self.route = f(n, dtype=torch.long)
        self.step_i = f(n, dtype=torch.long)
        self.clock, self.wait, self.d = f(n), torch.ones(n, dtype=torch.bool), f(n)
        self.legs = {k: f(n, 2) for k in ("a", "b")} | {k: f(n) for k in ("speed", "pause", "phase")}
        self.walk, self.off = f(n), f(n)  # along: 사람의 길 위 호장, 길에서 왼쪽으로 치우친 거리
        self.reset(torch.arange(n))

    def rand(self, *s):
        return torch.rand(s, generator=self.gen)

    def reset(self, ids):
        m = len(ids)
        d = 0.4 + 0.6 * self.rand(m)
        if self.scene == "cross":
            r = ms.splus_pick(self.sp["ok"], self.sp["s_gap"], d, self.rand(m))
            self.legs["a"][ids], self.legs["b"][ids] = self.sp["a"][r], self.sp["b"][r]
            self.legs["speed"][ids] = ms.splus_speed(m, lambda k: self.rand(k))
            self.legs["pause"][ids] = self.rand(m)
            self.legs["phase"][ids] = ms.splus_phase(self.legs["a"][ids], self.legs["b"][ids], self.legs["speed"][ids], self.legs["pause"][ids])
        else:
            long = torch.nonzero(self.cum[torch.arange(len(self.npts)), self.npts - 1] > 1.3)[:, 0]
            r = long[(self.rand(m) * len(long)).long().clamp(max=len(long) - 1)]
            self.legs["speed"][ids] = ms.splus_speed(m, lambda k: self.rand(k))
            total = self.cum[r, self.npts[r] - 1]
            self.off[ids] = 0.16 * self.rand(m) - 0.08
            # 로봇 앞 0.9 m 넘는 곳에서 마주 온다. 청소 바퀴는 출발점 옆을 다시 지나므로 곧은 거리도 0.6 m 넘는 곳을 고른다
            s = 0.9 + self.rand(m, 16) * (total - 0.9)[:, None]
            at = torch.searchsorted(self.cum[r].contiguous(), s.contiguous()).clamp(max=self.path.shape[1] - 1)
            far = (self.path[r[:, None], at] - self.path[r, 0][:, None]).norm(dim=-1)
            self.walk[ids] = s[torch.arange(m), torch.where((far >= 0.6).any(1), (far >= 0.6).float().argmax(1), far.argmax(1))]
        self.route[ids], self.d[ids] = r, d
        p = self.path[r]
        self.xy[ids] = p[:, 0]
        k = torch.minimum(torch.full((m,), 4), self.npts[r] - 1)
        h = p[torch.arange(m), k] - p[:, 0]
        self.yaw[ids] = torch.atan2(h[:, 1], h[:, 0]) + 0.3 * (2 * self.rand(m) - 1)
        self.cmd[ids] = 0.0
        self.prog[ids], self.step_i[ids], self.clock[ids] = 0, 0, 0.0
        self.wait[ids] = True
        self.sense.reset(ids)

    def person(self):
        if self.scene == "cross":
            pos, _, vel = ms.mover_pose(self.legs, self.clock)
            return pos, torch.where(self.wait[:, None], 0.0, vel)
        k = torch.searchsorted(self.cum[self.route].contiguous(), self.walk[:, None].contiguous()).squeeze(1)
        k = torch.minimum(k.clamp(min=1), self.npts[self.route] - 1)
        a, b = self.path[self.route, k - 1], self.path[self.route, k]
        ca, cb = self.cum[self.route, k - 1], self.cum[self.route, k]
        f = ((self.walk - ca) / (cb - ca).clamp(min=1e-6)).clamp(0, 1)
        u = (b - a) / (b - a).norm(dim=-1, keepdim=True).clamp(min=1e-6)
        pos = a + f[:, None] * (b - a) + self.off[:, None] * torch.stack((-u[:, 1], u[:, 0]), -1)
        pos = torch.where((self.walk > 0)[:, None], pos, 1e3)
        return pos, torch.where((self.walk > 0)[:, None], -self.legs["speed"][:, None] * u, 0.0)

    def advance_person(self):
        if self.scene == "cross":
            left = self.sp["s_gap"][self.route] - self.cum[self.route, self.prog]
            if self.robot == "clean":  # 청소 줄은 같은 틈을 여러 번 지난다: 처음 가까워질 때 걷기 시작한다
                left = (self.legs["a"] - self.xy).norm(dim=-1)
            self.clock, self.wait = ms.splus_clock(self.clock + DT, self.wait, left, self.d)
        else:
            self.walk = (self.walk - self.legs["speed"] * DT).clamp(min=0.0)

    def rays(self, pos):
        c, s = torch.cos(self.yaw), torch.sin(self.yaw)
        origin = self.xy + vsim.LIDAR_X * torch.stack((c, s), -1)
        r = arena.raycast_rects(origin, self.yaw, self.rects[self.route], max_range=3.0)
        ang = self.yaw[:, None] + arena.ray_angles()[None]
        return torch.minimum(r, tg.ray_cylinder(origin, ang, pos, NEAR_R))

    def look(self, pos, ranges):
        cen = torch.cat((pos[:, None], self.oxy[self.route]), 1)
        half = torch.cat((torch.zeros(self.n, 1, 2), torch.as_tensor(self.side, dtype=torch.float32)[None, :, None].expand(self.n, -1, 2) / 2), 1)
        rad = torch.cat((torch.full((self.n, 1), NEAR_R), torch.zeros(self.n, 3)), 1)
        act = torch.cat((torch.ones(self.n, 1, dtype=torch.bool), self.oxy[self.route][..., 0] < 100), 1)
        d, b, v = vsim.candidate_truth(self.xy, self.yaw, cen, torch.zeros(self.n, 4), half, rad, act, ranges, self.sense.cam.fov_half)
        return d, b, v, self.kinds

    def gaps(self, pos):
        f = arena.ARENA
        box, h = arena.footprint_box(self.xy, self.yaw, f.footprint_x, f.footprint_y)
        return (arena.footprint_clearance(box, self.yaw, h, self.rects[self.route]),
                arena.cylinder_clearance(box, self.yaw, h, pos, NEAR_R))


def run(scene, robot, rule, routes, n=192, episodes=2, seed=1, cfg=None, truth=False, log=None, fit=True, still=True, movers=0):
    e = Lite(n, scene, robot, routes, seed, still, movers)
    e.sense.fit = fit
    table = pt.PersonTable(n, DT, "cpu", e.boxes, cfg) if rule == "table" else None
    cap = torch.full((n,), CAP)
    count = torch.zeros(n, dtype=torch.long)
    rows, act = [], torch.zeros(n)
    seen_t = torch.full((n,), float("inf"))  # 사람이 다가오기 시작한 때와 로봇이 반응한 때
    react_t = torch.full((n,), float("inf"))
    used = torch.zeros(n, 6)
    helped = torch.zeros(n, dtype=torch.bool)
    prev = e.xy.clone()
    while bool((count < episodes).any()):
        pos, pvel = e.person()
        ranges = e.rays(pos)
        e.sense.step(e.step_i, e.xy, e.yaw, e.cmd[:, 1], ranges, e.look(pos, ranges))
        r = e.route
        e.prog, _, la = rs.follow(e.path[r], e.cum[r], e.npts[r], e.prog, e.xy, FOLLOW_M, 20)
        _, ang = ts.goal_in_robot_frame(e.xy, e.yaw, la)
        base = pt.track(ang, cap)
        if table is not None:
            p, v, ok, _ = e.sense.person()
            if truth:
                p, v, ok = pos, pvel, torch.ones(n, dtype=torch.bool)
            target = table.step(base, e.path[r], e.cum[r], e.npts[r], e.prog, e.xy, e.yaw, cap, p, v, ok, e.sense.points)
            used += torch.nn.functional.one_hot(table.mode, 6) * DT
            helped |= table.help
        else:
            target = base
        now = e.step_i * DT
        near = (pos - e.xy).norm(dim=-1)
        toward = ((e.xy - pos) * pvel).sum(-1) > 0.3 * near * pvel.norm(dim=-1)
        start = torch.isinf(seen_t) & (pvel.norm(dim=-1) > 0.01) & toward & (near < 1.0)
        seen_t = torch.where(start, now, seen_t)
        slow = target[:, 0] < base[:, 0] - 0.02
        react_t = torch.where(torch.isfinite(seen_t) & torch.isinf(react_t) & slow, now, react_t)
        if log is not None:
            log.append(tuple(x.clone() for x in (e.xy, e.yaw, pos, target, table.mode if table else count, e.step_i, *e.sense.person()[:3])))
        e.cmd = ts.rate_limit(e.cmd, target, DT)
        mid = e.yaw + 0.5 * DT * e.cmd[:, 1]
        e.xy = e.xy + DT * e.cmd[:, 0:1] * torch.stack((torch.cos(mid), torch.sin(mid)), -1)
        e.yaw = e.yaw + DT * e.cmd[:, 1]
        e.advance_person()
        e.step_i = e.step_i + 1
        act += (e.xy - prev).norm(dim=-1)
        prev = e.xy.clone()
        pos, pvel2 = e.person()
        wall, body = e.gaps(pos)
        goal = e.path[r, e.npts[r] - 1]
        hit_p, hit_w = body <= arena.ARENA.graze_m, wall <= arena.ARENA.graze_m
        won = (goal - e.xy).norm(dim=-1) < ts.SPEC.success_radius
        late = e.step_i * DT >= LIMIT_S
        done = hit_p | hit_w | won | late
        ids = torch.nonzero(done)[:, 0]
        if len(ids):
            code = torch.where(hit_p, 1, torch.where(hit_w, 2, torch.where(won, 0, 3)))
            for i in ids.tolist():
                if count[i] < episodes:
                    rows.append((i, int(code[i]), float(e.step_i[i] * DT), float(pvel2[i].norm()), float(e.cmd[i, 0]), float(react_t[i] - seen_t[i]),
                                 bool(helped[i]), int(table.mode[i]) if table else -1, *used[i].tolist()))
            count[ids] += 1
            if table is not None:
                table.reset(ids)
            e.reset(ids)
            prev[ids] = e.xy[ids]
            seen_t[ids] = react_t[ids] = float("inf")
            used[ids], helped[ids], act[ids] = 0.0, False, 0.0
    return np.array(rows, float), e


def summary(rows):
    n = len(rows)
    code = rows[:, 1]

    def rate(x):
        return [round(float(x.mean() * 100), 1), round(100 * math.sqrt(max(x.mean() * (1 - x.mean()), 1e-9) / n), 1)]

    ok = rows[code == 0]
    react = rows[np.isfinite(rows[:, 5]), 5]
    return {"episodes": n, "success": rate(code == 0), "person": rate(code == 1), "wall": rate(code == 2), "timeout": rate(code == 3),
            "person_while_standing": rate((code == 1) & (np.abs(rows[:, 4]) < 0.01)),
            "time_s": round(float(np.median(ok[:, 2])), 1) if len(ok) else None,
            "react_s": round(float(np.median(react)), 2) if len(react) else None, "help": rate(rows[:, 6] > 0),
            "mode_s": dict(zip(pt.NAMES, rows[:, 8:].mean(0).round(1).tolist(), strict=True)),
            "hit_mode": {pt.NAMES[k]: int((rows[code == 1, 7] == k).sum()) for k in range(6)}}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--routes", required=True)
    ap.add_argument("--scene", choices=("cross", "along"), default="cross")
    ap.add_argument("--robot", choices=("carry", "clean"), default="carry")
    ap.add_argument("--rule", choices=("none", "table"), default="table")
    ap.add_argument("--set", default="", help="person_table 값: NAME=VALUE,...")
    ap.add_argument("--truth", action="store_true", help="추적 대신 참 위치 (까닭을 가를 때만)")
    ap.add_argument("--kalman", action="store_true", help="속도를 칼만 추적 그대로 (기본은 최근 자리의 직선)")
    ap.add_argument("--movers", action="store_true", help="카메라가 못 본, 움직이는 덩어리도 사람으로 봄")
    ap.add_argument("--n", type=int, default=192)
    ap.add_argument("--episodes", type=int, default=2)
    ap.add_argument("--seed", type=int, default=1)
    a = ap.parse_args()
    rows, _ = run(a.scene, a.robot, a.rule, a.routes, a.n, a.episodes, a.seed, pt.parse(a.set), a.truth, fit=not a.kalman, movers=a.movers)
    print(a.scene, a.robot, a.rule, a.set, "truth" if a.truth else "kalman" if a.kalman else "", "movers" if a.movers else "", json.dumps(summary(rows)), flush=True)


if __name__ == "__main__":
    main()
