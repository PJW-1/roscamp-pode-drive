"""로봇 한 대에 추적 (scan_follow) 과 대응표 (person_table) 를 돌린다: Isaac env 와 같은 코드, 입력만 ROS 메시지.

WSL 에는 torch 가 없어 Windows 파이썬으로 돌리고, ROS 노드 (tools/person_pilot/person_pilot_node.py) 와 표준 입출력으로
한 줄에 JSON 하나씩 주고받는다. 시각은 초, 각은 rad, 자세는 [x, y, yaw].
    {"k": "start", "cap": 0.12, "set": "NAME=VALUE,...", "source": "track|movers", "policy": "<체크포인트>"}   맨 처음 한 번
    {"k": "reset"}                                         추적과 표를 처음부터 (로봇을 옮겨 놓았을 때)
    {"k": "path", "p": [[x, y], ...], "new": true}         map 틀의 길. new: 목표가 바뀜 (표의 상태를 지운다)
    {"k": "scan", "t", "odom", "map", "r": [...], "a0", "da", "lid"}   odom · map: 찍은 때의 base, lid: base 에서 본 라이다
    {"k": "det", "t", "now", "odom", "d": [["person", x, y], ...]}   odom: 찍은 때의 base, x · y: 그때의 base 틀, now: 받은 때
    {"k": "robots", "p": [[x, y], ...]}                    다른 로봇이 알린 자리 (map 틀)
    {"k": "step", "t", "odom", "map", "vel": [v, w]}       → 답 {"v", "w", "mode", "help", "person": [x, y, vx, vy]|null, "unseen"}
정책을 주면 답에 "pv", "pw" (정책의 목표 속도) 가 더 붙는다. 표는 그때도 돌아 정책의 융합 관측을 만든다.
사람은 시작 때의 map 과 맞춘 odom 틀에서 추적한다 (위치 추정이 고쳐질 때 튀지 않게). 길 · 벽과 견줄 때만 지금 map 으로 옮긴다.
"""

from __future__ import annotations

import json
import math
import os
import sys

import torch

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, "..", "goal_reach")]
import arena_spec as arena  # noqa: E402
import person_table as pt  # noqa: E402
import policy_live  # noqa: E402
import route_spec as rs  # noqa: E402
import scan_follow as sf  # noqa: E402
import task_spec as ts  # noqa: E402

FOLLOW_M = 0.10  # person_pilot.FOLLOW_M (그 모듈은 Isaac env 를 부른다)
PATH_STEP_M = 0.025  # 경로표의 점 간격
RAYS = 360  # Isaac env 의 줄 수. 덩어리 묶기 (gap_rays) 와 표의 부채꼴이 이 수를 전제로 한다
KINDS = ("person", "object", "robot")  # 이름 없는 덩어리 (unknown) 는 놓침과 같다


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2])


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2])


def resample(points, step: float = PATH_STEP_M):
    """점 사이가 step 인 길 (M, 2) 과 호장 (M,). 겹친 점은 뺀다."""
    p = torch.tensor(points, dtype=torch.float32)
    keep = torch.cat((torch.ones(1, dtype=torch.bool), (p[1:] - p[:-1]).norm(dim=-1) > 1e-4))
    p = p[keep]
    if len(p) < 2:
        raise ValueError("a path needs two different points")
    s = torch.cat((torch.zeros(1), (p[1:] - p[:-1]).norm(dim=-1).cumsum(0)))
    m = max(2, int(round(float(s[-1]) / step)) + 1)
    at = torch.linspace(0.0, float(s[-1]), m)
    k = torch.searchsorted(s, at, right=True).clamp(1, len(p) - 1)
    f = ((at - s[k - 1]) / (s[k] - s[k - 1]))[:, None]
    q = p[k - 1] + f * (p[k] - p[k - 1])
    return q, torch.cat((torch.zeros(1), (q[1:] - q[:-1]).norm(dim=-1).cumsum(0)))


class LivePilot:
    def __init__(self, dt: float = 0.05, cap: float = ts.ACTION_LIMITS.v_max, cfg: pt.TableCfg | None = None, source: str = "track",
                 boxes=None, bounds=None, policy: str = ""):
        """boxes (B, 4): 로봇이 아는 지도의 벽 · 진열대. 비면 경기장 지도의 것."""
        if source not in ("track", "movers"):
            raise ValueError(f"expected track or movers, got {source!r}")
        site = arena.load_site()
        self.boxes = arena.boxes_tensor(arena.arena_boxes(site=site)).float() if boxes is None else boxes
        x0, y0, x1, y1 = site.bounds() if bounds is None else bounds
        still = sf.StillMap(1, (x0 - 0.1, y0 - 0.1, x1 + 0.1, y1 + 0.1), "cpu")
        self.p = sf.FollowParams(movers=int(source == "movers"))
        self.follow = sf.ScanFollow(1, "cpu", self.p, still)
        self.table = pt.PersonTable(1, dt, "cpu", self.boxes, cfg)
        self.policy = policy_live.LivePolicy(policy, dt) if policy else None
        self.cap = torch.tensor([float(cap)])
        self.t0 = self.fix = None  # 처음 map → odom: 추적의 틀 = t0 · odom, fix: 추적의 틀 → 지금 map
        self.path_ = None
        self.robots = torch.full((1, 1, 2), 1e3)
        self.points = torch.full((1, RAYS, 2), 1e6)

    def reset(self) -> None:
        one = torch.zeros(1, dtype=torch.long)
        self.follow.reset(one)
        self.table.reset(one)
        if self.policy is not None:
            self.policy.reset()
        self.t0 = self.fix = self.path_ = None
        self.points = torch.full((1, RAYS, 2), 1e6)

    def _track(self, odom):
        return compose(self.t0, odom)

    def _frame(self, odom, map_):
        if self.t0 is None:
            self.t0 = compose(map_, inverse(odom))

    # ---- 입력 ----
    def path(self, points, new: bool = True) -> None:
        q, s = resample(points)
        self.path_, self.cum = q[None], s[None]
        self.npts, self.prog = torch.tensor([len(q)]), torch.zeros(1, dtype=torch.long)
        self.fresh = True  # 첫 스텝에는 길 전체에서 가장 가까운 점을 찾는다
        if new:
            self.table.reset(torch.zeros(1, dtype=torch.long))

    def scan(self, t, odom, map_, r, a0, da, lid) -> None:
        self._frame(odom, map_)
        base = self._track(odom)
        r = torch.tensor([math.inf if v is None else v for v in r], dtype=torch.float32)
        rel = a0 + da * torch.arange(len(r), dtype=torch.float32) + lid[2]  # base 기준 각
        rel = torch.atan2(torch.sin(rel), torch.cos(rel))
        # -180 도부터 고른 RAYS 줄로: 줄마다 각이 가장 가까운 점 (cluster_points 는 각도 순서를 쓴다)
        want = -math.pi + 2 * math.pi / RAYS * torch.arange(RAYS)
        off = (want[:, None] - rel[None] + math.pi).remainder(2 * math.pi) - math.pi
        near_off, pick = off.abs().min(-1)
        r = torch.where(near_off <= max(math.pi / RAYS, abs(da)), r[pick], math.inf)  # 라이다가 안 보는 쪽은 빈 것으로
        rel = rel[pick]
        r = torch.where(torch.isfinite(r) & (r > 0.05), r, math.inf)
        if self.policy is not None:
            self.policy.scan(r)
        far = torch.where(torch.isfinite(r), r, 1e6)

        def at(pose):
            o = compose(pose, lid)
            a = rel + pose[2]
            return torch.tensor(o[:2]) + far[:, None] * torch.stack((torch.cos(a), torch.sin(a)), -1), torch.tensor([o[:2]])

        pts, origin = at(base)
        mpts, _ = at(map_)
        on = torch.ones(self.robots.shape[:2], dtype=torch.bool)
        ok = sf.unexplained(r[None], mpts[None], self.boxes, self.robots, on, self.p)
        ok = self.follow.moving_only(pts[None], ok, r[None], origin, torch.tensor([base[2]]))
        near, good = sf.cluster_points(r[None], pts[None], ok, self.p)
        self.follow.scan(torch.tensor([t], dtype=torch.float64), near, good, origin)
        self.points = pts[None]

    def det(self, t, odom, d, now=None) -> None:
        named = [row for row in d if row[0] in KINDS]
        if self.policy is not None and (named or not d):  # 이름 없는 덩어리만 있으면 놓친 프레임
            self.policy.det(t, t if now is None else now, odom, named)
        d = named
        if self.t0 is None or not d:
            return
        d.sort(key=lambda row: math.hypot(row[1], row[2]))
        base = self._track(odom)
        xy = torch.tensor([[compose(base, (x, y, 0.0))[:2] for _, x, y in d]], dtype=torch.float32)
        person = torch.tensor([[k == "person" for k, _, _ in d]])
        self.follow.labels(torch.tensor([t], dtype=torch.float64), xy, person, torch.ones_like(person), origin=torch.tensor([base[:2]]))

    # ---- 제어 ----
    def step(self, t, odom, map_, vel_now=(0.0, 0.0)) -> dict:
        self._frame(odom, map_)
        pos, vel, known, unseen = self.follow.fitted(torch.tensor([t], dtype=torch.float64))
        fix = compose(map_, inverse(self._track(odom)))  # 추적의 틀 → 지금 map
        if self.fix is not None:  # 위치 추정이 고쳐진 만큼 표가 기억한 자리도 옮긴다
            d = compose(fix, inverse(self.fix))
            cd, sd = math.cos(d[2]), math.sin(d[2])
            self.table.shift(torch.tensor([[cd, sd], [-sd, cd]]), torch.tensor(d[:2]))
        self.fix = fix
        c, s = math.cos(fix[2]), math.sin(fix[2])
        turn = torch.tensor([[c, s], [-s, c]])

        def to_map(p):
            return p.float() @ turn + torch.tensor(fix[:2])

        pos, vel = to_map(pos), vel.float() @ turn
        seen = dict(person=[round(float(v), 4) for v in (*pos[0], *vel[0])] if bool(known[0]) else None, unseen=round(min(float(unseen[0]), 999.0), 2))
        if self.path_ is None:
            return {"v": 0.0, "w": 0.0, "mode": "none", "help": False, **seen}
        xy, yaw = torch.tensor([map_[:2]]), torch.tensor([map_[2]])
        window = int(self.npts[0]) if self.fresh else 20
        self.fresh = False
        self.prog, _, la = rs.follow(self.path_, self.cum, self.npts, self.prog, xy, FOLLOW_M, window)
        _, ang = ts.goal_in_robot_frame(xy, yaw, la)
        base = pt.track(ang, self.cap)
        more = {}
        if self.policy is not None:
            _, _, far = rs.follow(self.path_, self.cum, self.npts, self.prog, xy, policy_live.LOOKAHEAD_M, 20)
            dist, bearing = ts.goal_in_robot_frame(xy, yaw, far)
            ask = self.policy.step(t, odom[2], vel_now, self.cap, dist, bearing, self._fusion(xy, yaw, pos, vel, known, unseen))
            more = {"pv": round(float(ask[0, 0]), 4), "pw": round(float(ask[0, 1]), 4)}
        out = self.table.step(base, self.path_, self.cum, self.npts, self.prog, xy, yaw, self.cap, pos, vel, known, to_map(self.points))
        return {"v": round(float(out[0, 0]), 4), "w": round(float(out[0, 1]), 4), "mode": pt.NAMES[int(self.table.mode[0])],
                "help": bool(self.table.help[0]), **more, **seen}

    def _fusion(self, xy, yaw, pos, vel, known, unseen):
        """person_pilot.PersonPilot.features 와 같은 칸. 띠 칸은 표가 지난 스텝에 본 것이다."""
        c, s = torch.cos(yaw)[:, None], torch.sin(yaw)[:, None]

        def body(v):  # (1, M, 2)
            return torch.stack((c * v[..., 0] + s * v[..., 1], -s * v[..., 0] + c * v[..., 1]), -1)

        rob = body(self.robots - xy[:, None])
        near = rob.norm(dim=-1).argsort(1)
        rob = rob.gather(1, near[..., None].expand(-1, -1, 2))
        band = self.table.band
        has, inside = band.state[:, 0] & band.crossing, band.state[:, 2]
        left = torch.where(has, band.left, math.inf)
        return ts.fusion_block(known, body((pos - xy)[:, None])[:, 0], body(vel[:, None])[:, 0], unseen.float(), band.ends, left, has & inside,
                               rob, rob.norm(dim=-1) < 100.0)


def serve(lines, write, log) -> None:
    """줄마다 메시지 하나. step 에만 답한다. 알 수 없는 메시지는 멈춘다 (조용히 틀린 채 돌지 않게)."""
    pilot = None
    for line in lines:
        if not line.strip():
            continue
        m = json.loads(line)
        k = m.pop("k")
        if k == "start":
            pilot = LivePilot(m.get("dt", 0.05), m.get("cap", ts.ACTION_LIMITS.v_max), pt.parse(m.get("set", "")), m.get("source", "track"),
                              None if m.get("boxes") is None else torch.tensor(m["boxes"], dtype=torch.float32), policy=m.get("policy", ""))
            write(json.dumps({"ready": True}))
        elif k == "reset":
            pilot.reset()
        elif k == "path":
            pilot.path(m["p"], m.get("new", True))
        elif k == "robots":
            pilot.robots = torch.tensor([m["p"] or [[1e3, 1e3]]], dtype=torch.float32)
        elif k == "scan":
            pilot.scan(m["t"], m["odom"], m["map"], m["r"], m["a0"], m["da"], m["lid"])
        elif k == "det":
            pilot.det(**m)
        elif k == "step":
            write(json.dumps(pilot.step(m["t"], m["odom"], m["map"], m.get("vel", (0.0, 0.0)))))
        else:
            raise ValueError(f"unknown message {k!r}")
    log("input closed")


if __name__ == "__main__":
    torch.set_num_threads(1)
    with torch.inference_mode():
        serve(sys.stdin, lambda s: print(s, flush=True), lambda s: print(s, file=sys.stderr, flush=True))
