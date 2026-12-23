"""Isaac env (store_arena_env) 에 붙는 사람 대응표: 추적 (person_sense) -> 표 (person_table), 그리고 채점용 기록.

PersonPilot 은 정책의 목표 (v, w) 를 표의 답으로 바꾼다. act=False 면 답을 적기만 하고 (따라 배우기의 선생) 로봇은 정책대로
간다. 추적은 관측을 만들 때 스텝마다 한 번 돌고, features() 가 그 값을 정책의 관측 (task_spec.fusion_block) 으로 낸다. source track: 카메라 검출 + 라이다 추적만, true: 참 위치
(까닭을 가를 때만). PersonMeter 는 참 위치로 채점만 한다: 사람이 다가오기 시작한 때부터 로봇의 속도 명령이
최고 속도의 절반 밑으로 떨어질 때까지의 시간. 어느 방식이든 같은 잣대로 잰다.
"""

from __future__ import annotations

import person_sense
import person_table as pt
import route_spec as rs
import scan_follow as sf
import task_spec as ts
import torch
import vision_sim as vsim

FOLLOW_M = 0.10  # 원래 주행 (track_target) 이 보는 앞 점
SENSE_SEED = 7919


def parse(text: str):
    """play.py --person_table "track|movers|true[,NAME=VALUE...]" -> (source, TableCfg)."""
    source, _, rest = text.partition(",")
    if source not in ("track", "movers", "true"):
        raise ValueError(f"expected track, movers or true first, got {text!r}")
    return source, pt.parse(rest)


def track_target(env):
    """경로만 따라가는 원래 주행의 목표 (v, w) (n, 2): 사람도 라이다도 보지 않는다."""
    r, (xy, yaw) = env.route, env.robot_pose()
    _, _, la = rs.follow(env.r_path[r], env.r_cum[r], env.r_npts[r], env.prog, xy, FOLLOW_M, int(env.arena.follow_window))
    _, ang = ts.goal_in_robot_frame(xy, yaw, la)
    return pt.track(ang, cap_of(env))


def cap_of(env):
    return env.v_cap if env.cap_active else torch.full_like(env.v_cap, ts.ACTION_LIMITS.v_max)


class PersonPilot:
    def __init__(self, env, source: str, cfg: pt.TableCfg, seed: int = 0, act: bool = True):
        n, dev = env.num_envs, env.device
        self.env, self.source, self.cfg, self.act = env, source, cfg, act
        self.due = True  # 이 스텝의 추적을 아직 돌리지 않음
        self.base = None  # 표가 원래 주행으로 볼 목표 (없으면 정책의 목표). 스텝마다 새로 준다
        self.did = None  # 지난 step 의 (원래 주행의 목표, 표의 답, 상태): 에피소드가 끝나도 남는다
        self.table = pt.PersonTable(n, env.step_dt, dev, env.static_rects, cfg)
        self.sense = person_sense.PersonSense(
            n, env.step_dt, env.vision_objects()[0].shape[1], len(env.robot_objs), env.static_rects, dev,
            seed + SENSE_SEED, sf.FollowParams(movers=int(source == "movers")),
            bounds=tuple(float(v) for v in env.routes_bounds),
        )
        self.used = torch.zeros(n, len(pt.NAMES), device=dev)
        self.helped = torch.zeros(n, dtype=torch.bool, device=dev)
        self.last = torch.zeros(n, len(pt.NAMES) + 1, device=dev)  # 지난 에피소드: 상태마다 쓴 시간 [s], 넘김

    def reset(self, ids) -> None:
        row = torch.cat((self.used, self.helped[:, None].float()), -1)
        m = torch.zeros(len(row), dtype=torch.bool, device=row.device)
        m[ids] = True
        self.last = torch.where(m[:, None], row, self.last)
        self.used, self.helped = torch.where(m[:, None], 0.0, self.used), self.helped & ~m
        self.table.reset(ids)
        self.sense.reset(ids)

    def look(self):
        """로봇이 받는 것으로 추적을 한 스텝 (제어 스텝마다 한 번)."""
        e = self.env
        xy, yaw = e.robot_pose()
        cen, oy, half, rad, act, kind = e.vision_objects()
        ranges = e.lidar_ranges()
        d, b, vis = vsim.candidate_truth(xy, yaw, cen, oy, half, rad, act, ranges, self.sense.cam.fov_half)
        rob = e.robot_state()
        at = torch.stack([p for p, _, _ in rob], 1) if rob else None
        on = torch.stack([a for _, _, a in rob], 1) if rob else None
        self.sense.step(e.episode_length_buf, xy, yaw, e.body_velocity()[:, 1], ranges, (d, b, vis, kind), at, on)
        self.due = False

    def features(self):
        """(n, FUSION_DIM) 추적과 다른 로봇 (task_spec.fusion_block). 띠 칸은 표가 지난 스텝에 본 것이다."""
        if self.due:
            self.look()
        e, s = self.env, self.sense
        xy, yaw = e.robot_pose()
        pos, vel, known, unseen = s.person()
        c, k = torch.cos(yaw)[:, None], torch.sin(yaw)[:, None]

        def body(v):  # (n, M, 2)
            return torch.stack((c * v[..., 0] + k * v[..., 1], -k * v[..., 0] + c * v[..., 1]), -1)

        rob, on = body(s.rob[0] - xy[:, None]), s.rob_on[0]
        near = torch.where(on, rob.norm(dim=-1), float("inf")).argsort(1)
        rob, on = rob.gather(1, near[..., None].expand(-1, -1, 2)), on.gather(1, near)
        band = self.table.band
        has, inside = band.state[:, 0] & band.crossing, band.state[:, 2]
        left = torch.where(has, band.left, float("inf"))
        return ts.fusion_block(known, body((pos - xy)[:, None])[:, 0], body(vel[:, None])[:, 0], unseen, band.ends, left, has & inside, rob, on)

    def step(self, target):
        """(목표 (n, 2), 표의 답이 원래 목표보다 느린지 (n,))."""
        e = self.env
        if self.due:
            self.look()
        self.due = True
        base, self.base = target if self.base is None else self.base, None
        xy, yaw = e.robot_pose()
        pos, vel, known, _ = self.sense.person()
        if self.source == "true":
            pos, _, vel, known = e.mover_state()[0]
        r = e.route
        out = self.table.step(base, e.r_path[r], e.r_cum[r], e.r_npts[r], e.prog, xy, yaw, cap_of(e), pos, vel, known,
                              self.sense.points)
        self.used = self.used + torch.nn.functional.one_hot(self.table.mode, len(pt.NAMES)) * e.step_dt
        self.helped = self.helped | self.table.help
        self.did = (base, out, self.table.mode)
        return (out if self.act else target), out[:, 0] < base[:, 0] - 1e-6


class PersonMeter:
    """사람이 다가오기 시작한 때 (중심 사이 1 m 안에서 로봇 쪽 72 도 안으로 걸음) 와 로봇이 반응한 때 (속도 명령이
    최고 속도의 절반 밑). last (n, 2): 반응하기까지 [s] (반응 안 함 inf, 다가온 적 없음 nan), 그때 이미 느렸는지."""

    NEAR_M, COS, MOVING_MPS, SLOW = 1.0, 0.3, 0.01, 0.5

    def __init__(self, n: int, device):
        self.start = torch.full((n,), float("inf"), device=device)
        self.react = torch.full((n,), float("inf"), device=device)
        self.last = torch.zeros(n, 2, device=device)

    def reset(self, ids) -> None:
        m = torch.zeros(len(self.start), dtype=torch.bool, device=self.start.device)
        m[ids] = True
        wait = torch.where(torch.isfinite(self.start), self.react - self.start, float("nan"))
        self.last = torch.where(m[:, None], torch.stack((wait, (wait == 0).float()), -1), self.last)
        self.start, self.react = torch.where(m, float("inf"), self.start), torch.where(m, float("inf"), self.react)

    def step(self, now, xy, person, vel, on, cmd_v, cap) -> None:
        d = xy - person
        near, speed = d.norm(dim=-1), vel.norm(dim=-1)
        begin = on & (near < self.NEAR_M) & (speed > self.MOVING_MPS) & ((d * vel).sum(-1) > self.COS * near * speed)
        self.start = torch.where(begin & torch.isinf(self.start), now, self.start)
        slow = cmd_v < self.SLOW * cap
        self.react = torch.where(torch.isfinite(self.start) & torch.isinf(self.react) & slow, now, self.react)
