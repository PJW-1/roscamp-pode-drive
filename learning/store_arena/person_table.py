"""사람 대응표 규칙 (사용자 지시 2026-12-23, docs/rl_person_fusion_2026-12-23.md 2절). 시뮬레이터 없이 돈다.

입력은 융합 추적 (person_sense) 의 사람 자리 · 속도, 라이다 점, 자기 경로, 지도의 벽뿐이다. 위에서부터 먼저 맞는 것을 한다.
  1. 서 있어도, 이대로 가도 ttc_s 안에 닿을 것 같음 → 뒤가 비었으면 물러남 → 아니면 빈 쪽으로 피함 → 둘 다 안 되면 서서
     넘김 (help)
  2. 길 위 stop_m 안 → 섬. 비키면 바로 감. wait_s 를 넘게 기다렸으면 넘김 (다른 길, 없으면 AI 관제)
     band=1 이면 길을 가로질러 걷는 사람은 person_band.BandRule 로 본다: 사람이 다시 돌아오기 전에 다 지나갈 수 있을 때를
     "비켰다"고 보고, 그 전에는 사람이 지나는 띠 앞 band_stop_m 에서 기다린다. 띠 안에서는 서지 않는다
     (통로에서는 비키자마자 출발하면 돌아선 사람과 로봇 옆에서 부딪힌다)
  3. 이대로 가면 ttc_s 안에 닿음 (서면 안 닿음) → 섬
  4. 길 쪽으로 오는 중 → 줄임
  5. 나머지 → 원래 주행
물러남 · 피함은 (v, w) 후보를 look_s 만큼 굴려 보고, 라이다 점에 static_m 안으로 들지 않는 것만 쓴다.
"""

from __future__ import annotations

import dataclasses
from dataclasses import dataclass

import person_band as pb
import person_rule as pr
import torch

GO, SLOW, STOP, BACK, SIDE, HELP = range(6)
NAMES = ("go", "slow", "stop", "back", "side", "help")


@dataclass(frozen=True)
class TableCfg:
    stop_m: float = 0.65  # 길을 따라 이 안이면 선다 (person_watch.stop_m)
    side_m: float = 0.12  # 길에서 옆으로 이 안이면 길 위 (person_watch.corridor_m)
    wait_s: float = 3.0  # 한 사람 앞에서 기다리는 한도
    forget_s: float = 0.5  # 이만큼 길 위에 없으면 다음 기다림은 처음부터 센다
    slow_frac: float = 0.5  # 줄임: 원래 속도의 비율
    slow_look_s: float = 4.0  # 이 시간 안에 길로 들어올 것 같으면 오는 중
    slow_reach_m: float = 1.0  # 길을 따라 이 안으로 들어오는 것만
    band: int = 1  # 0: 표를 글자 그대로 (비키자마자 출발)
    band_stop_m: float = 0.16
    band_rest_s: float = 0.2  # 걷는 사람이 끝에서 적어도 이만큼 쉰다고 봄: 시뮬 장면에 맞춘 값이고 실물 사람으로 잰 값이 아님
    band_pass_m: float = 0.01  # 지나는 동안 사람이 있을 수 있는 구간과 남길 틈 (추적 자리 오차를 견디는 몫)
    band_slack_s: float = 0.1  # 사람이 예측보다 이만큼 이르거나 늦어도 됨 (추적 속도 오차를 견디는 몫)
    band_confirm_s: float = 0.0  # 갈 수 있음이 이만큼 이어져야 출발
    band_turn: int = 0  # 1: 사람이 돌아서는 반대쪽 끝을 아직 못 봤으면 가지 않음
    band_seen: int = 2  # BandSpec.from_seen
    band_speed_frac: float = 0.0
    band_slow_gain: float = 0.25  # BandSpec.slow_gain
    band_rest_once: int = 1  # BandSpec.rest_once
    ttc_s: float = 2.0
    touch_m: float = 0.03  # 표면 사이가 이 안이면 닿는 것으로 본다
    unsure_mps: float = 0.03  # 움직이기 전에는 사람 속도가 이만큼 틀릴 수 있다고 본다 (추적 속도 오차): 서는 것에만 쓴다
    stay_m: float = 0.06  # 이 안에서만 맴돈 지 stay_s 가 지났거나, 알고 나서 아직 이만큼 움직이지 않은 사람은 서 있는 사람 (추적 잡음 1 ~ 2 cm)
    stay_s: float = 2.5  # 가장 느린 사람 (0.05 m/s) 이 stay_m 을 걷는 1.2 s + 끝에서 쉬는 시간 1 s 보다 길게
    commit_m: float = 0.03  # 띠를 지나는 중에는, 그대로 지나가는 것보다 이만큼은 더 멀어질 때만 피한다 (앞뒤로 오가며 시간을 잃지 않게)
    back_v: float = 0.10  # m/s
    look_s: float = 2.0  # 후보를 굴려 보는 시간
    static_m: float = 0.025  # 벽 · 상자 · 로봇과 남길 틈 (라이다 거리 오차 1 cm 의 두 배 남짓)
    creep_m: float = 0.0  # 이미 그보다 가까우면 지금보다 이만큼까지만 더 가까워질 수 있음
    side_v: tuple = (-0.10, 0.06, 0.12)
    side_w: tuple = (-1.0, -0.5, 0.0, 0.5, 1.0)
    keep_m: float = 0.01  # 하던 회피를 바꾸려면 이만큼은 더 좋아야 한다
    person_r: float = 0.04
    foot_x: tuple = (-0.0745, 0.0387)
    foot_y: float = 0.047
    points: int = 90  # 라이다를 이 수의 부채꼴로 줄인다
    path_n: int = 64  # 앞쪽 경로점만 본다 (0.025 m 간격이면 1.6 m)


def parse(text: str) -> TableCfg:
    """"NAME=VALUE,..." → TableCfg."""
    out = {}
    kinds = {f.name: type(f.default) for f in dataclasses.fields(TableCfg)}
    for item in filter(None, (t.strip() for t in text.split(","))):
        k, v = item.split("=")
        if k not in kinds or kinds[k] is tuple:
            raise ValueError(f"person table: unknown setting {k!r}")
        out[k] = kinds[k](float(v))
    return TableCfg(**out)


def roll(v, w, t):
    """(v, w) (..., 1) 로 시간 t (H,) 만큼 간 자세 (x, y, yaw) (..., H), 지금 로봇 틀."""
    a = w * t
    small = w.abs() < 1e-6
    ww = torch.where(small, torch.ones_like(w), w)
    x = torch.where(small, v * t, v / ww * torch.sin(a))
    y = torch.where(small, torch.zeros_like(a), v / ww * (1 - torch.cos(a)))
    return x, y, a


def box_gap(px, py, x, y, yaw, c: TableCfg):
    """자세 (x, y, yaw) 에 놓은 발자국에서 점 (px, py) 까지 거리 (모두 지금 로봇 틀, 서로 넓혀지는 모양). 발자국 안쪽은 음수."""
    co, si = torch.cos(yaw), torch.sin(yaw)
    dx, dy = px - x, py - y
    lx, ly = co * dx + si * dy, -si * dx + co * dy
    ex = torch.maximum(c.foot_x[0] - lx, lx - c.foot_x[1])
    ey = ly.abs() - c.foot_y
    return torch.hypot(ex.clamp(min=0.0), ey.clamp(min=0.0)) + torch.maximum(ex, ey).clamp(max=0.0)


class PersonTable:
    def __init__(self, n: int, dt: float, device, walls=None, cfg: TableCfg | None = None):
        """walls (B, 4): 로봇이 아는 지도의 벽과 진열대 (band=1 일 때 필요)."""
        cfg = cfg or TableCfg()
        spec = pb.BandSpec(person_r=cfg.person_r, stop_m=cfg.band_stop_m, rest_s=cfg.band_rest_s, pass_m=cfg.band_pass_m,
                           slack_s=cfg.band_slack_s, confirm_s=cfg.band_confirm_s, need_turn=float(cfg.band_turn),
                           from_seen=float(cfg.band_seen), speed_frac=cfg.band_speed_frac,
                           slow_gain=cfg.band_slow_gain, rest_once=float(cfg.band_rest_once))
        self.band = pb.BandRule(n, dt, device, walls, spec) if cfg.band else None
        self.n, self.dt, self.device, self.cfg = n, float(dt), device, cfg
        side = [max(v, -cfg.back_v) for v in cfg.side_v]  # 후진은 back_v 보다 빠르지 않게
        vw = [(-cfg.back_v, 0.0)] + [(v, w) for v in side for w in cfg.side_w if (v, w) != (-cfg.back_v, 0.0)]
        self.cand = torch.tensor(vw, device=device)  # 0 번이 곧은 후진
        self.t = torch.arange(1, round(cfg.look_s / 0.1) + 1, device=device) * 0.1
        self.mode = torch.full((n,), GO, dtype=torch.long, device=device)
        self.waited = torch.zeros(n, device=device)
        self.clear = torch.zeros(n, device=device)
        self.last = torch.full((n,), -1, dtype=torch.long, device=device)  # 하던 회피 후보
        self.help = torch.zeros(n, dtype=torch.bool, device=device)
        self.anchor = torch.full((n, 2), 1e6, device=device)  # 사람이 마지막으로 stay_m 넘게 옮긴 자리
        self.stay = torch.zeros(n, device=device)  # 그 뒤 지난 시간
        self.walks = torch.zeros(n, dtype=torch.bool, device=device)  # 걷는 것을 자리로 확인한 사람

    def reset(self, ids) -> None:
        m = torch.zeros(self.n, dtype=torch.bool, device=self.device)
        m[ids] = True
        self.mode = torch.where(m, GO, self.mode)
        self.waited, self.clear = torch.where(m, 0.0, self.waited), torch.where(m, 0.0, self.clear)
        self.last, self.help = torch.where(m, -1, self.last), self.help & ~m
        self.anchor, self.walks = torch.where(m[:, None], 1e6, self.anchor), self.walks & ~m
        self.stay = torch.where(m, 0.0, self.stay)
        if self.band is not None:
            self.band.reset(ids)

    def shift(self, turn, move) -> None:
        """기억한 자리를 새 틀로 옮김 (BandRule.shift)."""
        self.anchor = torch.where(self.anchor[:, :1] > 1e5, self.anchor, self.anchor @ turn + move)
        if self.band is not None:
            self.band.shift(turn, move)

    def _walking(self, person, known) -> None:
        """추적의 속도는 서 있는 사람에게도 0.03 m/s 를 넘나들어, 자리가 실제로 옮겨 갔는지로 가린다."""
        c = self.cfg
        gone = (person - self.anchor).norm(dim=-1)
        fresh, moved = known & (self.anchor[:, 0] > 1e5), known & (gone > c.stay_m)
        self.walks = torch.where(fresh, False, self.walks | moved)
        self.stay = torch.where(moved, 0.0, self.stay + self.dt)
        self.walks = self.walks & (self.stay < c.stay_s)
        self.anchor = torch.where(moved[:, None], person, self.anchor)

    def _static(self, points, xy, yaw, person, known):
        """라이다 점 (n, R, 2) 을 로봇 틀로 옮기고 부채꼴마다 가장 가까운 점만 (n, P). 사람의 점은 뺀다."""
        c = self.cfg
        d = points - xy[:, None]
        co, si = torch.cos(yaw)[:, None], torch.sin(yaw)[:, None]
        x, y = co * d[..., 0] + si * d[..., 1], -si * d[..., 0] + co * d[..., 1]
        mine = known[:, None] & ((points - person[:, None]).norm(dim=-1) <= c.person_r + 0.03)
        r = torch.where(mine, 1e6, torch.hypot(x, y))
        n, r_ = r.shape
        k = r.view(n, c.points, r_ // c.points).argmin(-1) + torch.arange(c.points, device=self.device) * (r_ // c.points)
        far = r.gather(1, k) > 1.0
        return torch.where(far, 1e6, x.gather(1, k)), torch.where(far, 1e6, y.gather(1, k))

    def step(self, base, path, cum, npts, prog, xy, yaw, cap, person, vel, known, points):
        """목표 (v, w) (n, 2). base (n, 2) 원래 주행의 목표, person (n, 2) 추적의 사람 중심 · vel 속도 (env 틀),
        known (n,) 추적을 쓸 수 있는지, points (n, R, 2) 마지막 스캔의 점 (env 틀)."""
        c, n = self.cfg, self.n
        path, cum, npts, prog = self._ahead(path, cum, npts, prog)
        self._walking(person, known)
        _, on = pr.ahead_on_path(path, cum, npts, prog, xy, person, c.side_m, c.stop_m)
        on = on & known
        co, si = torch.cos(yaw), torch.sin(yaw)

        def body(v):
            return torch.stack((co * v[:, 0] + si * v[:, 1], -si * v[:, 0] + co * v[:, 1]), -1)

        p0, pv = body(person - xy), body(vel)
        px, py = p0[:, 0:1] + pv[:, 0:1] * self.t, p0[:, 1:2] + pv[:, 1:2] * self.t  # (n, H)
        look = self.t <= c.ttc_s + 1e-6
        zero = torch.zeros_like(px)
        gap_stand = box_gap(px, py, zero, zero, zero, c) - c.person_r
        bx, by, ba = roll(base[:, 0:1], base[:, 1:2], self.t)
        gap_go = box_gap(px, py, bx, by, ba, c) - c.person_r
        meet = known & ((gap_go <= c.touch_m) & look).any(-1)
        danger = meet & ((gap_stand <= c.touch_m) & look).any(-1)
        coming = self._coming(path, cum, npts, prog, xy, person, vel, known & ~on)
        wait = on | meet | (known & ((gap_go <= c.touch_m + c.unsure_mps * self.t) & (gap_go < gap_stand - 0.005) & look).any(-1))
        through = torch.zeros_like(meet)
        if self.band is not None:
            # 가로질러 걷는 사람: 서고 가는 것을 띠 규칙이 정한다. 띠 안이거나 지나가기로 정했으면 줄이지도 서지도 않는다
            _, hold = self.band.step(base, path, cum, npts, prog, xy, yaw, cap, person, vel, known)
            has, _, inside, going, _ = self.band.state.unbind(-1)
            along_me, head_on = self._head_on(path, npts, prog, xy, person, vel)
            cross = has & (torch.isfinite(self.band.left) | inside) & self.band.crossing & ~head_on
            # 아직 걷는 것을 확인하지 못했거나 서 있는 사람: 띠 규칙이 서라고 하면 서지만, 가도 된다고 해도 표의 답 (길 위면 섬) 을 따른다
            stands, cross = cross & ~self.walks, cross & self.walks
            wait = torch.where(cross, hold, wait) | (stands & hold)
            coming = coming & ~(cross & (inside | going))
            on = torch.where(cross, hold, on)
            # 내 길과 나란히 걷는 사람 쪽으로 더 다가가 1 s 안에 닿을 만큼 가까워질 때는 지나가기를 고집하지 않는다 (모퉁이)
            soon = self.t <= 1.0 + 1e-6
            into = known & along_me & ((gap_go <= c.touch_m) & (gap_go < gap_stand - 0.005) & soon).any(-1)
            through = cross & (inside | going) & ~into
            wait = wait | (cross & into)
        out = base.clone()
        pick = torch.full((n,), -1, dtype=torch.long, device=self.device)
        stuck = torch.zeros(n, dtype=torch.bool, device=self.device)
        ids = torch.nonzero(danger)[:, 0]
        if len(ids):
            pick_, stuck_ = self._evade(ids, points, xy, yaw, person, known, px, py, gap_stand, cap, through, gap_go)
            pick, stuck = pick.index_put((ids,), pick_), stuck.index_put((ids,), stuck_)
        self.clear = torch.where(on, 0.0, self.clear + self.dt)
        self.waited = torch.where(on, self.waited + self.dt, torch.where(self.clear >= c.forget_s, 0.0, self.waited))
        mode = torch.full_like(self.mode, GO)
        mode = torch.where(coming, SLOW, mode)
        mode = torch.where(wait, STOP, mode)
        passing = danger & (pick == -2)
        danger = danger & ~passing
        mode = torch.where(danger, torch.where(pick == 0, BACK, torch.where(pick > 0, SIDE, STOP)), mode)
        mode = torch.where(passing, GO, mode)
        self.help = (on & (self.waited > c.wait_s)) | stuck
        mode = torch.where(self.help & (mode == STOP), HELP, mode)
        out = torch.where((mode == SLOW)[:, None], base * torch.tensor([c.slow_frac, 1.0], device=self.device), out)
        out = torch.where(((mode == STOP) | (mode == HELP))[:, None], torch.zeros_like(out), out)
        move = self.cand[pick.clamp(min=0)]
        move = torch.stack((torch.minimum(move[:, 0], cap), move[:, 1]), -1)
        out = torch.where((pick >= 0)[:, None], move, out)
        self.last, self.mode = pick, mode
        return out

    def _head_on(self, path, npts, prog, xy, person, vel):
        """(내 길과 나란히 걷는지, 그 가운데 나를 향해 마주 걸어오는지) (n,). 모퉁이 앞에서는 띠가 모퉁이 뒤의 길과 만나서 가로지르는 것처럼 보인다."""
        c, rows = self.cfg, torch.arange(self.n, device=self.device)
        d = path[rows, torch.minimum(prog + 2, npts - 1)] - path[rows, prog]
        d = d / d.norm(dim=-1, keepdim=True).clamp(min=1e-6)
        speed = vel.norm(dim=-1)
        u = vel / speed.clamp(min=1e-6)[:, None]
        q = xy - person
        off = (q[:, 0] * u[:, 1] - q[:, 1] * u[:, 0]).abs()
        along = (u[:, 0] * d[:, 1] - u[:, 1] * d[:, 0]).abs() < 0.5  # 30 도 안
        along = along & (speed > 0.02)
        return along, along & ((q * u).sum(-1) > 0) & (off < c.foot_y + c.person_r + c.touch_m)

    def _ahead(self, path, cum, npts, prog):
        """진행점부터 path_n 개의 경로점만 (계산을 줄임)."""
        k = min(self.cfg.path_n, path.shape[1])
        i = torch.minimum(prog[:, None] + torch.arange(k, device=self.device)[None], (npts - 1)[:, None])
        left = torch.minimum(npts - prog, torch.full_like(npts, k)).clamp(min=2)
        return path.gather(1, i[..., None].expand(-1, -1, 2)), cum.gather(1, i), left, torch.zeros_like(prog)

    def _coming(self, path, cum, npts, prog, xy, centre, vel, on):
        """지금은 길 밖이지만 slow_look_s 안에 길 (slow_reach_m 앞까지) 로 들어올 것 같은지 (n,)."""
        c = self.cfg
        hit = torch.zeros(self.n, dtype=torch.bool, device=self.device)
        on = on & (vel.norm(dim=-1) > 0.02)
        for k in range(1, round(c.slow_look_s / 0.4) + 1):
            hit = hit | pr.ahead_on_path(path, cum, npts, prog, xy, centre + vel * (0.4 * k), c.side_m, c.slow_reach_m)[1]
        return hit & on

    def _evade(self, ids, points, xy, yaw, person, known, px, py, gap_stand, cap, through, gap_go):
        c = self.cfg
        sx, sy = self._static(points[ids], xy[ids], yaw[ids], person[ids], known[ids])
        v, w = self.cand[:, 0], self.cand[:, 1]
        v = torch.minimum(v[None], cap[ids][:, None])  # (m, K)
        x, y, a = roll(v[..., None], w[None, :, None].expand(len(ids), -1, 1), self.t)  # (m, K, H)
        still = box_gap(sx, sy, torch.zeros_like(sx), torch.zeros_like(sx), torch.zeros_like(sx), c).amin(-1)
        wall = torch.full((len(ids), len(self.cand)), float("inf"), device=self.device)
        for h in range(1, x.shape[-1], 2):  # 0.2 s 간격이면 넉넉하다 (2 cm)
            g = box_gap(sx[:, None], sy[:, None], x[..., h, None], y[..., h, None], a[..., h, None], c)
            wall = torch.minimum(wall, g.amin(-1))
        room = wall >= torch.minimum(torch.full_like(still, c.static_m), still - c.creep_m)[:, None]
        far = (box_gap(px[ids][:, None], py[ids][:, None], x, y, a, c) - c.person_r).amin(-1)  # (m, K)
        safe = room & (far > c.touch_m)
        score = torch.where(room, far, -1.0)
        last = self.last[ids]
        keep = torch.nn.functional.one_hot(last.clamp(min=0), len(self.cand)).bool() & (last >= 0)[:, None]
        best = (score + torch.where(keep, c.keep_m, 0.0)).argmax(-1)
        rows = torch.arange(len(ids), device=self.device)
        # 뒤가 비었으면 물러남 (표의 순서). 아니면 가장 멀어지는 쪽. 안전한 것이 없어도 서 있기보다 나으면 한다
        stand = gap_stand[ids].amin(-1)
        better = score[rows, best] > stand + c.keep_m
        pick = torch.where(safe[:, 0], 0, torch.where(safe[rows, best] | better, best, -1))
        go = gap_go[ids].amin(-1)
        other = torch.where(pick >= 0, score.gather(1, pick.clamp(min=0)[:, None])[:, 0], stand)  # 갈 곳이 없으면 서 있는 것과 견준다
        on_through = through[ids] & (other <= go + c.commit_m)
        return torch.where(on_through, -2, pick), (pick < 0) & ~on_through  # -2: 그대로 지나간다


def track(la_ang, top, k_w: float = 2.5, w_max: float = 1.0):
    """경로만 따라가는 원래 주행: 크게 틀어지면 제자리에서 돌고, 아니면 앞 점으로 간다. (v, w) (n, 2)."""
    a = torch.atan2(torch.sin(la_ang), torch.cos(la_ang))
    turn = a.abs() > 0.6
    v = torch.where(turn, torch.zeros_like(a), top * torch.cos(a).clamp(min=0.0) ** 2)
    w = (k_w * a).clamp(-w_max, w_max)
    return torch.stack((v, w), -1)
