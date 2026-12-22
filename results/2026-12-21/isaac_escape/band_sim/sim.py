"""x_cross person against a robot that follows its path exactly: design tool for person_band.BandRule (CPU)."""
import contextlib
import io
import math

import numpy as np
import torch

with contextlib.redirect_stdout(io.StringIO()):
    from geom import path, cum, npts, sp as SP, static, ok as OK
import mover_spec as M, vision_sim as V, person_velocity_torch as PVT, person_band as B
DT = 0.05
FIT = {}
def run(n=1024, seed=11, rule=None, source="true", spec=B.BandSpec(), v_frac=0.95, cap=0.12, trace=None, horizon=64.0):
    g = torch.Generator().manual_seed(seed); rnd = lambda *s: torch.rand(*s, generator=g)
    d = 0.4 + 0.6 * rnd(n); r = M.splus_pick(SP["ok"], SP["s_gap"], d, rnd(n))
    speed, pause = M.splus_speed(n, lambda m: rnd(m)), rnd(n)
    a, b = SP["a"][r], SP["b"][r]; legs = dict(a=a, b=b, speed=speed, pause=pause, phase=M.splus_phase(a, b, speed, pause))
    P, C, N = path[r], cum[r], npts[r]; total = C[torch.arange(n), N - 1]; sg = SP["s_gap"][r]
    s = torch.zeros(n); v = torch.zeros(n); t = torch.zeros(n); wait = torch.ones(n, dtype=torch.bool)
    band = B.BandRule(n, DT, "cpu", static, spec) if rule else None
    vm = V.VisionModel(n, 1, DT, "cpu", seed + 7919); vm.reset(torch.arange(n)); pv = B.PersonFit(n, DT, vm.slots, "cpu", spec.person_r, **FIT)
    lidar = torch.full((n, 360), math.inf); capv = torch.full((n,), cap)
    alive = torch.ones(n, dtype=torch.bool); out = torch.full((n,), 3); T = torch.full((n,), horizon); held = torch.zeros(n); hx = torch.zeros(n)
    prog = torch.zeros(n, dtype=torch.long)
    for i in range(int(horizon / DT)):
        pos, yaw = B.path_poses(P, C, N, s[:, None]); pos, yaw = pos[:, 0], yaw[:, 0]
        pp, _, pvv = M.mover_pose(legs, t)
        prog = (torch.searchsorted(C.contiguous(), (s + 1e-6)[:, None], right=True)[:, 0] - 1).clamp(min=0); prog = torch.minimum(prog, N - 1)
        c = B.segment_clearance(pos, yaw, pp, pp) - 0.04
        hit = alive & (c <= 0.005); done = alive & ~hit & (total - s < 0.05)
        out[hit] = 1; out[done] = 0; T[hit | done] = i * DT; hx[hit] = held[hit]; alive &= ~(hit | done)
        if trace is not None: trace.append((s.clone(), pp.clone(), pos.clone(), alive.clone()))
        if not alive.any(): break
        target = torch.stack((torch.full((n,), v_frac * cap), torch.zeros(n)), -1)
        if source == "vision":
            es = torch.full((n,), i)
            dd, br, vis = V.candidate_truth(pos, yaw, pp[:, None], torch.zeros(n, 1), torch.zeros(n, 1, 2), torch.full((n, 1), 0.04), torch.ones(n, 1, dtype=torch.bool), lidar, vm.fov_half)
            vm.step(es, dd, br, vis, torch.zeros(n, 1, dtype=torch.long))
            pv.step(es, pos, yaw, vm.last_det & (vm.kind == 0), vm.stamp_step, vm.dist, vm.bearing)
        if band is not None:
            if source == "true": q, qv, kn = pp, torch.where(wait[:, None], 0.0, pvv), torch.ones(n, dtype=torch.bool)
            else: q, qv, kn = pv.now(es)
            target, hold = band.step(target, P, C, N, prog, pos, yaw, capv, q, qv, kn); held = torch.where(hold, held + DT, 0.0 * held)
        v = v + (target[:, 0] - v).clamp(-2 * DT, 2 * DT); s = torch.minimum(s + v * DT, total)
        t, wait = M.splus_clock(t + DT, wait, sg - C[torch.arange(n), prog], d)
    o = out.numpy(); f = lambda k: 100 * np.mean(o == k)
    return dict(success=round(f(0), 1), collision=round(f(1), 1), timeout=round(f(3), 1), t_med=float(np.median(T.numpy()[o == 0])) if (o == 0).any() else None, t_p90=round(float(np.percentile(T.numpy()[o == 0], 90)), 1) if (o == 0).any() else None, hit_while_held=round(100 * float((hx[out == 1] > 0).float().mean()), 1) if (o == 1).any() else 0), out, T, (d, speed, pause, r)
