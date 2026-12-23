"""사람이 카메라 밖일 때 라이다로 추적이 얼마나 이어지는지 잰다 (Isaac 기록을 다시 재생, 시뮬레이터 없이 CPU).

저장된 rollouts.npz 의 로봇 자세 · 사람 참 위치 · 상자 · 다른 로봇으로 라이다 스캔을 다시 만들고 (raycast),
카메라 검출 모델 (vision_all) 과 융합 추적 (scan_follow) 을 돌려 참 위치와 견준다. 참 위치는 채점에만 쓴다.
    python learning/store_arena/track_gap.py --seed 1 --out OUT.json RUN_DIR [RUN_DIR ...]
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
import mover_spec as ms  # noqa: E402
import scan_follow as sf  # noqa: E402
import vision_all  # noqa: E402
import vision_sim as vsim  # noqa: E402
from arena_spec import ray_angles, raycast_rects  # noqa: E402

SCAN_EVERY = 2  # 스텝: 라이다 10 Hz (제어 20 Hz)
RAYS = 360
RANGE_SIGMA_M = 0.01
DROP_PROB = 0.02  # 반환이 없는 레이
SPIN_S = 0.1  # 한 바퀴 도는 시간: 도는 동안 로봇이 회전한 만큼 점이 비뚤어진다
SPIN_GAIN_SIGMA = 0.1  # 회전 속도 (오도메트리) 를 잰 비율 오차: 비뚤어짐을 펼 때 (에피소드마다)
POSE_SIGMA = (0.02, 0.02, math.radians(1.0))  # 위치 추정 오차 (에피소드마다)
ROBOT_LAG_STEPS = 4  # 다른 로봇이 알린 자리의 늦음 (0.2 s)
ROBOT_R = 0.06  # 다른 로봇을 원기둥으로 본 반지름
PERSON_R = ms.MOVERS[0].size[0]
NEAR_M, OK_M, WRONG_M, WRONG_S = 1.0, 0.10, 0.15, 0.3
HOLDS = (0.5, 1.0, 2.0, 3.0, 5.0)


def ray_cylinder(origin, ang, c, r, min_range=0.05):
    """원점 (n, 2) 에서 각도 ang (n, R) 의 레이가 원기둥 c (n, 2), 반지름 r 에 닿는 거리 (n, R), 미적중 inf."""
    d = c - origin
    along = d[:, 0:1] * torch.cos(ang) + d[:, 1:2] * torch.sin(ang)
    off2 = (d * d).sum(-1, keepdim=True) - along * along
    h = r * r - off2
    t = along - torch.sqrt(h.clamp(min=0.0))
    return torch.where((h >= 0) & (t >= min_range), t, float("inf"))


def step_scan(xy, yaw, w, rects, person, person_on, robots, robots_on, gen):
    """한 스캔: 잰 거리 (n, R), 그 점의 base 기준 각 (비뚤어짐 포함), 사람에 닿은 레이 수, 라이다 원점."""
    n = xy.shape[0]
    fwd = torch.stack((torch.cos(yaw), torch.sin(yaw)), -1)
    origin = xy + vsim.LIDAR_X * fwd
    rel = ray_angles(RAYS)
    skew = w[:, None] * SPIN_S * (torch.arange(RAYS) / RAYS - 0.5)
    ang = yaw[:, None] + rel[None]
    r = raycast_rects(origin, yaw, rects, max_range=3.0, n_rays=RAYS)
    for m in range(robots.shape[1]):
        hit = ray_cylinder(origin, ang, robots[:, m], ROBOT_R)
        r = torch.minimum(r, torch.where(robots_on[:, m, None], hit, float("inf")))
    p = torch.where(person_on[:, None], ray_cylinder(origin, ang, person, PERSON_R), float("inf"))
    on_person = torch.isfinite(p) & (p < r)
    r = torch.minimum(r, p)
    true = r
    r = r + RANGE_SIGMA_M * torch.randn((n, RAYS), generator=gen)
    r = torch.where(torch.rand((n, RAYS), generator=gen) < DROP_PROB, float("inf"), r)
    return r, rel[None] - skew, on_person.sum(1), origin, true


def straighten(rel, w_meas):
    """도는 동안 잰 점을 스캔 시각의 방향으로 편다: rel (n, R) 에 회전 속도 w_meas (n,) 로 잰 비뚤어짐을 되돌림."""
    return rel + w_meas[:, None] * SPIN_S * (torch.arange(RAYS) / RAYS - 0.5)


def survival(events):
    """Kaplan-Meier: events [(지속 시간 s, 잃었으면 True · 도중에 끝났으면 False)] → HOLDS 마다 (S, Greenwood SE)."""
    ev = sorted(events)
    out, s, var, n, i = {}, 1.0, 0.0, len(ev), 0
    marks = list(HOLDS)
    while marks:
        while i < len(ev) and ev[i][0] <= marks[0] + 1e-9:
            t = ev[i][0]
            same = [e for e in ev[i:] if abs(e[0] - t) < 1e-9]
            lost = sum(e[1] for e in same)
            at_risk = n - i
            if lost:
                s *= 1 - lost / at_risk
                if at_risk > lost:
                    var += lost / (at_risk * (at_risk - lost))
            i += len(same)
        out[marks[0]] = (round(s, 4), round(s * math.sqrt(var), 4), n - i)
        marks.pop(0)
    return out


def replay(run_dir, seed, params=None, env0=0, max_env=None):
    z = np.load(os.path.join(run_dir, "rollouts.npz"))
    pose = torch.as_tensor(z["pose"][:, env0:max_env])
    T, n = pose.shape[:2]
    pxy = torch.as_tensor(z["mover_xy"][:, env0:max_env, 0])
    pon = torch.as_tensor(z["mover_on"][:, env0:max_env, 0])
    rxy, ron = torch.as_tensor(z["robot_xy"][:, env0:max_env]), torch.as_tensor(z["robot_on"][:, env0:max_env])
    done, route, w = z["done"][:, env0:max_env], z["route"][:, env0:max_env], torch.as_tensor(z["w_body"][:, env0:max_env])
    boxes = torch.as_tensor(z["boxes"], dtype=torch.float32)
    side = z["obstacle_sizes"]
    oxy = np.nan_to_num(z["obstacle_xy"], nan=1e3, posinf=1e3, neginf=-1e3)
    obst = torch.as_tensor(np.stack([np.concatenate((oxy[:, k] - side[k] / 2, oxy[:, k] + side[k] / 2), -1)
                                     for k in range(len(side))], 1), dtype=torch.float32)  # (C, 3, 4)
    dt = float(z["dt"])
    gen = torch.Generator().manual_seed(seed)
    fol = sf.ScanFollow(n, "cpu", params)
    M = rxy.shape[2]
    cam = vision_all.VisionAll(n, 1 + M + 3, dt, "cpu", seed + vsim.SEED_OFFSET)
    cam.reset(torch.arange(n))
    step = torch.zeros(n, dtype=torch.long)
    err_pose = torch.randn((n, 3), generator=gen) * torch.tensor(POSE_SIGMA)
    w_gain = 1 + SPIN_GAIN_SIGMA * torch.randn(n, generator=gen)
    hist = torch.zeros(cam.slots, n, 3)  # 스텝별 로봇 자세 (늦은 검출을 찍힌 때의 자세로)
    kinds = torch.tensor([vsim.PERSON] + [vsim.ROBOT] * M + [vsim.CART] * 3).expand(n, -1)
    log = {k: [] for k in ("valid", "err", "verr", "cam", "rays", "dist", "new", "cam_age", "on", "camvalid")}
    ptrue_prev = pxy[0].clone()
    last_cam = torch.full((n,), -1e9, dtype=torch.float64)
    for t in range(T):
        new = torch.as_tensor(done[t - 1]) if t else torch.ones(n, dtype=torch.bool)
        if bool(new.any()):
            ids = torch.nonzero(new)[:, 0]
            fol.reset(ids)
            cam.reset(ids)
            step[ids] = 0
            last_cam[ids] = -1e9
            err_pose[ids] = torch.randn((len(ids), 3), generator=gen) * torch.tensor(POSE_SIGMA)
            w_gain[ids] = 1 + SPIN_GAIN_SIGMA * torch.randn(len(ids), generator=gen)
        xy, yaw = pose[t, :, :2], pose[t, :, 2]
        rows = torch.arange(n)
        hist[step % cam.slots, rows] = pose[t]
        rects = torch.cat((boxes.expand(n, -1, 4), obst[torch.as_tensor(route[t])]), 1)
        rng, rel, n_rays, origin, true = step_scan(xy, yaw, w[t], rects, pxy[t], pon[t], rxy[t], ron[t], gen)
        cen = torch.cat((pxy[t][:, None], rxy[t], torch.as_tensor(oxy[route[t]], dtype=torch.float32)), 1)
        half = torch.cat((torch.zeros(n, 1 + M, 2), torch.as_tensor(side, dtype=torch.float32)[None, :, None].expand(n, -1, 2) / 2), 1)
        rad = torch.cat((torch.full((n, 1), PERSON_R), torch.full((n, M), ROBOT_R), torch.zeros(n, 3)), 1)
        act = torch.cat((pon[t][:, None], ron[t], torch.as_tensor(oxy[route[t]][..., 0] < 100)), 1)
        dist, bearing, vis = vsim.candidate_truth(xy, yaw, cen, torch.zeros(n, 1 + M + 3), half, rad, act, true, cam.fov_half)
        vis = vis & (dist <= vision_all.DETECT_RANGE_M)
        got, src, on, person, dd, bb = cam.step(step, dist, bearing, vis, kinds)
        now = step.double() * dt
        if bool(got.any()):
            hp = hist[src % cam.slots, rows]
            a = hp[:, 2:3] + bb
            dxy = hp[:, None, :2] + dd[..., None] * torch.stack((torch.cos(a), torch.sin(a)), -1)
            near = torch.where(on, dd, float("inf")).argsort(1)  # 가까운 순서 (참 물체 번호가 새지 않게)
            fol.labels(src.double() * dt, dxy.gather(1, near[..., None].expand(-1, -1, 2)), person.gather(1, near), on.gather(1, near))
            last_cam = torch.where((on[:, 0] & person[:, 0]), src.double() * dt, last_cam)
        if t % SCAN_EVERY == 0:
            ang = yaw[:, None] + straighten(rel, w[t] * w_gain)
            rr = torch.where(torch.isfinite(rng), rng, 1e6)
            pts = origin[:, None] + rr[..., None] * torch.stack((torch.cos(ang), torch.sin(ang)), -1)
            # 로봇이 믿는 map 틀: 자세 오차만큼 돌리고 옮긴 점
            c, s = torch.cos(err_pose[:, 2:3]), torch.sin(err_pose[:, 2:3])
            q = pts - xy[:, None]
            mpts = xy[:, None] + err_pose[:, None, :2] + torch.stack((c * q[..., 0] - s * q[..., 1], s * q[..., 0] + c * q[..., 1]), -1)
            lag = max(t - ROBOT_LAG_STEPS, 0)
            ok = sf.unexplained(rng, mpts, boxes, rxy[lag], ron[lag], fol.p)
            near, good = sf.cluster_points(rng, pts, ok, fol.p)
            fol.scan(now, near, good)
        est, vel, valid, cam_age = fol.state(now)
        u = xy - pxy[t]
        surf = pxy[t] + PERSON_R * u / u.norm(dim=-1, keepdim=True).clamp(min=1e-6)
        pv_true = torch.where(new[:, None], 0.0, (pxy[t] - ptrue_prev) / dt)
        ptrue_prev = pxy[t].clone()
        log["valid"].append(valid.numpy())
        log["err"].append((est - surf).norm(dim=-1).numpy())
        log["verr"].append((vel - pv_true).norm(dim=-1).numpy())
        log["cam"].append(vis[:, 0].numpy())
        log["rays"].append(n_rays.numpy())
        log["dist"].append(dist[:, 0].numpy())
        log["new"].append(new.numpy())
        log["cam_age"].append(cam_age.numpy())
        log["on"].append(pon[t].numpy())
        log["camvalid"].append((now - last_cam <= 0.5 + 1e-6).numpy())  # 라이다로 잇지 않으면 0.5 s 뒤 버려진다
        step += 1
    out = {k: np.stack(v) for k, v in log.items()}
    out["dt"] = dt
    return out


def score(g):
    """화면 밖 구간마다 추적이 이어진 시간과, 화면 밖 시간 가운데 맞게 쓸 수 있던 비율."""
    dt, (T, n) = g["dt"], g["valid"].shape
    seen_ray = g["rays"] >= 2
    off = g["on"] & ~g["cam"] & seen_ray & (g["dist"] <= NEAR_M)
    events, share, wrong_run = [], [], round(WRONG_S / dt)
    ends = {"camera": 0, "hidden": 0, "far": 0, "episode": 0, "lost": 0, "wrong": 0}
    for e in range(n):
        t = 1
        while t < T:
            # 시작: 직전 스텝에 카메라가 봤고 추적이 맞았는데, 이제 화면 밖
            if not (off[t, e] and g["cam"][t - 1, e] and not g["new"][t, e] and g["valid"][t - 1, e] and g["err"][t - 1, e] <= WRONG_M):
                t += 1
                continue
            t0, bad, hid, good, total, why = t, 0, 0, 0, 0, None
            while why is None:
                total += off[t, e]
                good += off[t, e] and g["valid"][t, e] and g["err"][t, e] <= OK_M
                bad = bad + 1 if (g["valid"][t, e] and g["err"][t, e] > WRONG_M) else 0
                hid = 0 if seen_ray[t, e] else hid + 1
                if not g["valid"][t, e]:
                    why = "hidden" if hid else "lost"  # 진열대 뒤로 숨어 라이다도 못 본 것은 잃음으로 세지 않는다
                elif bad >= wrong_run:
                    why = "wrong"
                elif t + 1 >= T or g["new"][t + 1, e]:
                    why = "episode"
                elif g["cam"][t, e]:
                    why = "camera"
                elif g["dist"][t, e] > NEAR_M + 0.3:
                    why = "far"
                else:
                    t += 1
            ends[why] += 1
            events.append((round((t - t0) * dt, 3), why in ("lost", "wrong")))
            share.append((good, total))
            t += 1
    # 시간 비율: 한 번이라도 카메라가 사람이라고 알린 뒤의 화면 밖 스텝
    known = off & (g["cam_age"] < 1e6) | (off & g["camvalid"])
    ep = np.cumsum(g["new"], 0) * n + np.arange(n)
    ids, inv = np.unique(ep[known], return_inverse=True)

    def rate(mask):
        num = np.bincount(inv, weights=mask[known], minlength=len(ids))
        den = np.bincount(inv, minlength=len(ids))
        p = num.sum() / max(den.sum(), 1)
        se = math.sqrt(((num - p * den) ** 2).sum()) / max(den.sum(), 1)
        return round(float(p), 4), round(float(se), 4)

    good_ = g["valid"] & (g["err"] <= OK_M)
    v_ok = known & good_
    false_ = g["valid"] & (~g["on"] | (g["err"] > WRONG_M))
    return {
        "events": len(events), "ends": ends, "hold": {str(k): v for k, v in survival(events).items()},
        "off_s": round(float(known.sum() * dt), 1), "episodes_with_off": len(ids),
        "ok_share": rate(good_), "wrong_share": rate(g["valid"] & (g["err"] > WRONG_M)),
        "camera_only_share": rate(g["camvalid"]),
        "err_m_p50_p90": [round(float(x), 3) for x in np.percentile(g["err"][v_ok], (50, 90))] if v_ok.any() else None,
        "vel_err_p50_p90": [round(float(x), 3) for x in np.percentile(g["verr"][v_ok], (50, 90))] if v_ok.any() else None,
        "false_share_all_time": round(float(false_.mean()), 4),
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--env0", type=int, default=0, help="이 env 부터")
    ap.add_argument("--max_env", type=int, default=None, help="이 env 앞까지")
    ap.add_argument("--pool", action="store_true", help="기록들을 합쳐 한 번에 채점")
    ap.add_argument("--out", default="")
    a = ap.parse_args()
    out = {}
    if a.pool:
        gs = [replay(r, a.seed, env0=a.env0, max_env=a.max_env) for r in a.runs]
        out["pooled"] = score({k: v if k == "dt" else np.concatenate([g[k] for g in gs], 1) for k, v in gs[0].items()})
        print(a.runs, json.dumps(out["pooled"]), flush=True)
    for r in () if a.pool else a.runs:
        out[os.path.basename(os.path.normpath(r))] = s = score(replay(r, a.seed, env0=a.env0, max_env=a.max_env))
        print(r, json.dumps(s), flush=True)
    if a.out:
        with open(a.out, "w", encoding="utf-8") as f:
            json.dump(out, f, indent=1)


if __name__ == "__main__":
    main()
