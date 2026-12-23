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
    """Kaplan-Meier: events [(지속 시간 s, 잃었으면 True · 도중에 끝났으면 False, 묶음)] → HOLDS 마다 (S, 표준오차, 남은 수).
    표준오차는 묶음 (판) 을 통째로 다시 뽑는 부트스트랩 200번 (한 판의 여러 구간은 서로 닮았다). 묶음이 없으면
    구간마다 뽑는다. 그 시간까지 지켜본 구간이 없으면 None."""
    dur = np.array([e[0] for e in events], float)
    lost = np.array([e[1] for e in events], bool)
    group = np.array([e[2] if len(e) > 2 else i for i, e in enumerate(events)])
    if not len(dur):
        return dict.fromkeys(HOLDS)
    names, g = np.unique(group, return_inverse=True)

    def curve(weight):
        out = []
        for h in HOLDS:
            s = 1.0
            for t in np.unique(dur[lost & (dur <= h + 1e-9)]):
                risk = weight[dur >= t - 1e-9].sum()
                if risk > 0:
                    s *= 1 - weight[lost & (np.abs(dur - t) < 1e-9)].sum() / risk
            out.append(s)
        return np.array(out)

    s = curve(np.ones(len(dur)))
    rng = np.random.default_rng(0)
    boot = np.stack([curve(np.bincount(rng.integers(0, len(names), len(names)), minlength=len(names))[g].astype(float)) for _ in range(200)])
    left = [(dur >= h - 1e-9).sum() for h in HOLDS]
    return {h: (round(float(s[i]), 4), round(float(boot[:, i].std()), 4), int(left[i])) if left[i] else None for i, h in enumerate(HOLDS)}


def replay(run_dir, seed, params=None, env0=0, max_env=None, still=False, robot_err=0.0):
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
    lo, hi = boxes[:, :2].amin(0).tolist(), boxes[:, 2:].amax(0).tolist()
    fol = sf.ScanFollow(n, "cpu", params, sf.StillMap(n, (*lo, *hi), "cpu") if still else None)
    M = rxy.shape[2]
    cam = vision_all.VisionAll(n, 1 + M + 3, dt, "cpu", seed + vsim.SEED_OFFSET)
    cam.reset(torch.arange(n))
    step = torch.zeros(n, dtype=torch.long)
    err_pose = torch.randn((n, 3), generator=gen) * torch.tensor(POSE_SIGMA)
    w_gain = 1 + SPIN_GAIN_SIGMA * torch.randn(n, generator=gen)
    egen = torch.Generator().manual_seed(seed + 1)  # 다른 로봇의 위치 추정 오차 (다른 잡음의 순서를 바꾸지 않게 따로)
    err_rob = torch.randn((n, rxy.shape[2], 2), generator=egen) * POSE_SIGMA[0] * robot_err
    hist = torch.zeros(cam.slots, n, 3)  # 스텝별 로봇 자세 (늦은 검출을 찍힌 때의 자세로)
    kinds = torch.tensor([vsim.PERSON] + [vsim.ROBOT] * M + [vsim.CART] * 3).expand(n, -1)
    log = {k: [] for k in ("valid", "err", "verr", "cam", "rays", "dist", "new", "ever", "on", "camvalid")}
    ptrue_prev = pxy[0].clone()
    last_cam = torch.full((n,), -1e9, dtype=torch.float64)
    ever = torch.zeros(n, dtype=torch.bool)  # 이 판에서 카메라가 사람을 사람이라고 알린 적이 있음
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
            err_rob[ids] = torch.randn((len(ids), rxy.shape[2], 2), generator=egen) * POSE_SIGMA[0] * robot_err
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
            ok = sf.unexplained(rng, mpts, boxes, rxy[lag] + err_rob, ron[lag], fol.p)
            ok = fol.moving_only(pts, ok, rng, origin, yaw)
            near, good = sf.cluster_points(rng, pts, ok, fol.p)
            fol.scan(now, near, good)
        est, vel, valid, _ = fol.state(now)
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
        ever = (ever & ~new) | (on[:, 0] & person[:, 0])
        log["ever"].append(ever.numpy())
        log["on"].append(pon[t].numpy())
        log["camvalid"].append((now - last_cam <= 0.5 + 1e-6).numpy())  # 라이다로 잇지 않으면 0.5 s 뒤 버려진다
        step += 1
    out = {k: np.stack(v) for k, v in log.items()}
    out["dt"] = dt
    return out


def off_screen(g):
    """화면 밖이지만 라이다로는 보이고 NEAR_M 안인 스텝 (T, n)."""
    return g["on"] & ~g["cam"] & (g["rays"] >= 2) & (g["dist"] <= NEAR_M)


def episode_ids(g):
    n = g["new"].shape[1]
    return np.cumsum(g["new"], 0) * n + np.arange(n)


def events_of(g):
    """화면 밖 구간 [(시간 s, 잃었는지, 판 번호, 끝난 까닭)]. 카메라가 보고 있고 추적이 맞던 사람이 시야를 벗어난 때부터.
    라이다로도 안 보이거나 NEAR_M 밖이면 그때 도중에 끝난 것으로 친다."""
    dt, (T, n) = g["dt"], g["valid"].shape
    off, ep = off_screen(g), episode_ids(g)
    out, wrong_run = [], round(WRONG_S / dt)
    for e in range(n):
        t = 1
        while t < T:
            if not (off[t, e] and g["cam"][t - 1, e] and not g["new"][t, e] and g["valid"][t - 1, e] and g["err"][t - 1, e] <= WRONG_M):
                t += 1
                continue
            t0, bad, why = t, 0, None
            while why is None:
                if t >= T or g["new"][t, e]:
                    why = "episode"
                elif g["cam"][t, e]:
                    why = "camera"
                elif not off[t, e]:
                    why = "hidden" if g["dist"][t, e] <= NEAR_M else "far"
                elif not g["valid"][t, e]:
                    why = "lost"
                else:
                    bad = bad + 1 if g["err"][t, e] > WRONG_M else 0
                    if bad >= wrong_run:
                        why = "wrong"
                    else:
                        t += 1
            out.append((round((t - t0) * dt, 3), why in ("lost", "wrong"), int(ep[t0, e]), why))
            t += 1
    return out


def score(g):
    """화면 밖 구간마다 추적이 이어진 시간과, 화면 밖 시간 가운데 맞게 쓸 수 있던 비율. 추적을 잃은 뒤의 시간도 센다."""
    dt, events = g["dt"], events_of(g)
    ends = {k: sum(e[3] == k for e in events) for k in ("camera", "hidden", "far", "episode", "lost", "wrong")}
    known = off_screen(g) & g["ever"]  # 이 판에서 카메라가 사람이라고 한 번이라도 알린 뒤의 화면 밖 스텝
    ids, inv = np.unique(episode_ids(g)[known], return_inverse=True)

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
    ap.add_argument("--still", action="store_true", help="가만히 있던 것의 자리를 외워 추적할 덩어리에서 뺀다 (StillMap)")
    ap.add_argument("--robot_err", type=float, default=0.0, help="다른 로봇이 알린 자리의 오차, POSE_SIGMA 의 배수 (1 = σ 2 cm)")
    ap.add_argument("--pool", action="store_true", help="기록들을 합쳐 한 번에 채점")
    ap.add_argument("--out", default="")
    a = ap.parse_args()
    out = {}
    if a.pool:
        gs = [replay(r, a.seed, env0=a.env0, max_env=a.max_env, still=a.still, robot_err=a.robot_err) for r in a.runs]
        out["pooled"] = score({k: v if k == "dt" else np.concatenate([g[k] for g in gs], 1) for k, v in gs[0].items()})
        print(a.runs, json.dumps(out["pooled"]), flush=True)
    for r in () if a.pool else a.runs:
        out[os.path.basename(os.path.normpath(r))] = s = score(replay(r, a.seed, env0=a.env0, max_env=a.max_env, still=a.still, robot_err=a.robot_err))
        print(r, json.dumps(s), flush=True)
    if a.out:
        with open(a.out, "w", encoding="utf-8") as f:
            json.dump(out, f, indent=1)


if __name__ == "__main__":
    main()
