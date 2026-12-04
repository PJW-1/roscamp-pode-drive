"""goal 0.25 m 안 MPPI 갱신을 numpy로 다시 짜서, 잡음을 고정할 때(regenerate_noises: false)와
매 주기 새로 뽑을 때 목표 앞 멈춤이 나는지 본다. Nav2 바이너리가 아니라 모형이다(기록 아님).
  python3 mppi_goal_model.py --world <arena_v7.sdf> [--seeds 20] [--cost] [--states <stall_table json>] [--out <json>]
- 옮긴 것(nav2 1.3.13 소스): noise_generator(고정 잡음), optimizer(가속 제한 predict, 적분, 갱신 · softmax · gamma,
  clip, Savitzky-Golay, offset 1 명령, shift), GoalCritic · GoalAngleCritic · ConstraintCritic.
- CostCritic(--cost): costmap 대신 월드 상자까지의 연속 거리로 비용을 매긴다(내접 0.040 m, 반지름 0.15, 계수 3.0,
  외접 비용 이상이면 발자국 둘레 점이 상자 안(칸 반 0.0125 m 여유)이면 충돌). goal 0.3 m 안이면 253 이상만 더한다.
- 뺀 것: goal 0.25 m 밖에서 켜지는 경로 critic(그래서 0.25 m 안에서만 시작한다), RotationShim · DelayCompShim, 라이다 잡음.
- 로봇: 명령 → 한 주기 늦춤 + 1차 지연(v 0.065, w 0.072 s), 시뮬 cmd_response 값에 가깝게.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from e3_stall_table import FOOT, world_boxes  # noqa: E402

# FollowPathMPPI_G 값(mppi_0b6.yaml)
B, T, DT = 500, 56, 0.05
VX_STD, WZ_STD, TEMP, GAMMA = 0.2, 0.4, 0.3, 0.015
VX_MIN, VX_MAX, WZ_MAX, AX_MAX, AX_MIN, AZ_MAX = -0.05, 0.12, 1.0, 2.0, -2.0, 2.0
W_GOAL, TH_GOAL, W_GANG, TH_GANG, W_CONS = 5.0, 0.5, 3.0, 0.25, 4.0
W_COST, CRIT, NEAR_GOAL, STEP = 1.0 / 254.0, 300.0, 0.3, 2
INSCR, INFL, FACTOR, CIRC = 0.040, 0.15, 3.0, 0.0845
XY_TOL, YAW_TOL = 0.05, 0.12  # general_goal_checker
XY_ONLY = False  # 참이면 0.05 m 안에 들면 도착(끝 방향은 RotationShim rotate_to_goal_heading이 맞춘다고 봄)
SG = np.array([-21, 14, 39, 54, 59, 54, 39, 14, -21], float) / 231.0
CIRC_COST = 252.0 * math.exp(-FACTOR * (CIRC - INSCR))


def wrap(a):
    return np.arctan2(np.sin(a), np.cos(a))


def foot_perim(step=0.01):
    out = []
    for (ax, ay), (bx, by) in zip(FOOT, FOOT[1:] + FOOT[:1]):
        n = max(1, int(math.hypot(bx - ax, by - ay) / step))
        out += [(ax + (bx - ax) * k / n, ay + (by - ay) * k / n) for k in range(n)]
    return np.array(out)


PERIM = foot_perim()


def obst_dist(x, y, boxes):
    d = np.full(np.shape(x), 1e9)
    for _, cx, cy, hx, hy in boxes:
        d = np.minimum(d, np.hypot(np.maximum(np.abs(x - cx) - hx, 0), np.maximum(np.abs(y - cy) - hy, 0)))
    return d


def cost_critic(tx, ty, tyaw, near_goal, boxes):
    """CostCritic 근사. 충돌 궤적은 1e6."""
    px, py, pth = tx[:, ::STEP], ty[:, ::STEP], tyaw[:, ::STEP]
    d = obst_dist(px, py, boxes)
    c = np.where(d <= 0, 254.0, np.where(d <= INSCR, 253.0,
                 np.where(d < INFL, 252.0 * np.exp(-FACTOR * (d - INSCR)), 0.0)))
    coll = np.zeros(px.shape, bool)
    chk = c >= CIRC_COST
    if chk.any():
        ii, jj = np.nonzero(chk)
        cs, sn = np.cos(pth[ii, jj])[:, None], np.sin(pth[ii, jj])[:, None]
        fx = px[ii, jj][:, None] + cs * PERIM[:, 0] - sn * PERIM[:, 1]
        fy = py[ii, jj][:, None] + sn * PERIM[:, 0] + cs * PERIM[:, 1]
        coll[ii, jj] = (obst_dist(fx, fy, boxes) <= 0.0125).any(1)
    coll |= c >= 254.0
    # 첫 충돌 점에서 끊는다
    first = np.where(coll.any(1), coll.argmax(1), px.shape[1])
    keep = np.arange(px.shape[1])[None, :] < first[:, None]
    add = np.where(c >= 253.0, CRIT, 0.0 if near_goal else c) * keep
    out = add.sum(1)
    out[coll.any(1)] = 1e6
    return out * W_COST / px.shape[1]


class Mppi:
    def __init__(self, rng, regen):
        self.rng, self.regen = rng, regen
        self.u = np.zeros((2, T))  # vx, wz
        self.hist = np.zeros((4, 2))
        self.draw()

    def draw(self):
        self.nv = self.rng.normal(0, VX_STD, (B, T))
        self.nw = self.rng.normal(0, WZ_STD, (B, T))

    def step(self, pose, speed, goal, boxes):
        x0, y0, th0 = pose
        cvx = self.u[0] + self.nv
        cwz = self.u[1] + self.nw
        if self.regen:
            self.draw()
        # predict: 가속 제한(속도 한계는 critic이 맡음)
        vx = np.empty((B, T)); wz = np.empty((B, T))
        vx[:, 0], wz[:, 0] = speed
        dv, dvn, dw = DT * AX_MAX, DT * AX_MIN, DT * AZ_MAX
        for j in range(1, T):
            last = vx[:, j - 1]
            lo = np.where(last > 0, last + dvn, last - dv)
            hi = np.where(last > 0, last + dv, last - dvn)
            cvx[:, j - 1] = np.clip(cvx[:, j - 1], lo, hi)
            vx[:, j] = cvx[:, j - 1]
            cwz[:, j - 1] = np.clip(cwz[:, j - 1], wz[:, j - 1] - dw, wz[:, j - 1] + dw)
            wz[:, j] = cwz[:, j - 1]
        yaw = np.cumsum(wz * DT, 1) + th0
        c = np.roll(np.cos(yaw), 1, 1); s = np.roll(np.sin(yaw), 1, 1)
        c[:, 0], s[:, 0] = math.cos(th0), math.sin(th0)
        tx = x0 + np.cumsum(vx * c * DT, 1)
        ty = y0 + np.cumsum(vx * s * DT, 1)
        d = math.hypot(goal[0] - x0, goal[1] - y0)
        cost = np.zeros(B)
        cost += W_CONS * np.sum((np.maximum(vx - VX_MAX, 0) + np.maximum(VX_MIN - vx, 0)) * DT, 1)
        if boxes:
            cost += cost_critic(tx, ty, yaw, d < NEAR_GOAL, boxes)
        if d < TH_GOAL:
            cost += W_GOAL * np.mean(np.hypot(tx - goal[0], ty - goal[1]), 1)
        if d < TH_GANG:
            cost += W_GANG * np.mean(np.abs(wrap(yaw - goal[2])), 1)
        cost += GAMMA / VX_STD ** 2 * np.sum(self.u[0] * (cvx - self.u[0]), 1)
        cost += GAMMA / WZ_STD ** 2 * np.sum(self.u[1] * (cwz - self.u[1]), 1)
        w = np.exp(-(cost - cost.min()) / TEMP); w /= w.sum()
        self.u[0] = np.clip(w @ cvx, VX_MIN, VX_MAX)
        self.u[1] = np.clip(w @ cwz, -WZ_MAX, WZ_MAX)
        # Savitzky-Golay (utils.hpp)
        for a in range(2):
            init = self.u[a].copy()
            pts = list(self.hist[:, a]) + list(init[:5])
            n = T - 1
            for idx in range(n):
                self.u[a, idx] = float(np.dot(SG, pts))
                nxt = init[idx + 5] if idx + 5 < n else init[n]
                pts = pts[1:] + [nxt]
        self.hist = np.vstack([self.hist[1:], self.u[:, 1]])
        cmd = (float(self.u[0, 1]), float(self.u[1, 1]))
        self.u = np.roll(self.u, -1, 1); self.u[:, -1] = self.u[:, -2]
        return cmd


def run(seed, regen, start, goal, v0, w0=0.0, boxes=(), secs=15.0):
    """시작 자세 · 속도에서 secs 동안 돌려 도착 시각, 0.05 m 안 10 s 멈춤 여부, 마지막 명령을 낸다."""
    rng = np.random.default_rng(seed)
    m = Mppi(rng, regen)
    m.u[0, :], m.u[1, :] = v0, w0
    x, y, th = start
    v, w = v0, w0
    q = [(v0, w0)]
    track, cmds = [], []
    for k in range(int(secs / DT)):
        cmd = m.step((x, y, th), (v, w), goal, list(boxes))
        cmds.append(cmd)
        q.append(cmd); dv_cmd, dw_cmd = q.pop(0)
        v += (dv_cmd - v) * DT / (0.065 + DT)
        w += (dw_cmd - w) * DT / (0.072 + DT)
        x += v * math.cos(th) * DT; y += v * math.sin(th) * DT; th += w * DT
        track.append((k * DT, x, y, th))
        if math.hypot(x - goal[0], y - goal[1]) < XY_TOL and (XY_ONLY or abs(wrap(th - goal[2])) < YAW_TOL):
            return {"arrived_s": round((k + 1) * DT, 2), "stall": False}
    stall = False
    for i in range(len(track)):
        j = i
        while j + 1 < len(track) and math.hypot(track[j + 1][1] - track[i][1], track[j + 1][2] - track[i][2]) < 0.05:
            j += 1
        if track[j][0] - track[i][0] >= 10.0:
            stall = True
            break
    end = track[-1]
    return {"arrived_s": None, "stall": stall, "end_goal_m": round(math.hypot(end[1] - goal[0], end[2] - goal[1]), 3),
            "end_yaw_err": round(float(wrap(end[3] - goal[2])), 3),
            "last_cmd_v": round(cmds[-1][0], 5), "last_cmd_w": round(cmds[-1][1], 5)}


def summarize(key, res):
    arr = [r["arrived_s"] for r in res if r["arrived_s"] is not None]
    c = {"n": len(res), "arrived": len(arr), "stall10": sum(r["stall"] for r in res),
         "arrive_s_median": float(np.median(arr)) if arr else None, "arrive_s_max": max(arr) if arr else None,
         "not_arrived": [dict(seed=i, **r) for i, r in enumerate(res) if r["arrived_s"] is None]}
    print(f"{key}: 도착 {c['arrived']}/{c['n']}, 10 s 멈춤 {c['stall10']}, 도착 시각 가운데 {c['arrive_s_median']}"
          f" · 최대 {c['arrive_s_max']} s", flush=True)
    for r in c["not_arrived"][:3]:
        print("   못 닿음", r, flush=True)
    return c


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--world", required=True)
    ap.add_argument("--seeds", type=int, default=20)
    ap.add_argument("--cost", action="store_true")
    ap.add_argument("--states", default="")
    ap.add_argument("--ok_n", type=int, default=6)
    ap.add_argument("--gang_th", type=float, default=0.25, help="GoalAngleCritic threshold_to_consider")
    ap.add_argument("--regen_only", action="store_true")
    ap.add_argument("--xy_only", action="store_true", help="0.05 m 안이면 도착으로 봄")
    ap.add_argument("--out", default="")
    a = ap.parse_args()
    globals()["TH_GANG"] = a.gang_th
    globals()["XY_ONLY"] = a.xy_only
    boxes = world_boxes(a.world) if a.cost else []
    gyaw = math.radians(-39.5597)
    goal = (0.64, 0.24, gyaw)
    cases = {}
    if not a.states:
        # 앞 멈춤 꼴: 목표가 정면 0.20 m에서 0.06 m/s로 다가옴 / 정면 0.085 m에서 선 채 / 옆 7 cm(12-02 실물 꼴)
        for name, along, lat, v0 in [("ahead_020_v006", 0.20, 0.0, 0.06), ("ahead_0085_v0", 0.085, 0.0, 0.0),
                                     ("side_007_v0", 0.0, 0.07, 0.0)]:
            sx = goal[0] - along * math.cos(gyaw) + lat * math.sin(gyaw)
            sy = goal[1] - along * math.sin(gyaw) - lat * math.cos(gyaw)
            for regen in ((True,) if a.regen_only else (False, True)):
                key = f"{name}_{'regen' if regen else 'fixed'}"
                cases[key] = summarize(key, [run(sd, regen, (sx, sy, gyaw), goal, v0, 0.0, boxes)
                                             for sd in range(a.seeds)])
    else:
        # 기록된 구간이 goal 0.25 m에 처음 든 자세 · 명령에서 시작(oe3 to_e3, 멈춘 구간 전부 + 안 멈춘 구간 앞 ok_n개)
        rows = [r for r in json.loads(Path(a.states).read_text())
                if r["scenario"] == "oe3" and r["leg"] == "to_e3" and "at025_xyyaw" in r and "N0" not in r["controller"]]
        pick = [r for r in rows if r["stall"]] + [r for r in rows if not r["stall"]][:a.ok_n]
        for r in pick:
            for regen in (False, True):
                key = f"{r['cell']}_{r['controller']}_{r['repeat']}_{'stall' if r['stall'] else 'ok'}_" \
                      f"{'regen' if regen else 'fixed'}"
                v0, w0 = r["at025_cmd"]
                cases[key] = summarize(key, [run(sd, regen, tuple(r["at025_xyyaw"]), tuple(r["goal_xyyaw"]), v0, w0,
                                                 boxes) for sd in range(a.seeds)])
    if a.out:
        Path(a.out).write_text(json.dumps(cases, indent=1, ensure_ascii=False))


if __name__ == "__main__":
    main()
