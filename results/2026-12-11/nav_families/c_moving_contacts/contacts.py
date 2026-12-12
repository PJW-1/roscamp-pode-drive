"""c_moving 판의 접촉 사건을 하나씩 풀어 적는다(기록만, Gazebo 안 씀).

판 기록(legs JSON)의 truth · movers · cmd에서, report.py와 같은 몸(local costmap 발자국)과
같은 문턱(scenarios.yaml collision_m 0.005 m)으로 접촉에 들어간 순간을 찾는다.
사건마다: 닿은 대역(person · cart · 진열대), 그때 로봇 자리 · 속도 · 명령, 그 전 0.5 s 동안 섰는지,
대역의 움직임 방향, 대역이 로봇 몸의 어느 쪽(앞 · 옆 · 뒤)에 있었는지, 거리를 줄인 쪽이 누구인지.

사용(WSL): python3 contacts.py <legs 폴더> [--csv out.csv]
"""
from __future__ import annotations

import argparse
import csv
import glob
import json
import math
import sys
from bisect import bisect_left, bisect_right
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]
sys.path.insert(0, str(ROOT / "tools" / "nav_bench"))
import metrics as mt  # noqa: E402
import movers as mv  # noqa: E402

CONFIG = ROOT / "tools" / "nav_bench" / "scenarios.yaml"
STOP_V = 0.01  # m/s. 이보다 느리면 섰다고 본다
STOP_LOOKBACK_S = 0.5  # 접촉 전 이 시간 동안 이웃한 참 자세 사이 속도가 모두 STOP_V 아래면 "서 있던 로봇"
VEL_DT = 0.2  # s. 속도는 접촉 직전 이만큼의 참 자세 차로 구한다(접촉 뒤 자료는 쓰지 않는다)


def nearest(times, t):
    return min(max(bisect_left(times, t), 0), len(times) - 1)


def at_or_before(times, t):
    """times[k] <= t인 가장 큰 k(없으면 0)."""
    return max(bisect_right(times, t) - 1, 0)


def at_or_after(times, t):
    """times[k] >= t인 가장 작은 k(없으면 마지막)."""
    return min(bisect_left(times, t), len(times) - 1)


def velocity(track, times, t):
    """track: [(t, x, y, ...)]. [t - VEL_DT, t] 안의 첫 표본과 마지막 표본 사이 평균 속도 벡터.
    창 밖 표본(t 뒤, t - VEL_DT 앞)은 쓰지 않는다. 창 안에 표본이 둘 없으면 0."""
    a, b = at_or_after(times, t - VEL_DT), at_or_before(times, t)
    if a >= b:
        return 0.0, 0.0
    dt = track[b][0] - track[a][0]
    if dt <= 0:
        return 0.0, 0.0
    return (track[b][1] - track[a][1]) / dt, (track[b][2] - track[a][2]) / dt


def side_of(rx, ry, ryaw, ox, oy):
    """로봇 몸 기준으로 대역 중심이 어느 쪽인가: 앞(±45°) · 왼 · 오른 · 뒤."""
    ang = math.degrees(math.atan2(oy - ry, ox - rx) - ryaw)
    ang = (ang + 180) % 360 - 180
    if -45 <= ang <= 45:
        return "앞", ang
    if 45 < ang < 135:
        return "왼", ang
    if -135 < ang < -45:
        return "오른", ang
    return "뒤", ang


def events(rec, cfg, body, statics):
    """접촉(거리 ≤ collision_m)에 들어간 순간마다 사건 하나."""
    names = rec.get("movers_names", [])
    mlist = [cfg["movers"][n] for n in names]
    truth = rec["truth"]
    mtrack = rec["movers"]
    mtimes = [m[0] for m in mtrack]
    ttimes = [p[0] for p in truth]
    ctimes = [c[0] for c in rec["cmd"]]
    lim = cfg["collision_m"]
    out, inside = [], False
    for i, (t, x, y, yaw) in enumerate(truth):
        shape = mv.to_world(body, x, y, yaw)
        cand = [(min((mv.poly_dist(shape, r) for r in statics), default=math.inf), "진열대 · 벽", None)]
        if mlist and mtrack:
            k = nearest(mtimes, t)  # 접촉 찾기는 metrics.body_clearance와 같은 표본 고르기(본 표와 같은 사건)
            for n, m, pose in zip(names, mlist, mtrack[k][1:], strict=False):
                cand.append((mv.poly_dist(shape, mv.mover_shape(m, tuple(pose))), n, (m, pose)))
        d, who, info = min(cand, key=lambda c: c[0])
        if d <= lim and not inside:
            rvx, rvy = velocity(truth, ttimes, t)
            rspeed = math.hypot(rvx, rvy)
            prior = max_speed_before(truth, ttimes, i)
            c = rec["cmd"][at_or_before(ctimes, t)] if ctimes else [t, None, None]  # 접촉 때까지 마지막 명령
            ev = {"t_leg": round(t - rec["t_start"], 2), "who": who, "d_m": round(d, 4),
                  "robot_x": round(x, 3), "robot_y": round(y, 3), "robot_yaw_deg": round(math.degrees(yaw), 1),
                  "robot_speed": round(rspeed, 3), "robot_max_speed_prev_0.5s": round(prior, 3),
                  "robot_stopped": prior < STOP_V, "cmd_vx": c[1], "cmd_wz": c[2]}
            if info is not None:
                m, _ = info
                pose = mover_pose_before(mtrack, mtimes, names.index(who), t)
                trk = [(mm[0], *mm[1 + names.index(who)]) for mm in mtrack]
                ovx, ovy = velocity(trk, mtimes, t)
                side, ang = side_of(x, y, yaw, pose[0], pose[1])
                # 거리를 줄인 쪽: 로봇 → 대역 방향 단위 벡터에 두 속도를 사영
                ux, uy = pose[0] - x, pose[1] - y
                n = math.hypot(ux, uy) or 1.0
                ux, uy = ux / n, uy / n
                robot_close = rvx * ux + rvy * uy  # 로봇이 대역 쪽으로 다가간 속도
                mover_close = -(ovx * ux + ovy * uy)  # 대역이 로봇 쪽으로 다가온 속도
                ev.update({"mover_x": round(pose[0], 3), "mover_y": round(pose[1], 3),
                           "mover_vx": round(ovx, 3), "mover_vy": round(ovy, 3),
                           "mover_dir": direction(ovx, ovy),
                           "side": side, "bearing_deg": round(ang, 1),
                           "robot_closing": round(robot_close, 3), "mover_closing": round(mover_close, 3),
                           "closer": closer(robot_close, mover_close)})
            out.append(ev)
        inside = d <= lim
    return out


def mover_pose_before(mtrack, mtimes, idx, t):
    """대역 idx의 t 이하 마지막 자세(다가간 방향 · 쪽은 접촉 뒤 자세로 구하지 않는다)."""
    return tuple(mtrack[at_or_before(mtimes, t)][1 + idx])


def max_speed_before(truth, ttimes, i):
    """접촉 표본 i와 그 전 STOP_LOOKBACK_S 창 안의 이웃한 참 자세 사이 속도의 최댓값(창 밖 자료는 쓰지 않는다)."""
    j0 = at_or_after(ttimes, truth[i][0] - STOP_LOOKBACK_S)
    best = 0.0
    for j in range(j0 + 1, i + 1):
        dt = truth[j][0] - truth[j - 1][0]
        if dt > 0:
            best = max(best, math.dist(truth[j][1:3], truth[j - 1][1:3]) / dt)
    return best


def direction(vx, vy):
    if math.hypot(vx, vy) < 0.005:
        return "섬"
    if abs(vy) >= abs(vx):
        return "북쪽으로" if vy > 0 else "남쪽으로"
    return "동쪽으로" if vx > 0 else "서쪽으로"


def closer(robot_close, mover_close):
    r, m = max(robot_close, 0.0), max(mover_close, 0.0)
    if r < 0.005 and m < 0.005:
        return "둘 다 거의 안 다가감"
    if r < 0.005:
        return "대역이 다가옴"
    if m < 0.005:
        return "로봇이 다가감"
    return "로봇 쪽이 더 다가감" if r > m else "대역 쪽이 더 다가감"


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("legs", type=Path)
    ap.add_argument("--csv", type=Path)
    a = ap.parse_args()
    cfg = mv.load(CONFIG)
    body, statics = mt.footprint(), mt.arena_rects()
    rows = []
    for f in sorted(glob.glob(str(a.legs / "c_moving_*.json"))):
        rec = json.loads(Path(f).read_text(encoding="utf-8"))
        evs = events(rec, cfg, body, statics)
        base = {"controller": rec["controller"], "repeat": rec["repeat"], "status": rec["status"]}
        if not evs:
            rows.append({**base, "who": "(접촉 없음)"})
        for e in evs:
            rows.append({**base, **e})
    keys = []
    for r in rows:
        for k in r:
            if k not in keys:
                keys.append(k)
    w = csv.DictWriter(open(a.csv, "w", newline="", encoding="utf-8") if a.csv else sys.stdout, fieldnames=keys)
    w.writeheader()
    w.writerows(rows)


if __name__ == "__main__":
    main()
