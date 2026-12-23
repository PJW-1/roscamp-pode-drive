#!/usr/bin/env python3
"""기록만(summary.md 15절): 후보 A에서 남지 않은 기준 정당한 멈춤마다 까닭을 본다.

    python3 lost_stops.py <bag 폴더(c1b · c2c)> <bag 폴더(c3)> <지도 yaml> <출력 json>

- 로봇마다 스캔 입력을 한 번 모으고(돌아오지 않은 빔 = nan, replay_closing의 CG_DROP_NO_RETURN=1 레이), 같은 입력으로
  기준 guard(nan -> 2.0 m, 재생 기준 판과 같은 레이)와 A guard(keep_nan)를 나란히 돌린다. 두 guard의 걸림 수가 per_bag ·
  per_bag_A json과 같은지 먼저 본다.
- 1: 기준 첫 걸림(사건 t0)의 걸린 레이, 지금 거리, 기준 판 "서 있었다면 보일 거리"(still)를 만든 옛 점(퍼짐 ±4 칸 안 최근접)이
  1 s 전 스캔에서 돌아오지 않은 빔(2.0 m 대신 점)이었는지.
- 2: 같은 스캔에서 A 판정의 각 단계(걸린 레이마다 A still, 다가오는 속도, 0.26 m 안, ±60° 안, 나란히 2개)와 [t0 - 1 s, 끝 + 1 s]의
  A 걸림 · per_bag_A 멈춤(정당 판정).
- 3: 상대 로봇(map 자세)이 그 1 s 동안 내 라이다 쪽으로 다가온 속도(내 라이다 원점 ~ 상대 중심 거리 변화, 내 움직임 포함),
  상대 자신의 속도(map에서 1 s 동안 움직인 거리, 방향 무관), 상대 몸(중심 반지름 0.08 m 원)을 향한 레이 가운데 nan 비율과
  원 표면(레이와 원의 가까운 교점) ± 3 cm에서 돌아온 비율(그 1 s 스캔 평균).
- 덩이 전체: 기준 덩이의 모든 걸림마다 걸린 레이가 모두 2.0 m 대역에서 나왔는지, 같은 스캔에서 A near 레이가 있었는지.
- 사람 사건: 덩이 [t0 - 0.5, 끝 + 0.1]의 사람 검출(시각, base 좌표, 방향, 라이다에서 거리, map 좌표)과 그 시각에 가장 가까운
  기준 걸림의 걸린 레이 방향.
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import replay_closing as rc  # noqa: E402
from closing_guard import ClosingGuard, ClosingParams, K_PI, K_TWO_PI  # noqa: E402

HERE = Path(__file__).resolve().parent
P = ClosingParams()
BODY_R = 0.08
LOST = [  # (run, 로봇, 기준 t0)
    ("1223_c1b", "pode1", 274.14),
    ("1223_c2c", "pode1", 467.14), ("1223_c2c", "pode1", 468.45), ("1223_c2c", "pode1", 469.23),
    ("1223_c2c", "pode2", 287.58), ("1223_c2c", "pode2", 474.7), ("1223_c2c", "pode2", 628.86),
    ("1223_c3", "pode2", 656.48), ("1223_c3", "pode2", 737.21), ("1223_c3", "pode2", 737.81),
    ("1223_c3", "pode2", 739.6), ("1223_c3", "pode2", 798.05), ("1223_c3", "pode2", 799.05),
    ("1223_c3", "pode2", 805.64),
]


def still_src(ref, cur, spread_bins):
    """static_ranges와 같은 계산에 지금 레이마다 최근접 옛 점의 옛 레이 번호를 더한다."""
    r = ref.rays.astype(np.float64)
    n = r.size
    world = ref.yaw + (-180.0 + np.arange(n) * 360.0 / n) * (K_PI / 180.0)
    px = ref.x + r * np.cos(world) - cur.x
    py = ref.y + r * np.sin(world) - cur.y
    with np.errstate(invalid="ignore"):
        b = np.rint((np.arctan2(py, px) - cur.yaw + K_PI) * (n / K_TWO_PI)).astype(np.int64) % n
    d = np.hypot(px, py)
    best = np.full(n, np.inf)
    src = np.full(n, -1)
    for j in range(n):
        if not np.isfinite(d[j]):
            continue
        for k in range(b[j] - spread_bins, b[j] + spread_bins + 1):
            k %= n
            if d[j] < best[k]:
                best[k], src[k] = d[j], j
    return best, src


def body_returned(rays, dd, brg):
    """레이마다 원(중심 거리 dd, 방향 brg 도, 반지름 BODY_R)과의 가까운 교점 거리 ± 3 cm에 돌아온 비율(원을 지나는 레이만)."""
    th = np.radians(((np.arange(360) - 180.0) - brg + 180) % 360 - 180)
    disc = BODY_R ** 2 - (dd * np.sin(th)) ** 2
    on = (disc >= 0) & (np.cos(th) > 0)
    if not on.any():
        return None, None
    surf = dd * np.cos(th[on]) - np.sqrt(disc[on])
    rr = rays[on]
    return float(np.mean(np.isnan(rr))), float(np.mean(np.abs(rr - surf) < 0.03))


def hit_breakdown(ref, cur, idx, ref_rays_nan, spread):
    st, src = still_src(ref, cur, spread)
    return all(src[i] >= 0 and ref_rays_nan[src[i]] for i in idx)


def near_count(ref, cur, spread):
    sta, _ = still_src(ref, cur, spread)
    cr = cur.rays.astype(np.float64)
    deg = -180.0 + np.arange(cr.size)
    with np.errstate(invalid="ignore"):
        clo = (sta - cr) / (cur.stamp - ref.stamp)
        near = (np.abs(deg) <= P.half_width_deg + 1e-4) & (cur.rays < np.float32(P.stop_range)) & np.isfinite(clo) \
            & (clo > P.closing_mps)
    return int(near.sum())


def collect(rb, pode):
    rc.DROP_NO_RETURN = True
    rows = []
    rc.replay_robot(rb, pode, record=lambda rt, st, rays, x, y, yaw, mask, hit: rows.append(
        (rt - rb["first"], st, rays.copy(), x, y, yaw)))
    return rows


def main():
    bags = {"1223_c1b": Path(sys.argv[1]), "1223_c2c": Path(sys.argv[1]), "1223_c3": Path(sys.argv[2])}
    out = Path(sys.argv[4])
    spread = int(np.rint(P.spread_deg * 360 / 360.0))
    deg = -180.0 + np.arange(360)
    results = []
    for run in ("1223_c1b", "1223_c2c", "1223_c3"):
        todo = [x for x in LOST if x[0] == run]
        robots = {p: rc.read_robot(bags[run] / f"{p}_{run}", p) for p in rc.RUNS[run]}
        for pode in sorted({x[1] for x in todo}):
            rb = robots[pode]
            rows = collect(rb, pode)
            base_dir, a_dir = ("per_bag", "per_bag_A") if run != "1223_c3" else ("per_bag_c3", "per_bag_c3_A")
            jb = json.loads((HERE / base_dir / f"{run}_{pode}.json").read_text())
            ja = json.loads((HERE / a_dir / f"{run}_{pode}.json").read_text())
            gb, ga = ClosingGuard(P), ClosingGuard(P, keep_nan=True)
            steps = []
            for rt, st, rays, x, y, yaw in rows:
                rb2 = np.where(np.isnan(rays), np.float32(2.0), rays).astype(np.float32)
                hb = gb.add_scan(rb2, x, y, yaw, st, rt)
                snap_b = (gb.history[0], gb.history[-1], gb.last_judge) if hb else None
                ha = ga.add_scan(rays, x, y, yaw, st, rt)
                ref_a = ga.history[0] if len(ga.history) > 1 else None
                a_near = 0
                if ref_a is not None and ga.history[-1].stamp - ref_a.stamp >= P.lookback_s - 1e-6 \
                        and ga.history[-1].stamp - ref_a.stamp <= P.lookback_s + max(0.5 * P.lookback_s, 0.15):
                    a_near = near_count(ref_a, ga.history[-1], spread)
                steps.append(dict(rt=rt, st=st, rays=rays, hb=hb, ha=ha, snap_b=snap_b, ref_a=ref_a,
                                  cur_a=ga.history[-1], a_near=a_near))
            nb, na = sum(s["hb"] for s in steps), sum(s["ha"] for s in steps)
            check = f"hits base {nb} (json {jb['hits']}), A {na} (json {ja['hits']})"
            print(run, pode, check, flush=True)
            for _, _, t0 in [x for x in todo if x[1] == pode]:
                ev = next(e for e in jb["events"] if abs(e["t0"] - t0) < 0.006)
                end = t0 + ev["dur"]
                k0 = next(i for i, s in enumerate(steps) if s["hb"] and abs(s["rt"] - t0) < 0.006)
                s0 = steps[k0]
                ref, cur, idx = s0["snap_b"]
                stb, srcb = still_src(ref, cur, spread)
                ref_nan = np.isnan(steps[[s["st"] for s in steps].index(ref.stamp)]["rays"])
                stand_in = [bool(srcb[i] >= 0 and ref_nan[srcb[i]]) for i in idx]
                # A 판정 성분(같은 스캔)
                comp = None
                ra = s0["ref_a"]
                if ra is not None and s0["cur_a"].stamp - ra.stamp >= P.lookback_s - 1e-6:
                    sta, _ = still_src(ra, s0["cur_a"], spread)
                    dt = s0["cur_a"].stamp - ra.stamp
                    cr = s0["cur_a"].rays.astype(np.float64)
                    with np.errstate(invalid="ignore"):
                        clo = (sta - cr) / dt
                    comp = [dict(ray=int(i - 180), r=round(float(cr[i]), 3),
                                 still_A=None if not np.isfinite(sta[i]) else round(float(sta[i]), 3),
                                 closing_A=None if not np.isfinite(clo[i]) else round(float(clo[i]), 3)) for i in idx]
                    n_nearA = s0["a_near"]
                else:
                    n_nearA = None
                stamps = [s["st"] for s in steps]
                ev_hits = [s for s in steps if s["hb"] and t0 - 0.006 <= s["rt"] <= end - P.hold_s + 0.006]
                all_stand = sum(hit_breakdown(s["snap_b"][0], s["snap_b"][1], s["snap_b"][2],
                                              np.isnan(steps[stamps.index(s["snap_b"][0].stamp)]["rays"]), spread)
                                for s in ev_hits)
                with_a = sum(1 for s in ev_hits if s["a_near"] > 0)
                a_hits = [round(s["rt"], 2) for s in steps if s["ha"] and t0 - 1.0 <= s["rt"] <= end + 1.0]
                a_ev = [dict(t0=e["t0"], stop=e["stop"], justified=e["justified"], cause=e["cause"])
                        for e in ja["events"] if e["t0"] <= end + 1.0 and e["t0"] + e["dur"] >= t0 - 1.0]
                # 상대
                why = ev["justified"]
                peer = why.split()[1] if why.startswith("robot") else None
                pinfo = None
                st0 = s0["st"]
                if peer:
                    ob = robots[peer]
                    me1, me0 = rc.map_pose(rb, st0, lidar=True), rc.map_pose(rb, st0 - 1.0, lidar=True)
                    op1, op0 = rc.map_pose(ob, st0), rc.map_pose(ob, st0 - 1.0)
                    d1 = math.hypot(op1[0] - me1[0], op1[1] - me1[1])
                    d0 = math.hypot(op0[0] - me0[0], op0[1] - me0[1])
                    peer_speed = math.hypot(op1[0] - op0[0], op1[1] - op0[1]) / 1.0
                    nan_fr, ret_fr = [], []
                    for s in steps:
                        if not (st0 - 1.0 <= s["st"] <= st0):
                            continue
                        me, mb, op = rc.map_pose(rb, s["st"], lidar=True), rc.map_pose(rb, s["st"]), rc.map_pose(ob, s["st"])
                        if me is None or op is None:
                            continue
                        dd = math.hypot(op[0] - me[0], op[1] - me[1])
                        brg = math.degrees(rc.wrap(math.atan2(op[1] - me[1], op[0] - me[0]) - mb[2]))
                        fn, fr = body_returned(s["rays"], dd, brg)
                        if fn is None:
                            continue
                        nan_fr.append(fn)
                        ret_fr.append(fr)
                    brg0 = math.degrees(rc.wrap(math.atan2(op1[1] - me1[1], op1[0] - me1[0]) - rc.map_pose(rb, st0)[2]))
                    pinfo = dict(peer=peer, d_now=round(d1, 3), d_1s=round(d0, 3), brg=round(brg0, 1),
                                 closing_mps=round(d0 - d1, 3), peer_speed_mps=round(peer_speed, 3),
                                 body_nan=round(float(np.mean(nan_fr)), 2) if nan_fr else None,
                                 body_returned=round(float(np.mean(ret_fr)), 2) if ret_fr else None)
                dets = None
                if why.startswith("person"):
                    per = rc.read_persons(bags[run] / rc.PC[run]).get(pode, [])
                    dets = []
                    for dst, x, y in per:
                        if t0 + rb["first"] - 0.5 <= dst <= end + rb["first"] + 0.1:
                            mp, me = rc.map_pose(rb, dst), rc.map_pose(rb, dst, lidar=True)
                            mx, my = rc.to_map(mp, x, y)
                            hs = min(ev_hits, key=lambda s: abs(s["st"] - dst))
                            dets.append(dict(t=round(dst - rb["first"], 2), base=[round(x, 3), round(y, 3)],
                                             brg=round(math.degrees(math.atan2(y - rb["lidar"][1], x - rb["lidar"][0])), 1),
                                             d_lidar=round(math.hypot(float(mx) - me[0], float(my) - me[1]), 3),
                                             map=[round(float(mx), 3), round(float(my), 3)],
                                             nearest_hit_t=round(hs["rt"], 2),
                                             nearest_hit_rays=[int(i - 180) for i in hs["snap_b"][2]],
                                             nearest_hit_r=[round(float(hs["snap_b"][1].rays[i]), 3) for i in hs["snap_b"][2]]))
                res = dict(run=run, robot=pode, t0=t0, why=why, event_hits=len(ev_hits), event_hits_all_stand_in=all_stand,
                           event_hits_with_A_near=with_a, persons=dets, caught=[int(i - 180) for i in idx],
                           r=[round(float(cur.rays[i]), 3) for i in idx],
                           still_base=[round(float(stb[i]), 3) for i in idx], stand_in=stand_in,
                           ref_ray_nan_same_index=[bool(ref_nan[i]) for i in idx],
                           A=comp, A_near_rays=n_nearA, A_hits=a_hits, A_events=a_ev, peer=pinfo, check=check)
                results.append(res)
                print(json.dumps(res, ensure_ascii=False), flush=True)
    out.write_text(json.dumps(results, indent=1, ensure_ascii=False) + "\n", newline="\n")


if __name__ == "__main__":
    main()
