#!/usr/bin/env python3
"""12-12 13:11 TB_drop 판의 "길 뒤집힘" 멈춤 6번(stop_cause 멈춤 1 ~ 5, 7)을 기록만으로 한 줄씩 적는다.
Gazebo는 띄우지 않는다. 합격 · 불합격을 정하지 않는다.
  python3 path_flip.py --root ~/gz_runs/turn_band_2026-12-12/sim --out <이 폴더>
입력: legs JSON(참값 truth, /plan = plans, plan_kept = kept, 카트 movers), ../stop_cause/stop_cause.json(멈춤 · 판단 시각 ·
plan_kept 받은 시각), ../stop_cause/est_pose.json(bag tf로 뽑은 추정 자세), path_flip_bag.json(bag_extract.py: plan_keep 결정,
amcl_pose, 전역 비용 지도 카트 둘레 그림).
- 길 모양: 카트 가운데 x(0.90)를 지나는 y로 가른다. 카트 남쪽 틈(남쪽 진열대 윗면 0.404 ~ 카트 남쪽 면), 카트 북쪽(카트 북쪽 면 ~),
  남쪽 진열대 아래(진열대 아랫면 0.364 밑: 서쪽으로 되돌아 진열대를 돌아가는 길).
- 같은 길인가: plan_keep 규칙 그대로(새 길 모든 점이 앞 길 남은 부분에서 0.20 m 안 = same) + 양방향 최대 떨어짐(Hausdorff).
- 판정: 길이 바뀌었고 참 자세로도 새 길 shim 각 > 75° = "다른 길(카트 남쪽 틈 ↔ 진열대 아래 우회)",
  같은 길인데 참 자세로는 ≤ 75°, 추정 자세로 > 75° = "같은 길, 추정 자세로만 75° 넘음(AMCL 오차 탓으로 추정)", 둘 다면 "둘 다",
  같은 길이고 참 자세로도 > 75°면 "둘 다 아님".
"""
from __future__ import annotations

import argparse
import json
import math
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[3]
sys.path.insert(0, str(HERE.parent / "stop_cause"))
sys.path.insert(0, str(REPO / "pode" / "pode_plan_keep"))
import stop_cause as sc  # noqa: E402
from pode_plan_keep import route as rt  # noqa: E402

tj, sm, mv, mt = sc.tj, sc.sm, sc.mv, sc.mt
SHIM_MAX_DEG = sc.BAND_DEG[1]  # 75°: RotationShim이 넘겨받는 각
SAME_M = rt.DEFAULT.same_route_m  # 0.20 m
SHELF_S = (0.364, 0.404)  # 남쪽 진열대(카트 x 쪽 조각 0.704 ~ 1.014) 아랫면 · 윗면 y
FLIP_SOURCES = ("대부분 RotationShim", "대부분 RotationShim(경계)")
LOOK_BACK_S = 3.0  # 비용 지도 표시가 생겼을 수 있는 앞 시간(AMCL 오차를 이 안에서 본다)


# ---- 길 모양 ----
def crossings(path, x):
    """꺾은선이 세로선 x를 지나는 y들(지나는 차례)."""
    out = []
    for a, b in zip(path, path[1:], strict=False):
        if (a[0] - x) * (b[0] - x) < 0 or (b[0] == x and a[0] != x):
            u = (x - a[0]) / (b[0] - a[0])
            out.append(a[1] + u * (b[1] - a[1]))
    return out


def side_of(y, cart_y0, cart_y1, shelf=SHELF_S):
    if y > cart_y1:
        return "카트 북쪽"
    if y >= cart_y0:
        return "카트 자리"
    if y >= shelf[1]:
        return "카트 남쪽 틈"
    if y <= shelf[0]:
        return "남쪽 진열대 아래"
    return "진열대 자리"


def route_label(path, cart_rect):
    """카트 가운데 x를 지나는 곳들의 이름(차례대로, 이어진 같은 이름은 하나로)과 그 y."""
    xs = [p[0] for p in cart_rect]
    ys = [p[1] for p in cart_rect]
    cx = (min(xs) + max(xs)) / 2
    ycs = crossings(path, cx)
    names = []
    for y in ycs:
        n = side_of(y, min(ys), max(ys))
        if not names or names[-1] != n:
            names.append(n)
    return (" → ".join(names) if names else "카트 x를 지나지 않음"), [round(y, 3) for y in ycs]


def one_way(a, b):
    """a의 점이 꺾은선 b에서 가장 멀리 떨어진 거리."""
    return max(rt.distance_to(b, p) for p in a)


def hausdorff(a, b):
    return max(one_way(a, b), one_way(b, a))


# ---- 자세 ----
def yaw_err_deg(est, truth):
    return round(math.degrees(sc.wrap(est[2] - truth[2])), 1)


def believed(pt, est, true):
    """참 자세 true에서 본 점 pt가, 로봇이 est에 있다고 믿을 때 찍히는 map 자리(est ∘ true⁻¹ · pt)."""
    dx, dy = pt[0] - true[0], pt[1] - true[1]
    c, s = math.cos(true[2]), math.sin(true[2])
    lx, ly = c * dx + s * dy, -s * dx + c * dy
    c, s = math.cos(est[2]), math.sin(est[2])
    return (est[0] + c * lx - s * ly, est[1] + s * lx + c * ly)


# ---- plan_keep 결정과 비용 지도 ----
BLOCK_RE = re.compile(r"blocked at \(([-\d.]+), ([-\d.]+)\) (?:cost (\d+)|outside)")


def parse_block(why):
    m = BLOCK_RE.search(why or "")
    if not m:
        return None
    return float(m.group(1)), float(m.group(2)), None if m.group(3) is None else int(m.group(3))


def decision_for(decisions, kept_t, tol=0.05):
    """plan_kept 받은 시각 바로 앞(tol 안)에 나온 결정. 노드는 결정을 낸 뒤 plan_kept를 낸다(node.py _choose → kept_pub)."""
    near = [d for d in decisions if kept_t - tol <= d[0] <= kept_t + 1e-6]
    return near[-1] if near else None


def grid_cells(g, chars="#"):
    """bag_extract 그림에서 글자가 chars인 칸 가운데 점들."""
    r = g["res"]
    return [(g["x0"] + (i + 0.5) * r, g["y0"] + (j + 0.5) * r)
            for j, row in enumerate(g["rows"]) for i, ch in enumerate(row) if ch in chars]


def grid_near(g, x, y, k=1):
    """(x, y) 칸과 둘레 k 칸 안 가장 높은 값의 글자("#" > "9" > "."). 결정 문구의 점은 소수 둘째 자리로 반올림돼 칸 경계에
    걸릴 수 있어 둘레를 함께 본다. 창 밖이면 None."""
    i0 = math.floor((x - g["x0"]) / g["res"])
    j0 = math.floor((y - g["y0"]) / g["res"])
    got = [g["rows"][j][i] for j in range(j0 - k, j0 + k + 1) for i in range(i0 - k, i0 + k + 1)
           if 0 <= j < len(g["rows"]) and 0 <= i < len(g["rows"][j])]
    return max(got, key=".9#".index) if got else None


# ---- 판정 ----
FLIP, AMCL, BOTH, NEITHER, UNKNOWN = ("다른 길(카트 남쪽 틈 ↔ 진열대 아래 우회)", "같은 길, 추정 자세로만 75° 넘음(AMCL 오차 탓으로 추정)", "둘 다",
                                      "둘 다 아님(같은 길, 참 자세로도 > 75°)", "모름")


def verdict(changed, shim_true_deg, shim_est_deg, limit=SHIM_MAX_DEG):
    """changed: 앞 길과 새 길이 다른 길인가(None = 모름). 각은 새 길 shim 각(°, 참 자세 · 추정 자세)."""
    if changed is None or shim_true_deg is None or shim_est_deg is None:
        return UNKNOWN, "길 또는 각을 모름"
    t, e = abs(shim_true_deg), abs(shim_est_deg)
    amcl = t <= limit < e
    if changed and amcl:
        return BOTH, f"다른 길이고, 참 자세 {shim_true_deg}° ≤ {limit:g}° < 추정 자세 {shim_est_deg}°"
    if changed and t > limit:
        return FLIP, f"다른 길이고 참 자세로도 {shim_true_deg}° > {limit:g}°(추정 자세 {shim_est_deg}°)"
    if amcl:
        return AMCL, f"같은 길, 참 자세 {shim_true_deg}° ≤ {limit:g}° < 추정 자세 {shim_est_deg}°"
    if not changed and t > limit:
        return NEITHER, f"같은 길, 참 자세 {shim_true_deg}° · 추정 자세 {shim_est_deg}° 모두 > {limit:g}°"
    return UNKNOWN, f"참 자세 {shim_true_deg}° · 추정 자세 {shim_est_deg}° 모두 ≤ {limit:g}°"


# ---- 한 줄 ----
def deg(a):
    return None if a is None else round(math.degrees(a), 1)


def flip_row(n, stop, rec, bagx, est, cart_rect, statics):
    t0, t1 = rec["t_start"], rec["t_end"]
    truth = tj.within(rec["truth"], t0, t1)
    kept = tj.within(rec["kept"], t0 - 1.0, t1)
    plans = tj.within(rec["plans"], t0 - 1.0, t1)
    kt, td = stop["kept_t"], stop["t_decide"]
    k = next(i for i, p in enumerate(kept) if abs(p[0] - kt) < 1e-3)
    new, old = kept[k][1], kept[k - 1][1] if k > 0 else None
    plan = sc.latest(plans, kt)
    goal = (rec["goal"]["x"], rec["goal"]["y"])
    true_k, true_d = sm.pose_at(truth, kt), sm.pose_at(truth, td)
    est_k = sm.pose_at(est, kt) if est else None
    est_d = sm.pose_at(est, td) if est else None
    amcl = sc.latest(bagx["amcl"], kt)
    dec = decision_for(bagx["decision"], kt)
    look, start = rt.first_look(old, goal, new, goal) if old else (rt.FRESH, 0)
    rest = old[start:] if old else []
    lab_new, ys_new = route_label(new, cart_rect)
    lab_old, ys_old = route_label(rest, cart_rect) if rest else ("없음", [])
    haus = round(hausdorff(new, rest), 3) if len(rest) > 1 else None
    changed = None if haus is None else (lab_new != lab_old or haus > SAME_M)
    shim = (lambda path, pose: None if path is None or pose is None else deg(sm.shim_angle(path, pose)))
    row = {
        "n": n, "repeat": stop["repeat"], "t_start": stop["t_start"], "t_decide": td, "kept_t": kt,
        "plan_t": None if plan is None else round(plan[0], 3),
        "plan_eq_kept_m": None if plan is None else round(hausdorff(plan[1], new), 4),
        "prev_kept_t": None if old is None else round(kept[k - 1][0], 3),
        "yaw_err_amcl_deg": None if amcl is None else yaw_err_deg(amcl[1:], sm.pose_at(truth, amcl[0])),
        "amcl_age_s": None if amcl is None else round(kt - amcl[0], 3),
        "yaw_err_est_kept_deg": None if est_k is None else yaw_err_deg(est_k, true_k),
        "yaw_err_est_decide_deg": None if est_d is None else yaw_err_deg(est_d, true_d),
        "pos_err_est_m": None if est_k is None else round(math.dist(est_k[:2], true_k[:2]), 3),
        "decision": None if dec is None else {"t": dec[0], "bag_seq": dec[1], **dec[2]},
        "look_again": look, "cart": [round(sum(p[0] for p in cart_rect) / 4, 3), round(sum(p[1] for p in cart_rect) / 4, 3)],
        "old_route": lab_old, "old_cross_y": ys_old, "new_route": lab_new, "new_cross_y": ys_new,
        "old_len_m": round(rt.length(rest), 3) if rest else None, "new_len_m": round(rt.length(new), 3),
        "one_way_new_to_old_m": None if not rest else round(one_way(new, rest), 3), "hausdorff_m": haus,
        "changed": changed,
        "shim_new_true_deg": shim(new, true_d), "shim_new_est_deg": shim(new, est_d),
        "shim_old_true_deg": shim(old, true_d), "shim_old_est_deg": shim(old, est_d),
    }
    row["true_vs_est_deg"] = (None if None in (row["shim_new_true_deg"], row["shim_new_est_deg"]) else
                              round(math.degrees(sc.wrap(math.radians(row["shim_new_est_deg"] - row["shim_new_true_deg"]))), 1))
    row["verdict"], row["verdict_why"] = verdict(changed, row["shim_new_true_deg"], row["shim_new_est_deg"])
    row["block"] = block_check(row["decision"], bagx["costmap"], kt, truth, est, cart_rect, statics)
    return row


def block_check(dec, costmaps, kt, truth, est, cart_rect, statics):
    """막힘 결정이면: 막힌 점, 그때 비용 지도(결정 앞 마지막 것)의 그 칸, 가장 가까운 LETHAL 칸과 실제 물체(카트 · 경기장) 사이 거리,
    그 앞 LOOK_BACK_S 안 AMCL 방향 오차 최대, 그 LETHAL 칸과 'AMCL 오차로 옮겨 찍힌 카트' 사이 가장 가까운 거리."""
    if not dec or dec.get("verdict") != rt.BLOCKED:
        return None
    b = parse_block(dec.get("why"))
    cm = sc.latest(costmaps, dec["t"])
    if b is None or cm is None:
        return {"point": b, "costmap_t": None}
    g = cm[2]
    lethal = grid_cells(g, "#")
    near = min(lethal, key=lambda c: math.dist(c, b[:2])) if lethal else None
    real = (lambda p: min([mv.poly_dist([p], cart_rect)] + [mv.poly_dist([p], r) for r in statics]))
    out = {"point": [b[0], b[1]], "cost": b[2], "costmap_t": cm[0], "costmap_cell": grid_near(g, b[0], b[1]),
           "point_to_cart_m": round(mv.poly_dist([b[:2]], cart_rect), 3)}
    if near is None:
        return out
    out["lethal_near"] = [round(near[0], 3), round(near[1], 3)]
    out["lethal_near_to_point_m"] = round(math.dist(near, b[:2]), 3)
    out["lethal_near_to_real_m"] = round(real(near), 3)
    span = [p for p in tj.within(est, cm[0] - LOOK_BACK_S, cm[0])]
    if span:
        errs = [(yaw_err_deg(p[1:], sm.pose_at(truth, p[0])), p) for p in span]
        worst = max(errs, key=lambda e: abs(e[0]))
        out["yaw_err_max_deg"] = worst[0]
        dists = []
        for p in span[::5]:
            tp = sm.pose_at(truth, p[0])
            moved = [believed(c, p[1:], tp) for c in cart_rect]
            dists.append(mv.poly_dist([near], moved))
        out["lethal_near_to_believed_cart_m"] = round(min(dists), 3)
    return out


# ---- 표 ----
def table(rows):
    f = (lambda x: "-" if x is None else f"{x}")
    L = ["| # | 판 | 멈춤 시작 s · 판단 s | 새 plan_kept 받은 s (/plan 받은 s, /plan과 차이 m) | AMCL 방향 오차 ° amcl_pose (나이 s) · "
         "est_pose 받은 때 · 판단 때 | plan_keep 결정(bag seq, verdict, why, new_m · old_m) | 앞 길: 카트 x 지나는 곳 (y) | "
         "새 길: 카트 x 지나는 곳 (y) | 길이 m 앞 남은 · 새 | 새→앞 최대 m · 양방향 m | 다른 길? | 새 길 shim 각 ° 참 · 추정 (차이) | "
         "앞 길 shim 각 ° 참 · 추정 | 판정 | 근거 |", "|" + "---|" * 15]
    for r in rows:
        d = r["decision"]
        ds = "-" if d is None else (f"{d['bag_seq']}, {d['verdict']}, {d['why'] or '-'}, {d['new_m']} · {d['old_m']}")
        L.append(
            f"| {r['n']} | {r['repeat']} | {r['t_start']:.2f} · {r['t_decide']:.2f} | {r['kept_t']:.3f} ({f(r['plan_t'])}, "
            f"{f(r['plan_eq_kept_m'])}) | {f(r['yaw_err_amcl_deg'])} ({f(r['amcl_age_s'])}) · {f(r['yaw_err_est_kept_deg'])} · "
            f"{f(r['yaw_err_est_decide_deg'])} | {ds} | {r['old_route']} {r['old_cross_y']} | {r['new_route']} {r['new_cross_y']} | "
            f"{f(r['old_len_m'])} · {r['new_len_m']} | {f(r['one_way_new_to_old_m'])} · {f(r['hausdorff_m'])} | "
            f"{'예' if r['changed'] else '아니오' if r['changed'] is not None else '모름'} | {f(r['shim_new_true_deg'])} · "
            f"{f(r['shim_new_est_deg'])} ({f(r['true_vs_est_deg'])}) | {f(r['shim_old_true_deg'])} · {f(r['shim_old_est_deg'])} | "
            f"{r['verdict']} | {r['verdict_why']} |")
    B = ["| # | 막힌 점 (값) | 비용 지도 받은 s · 그 칸과 둘레 1 칸 안 가장 높은 값 | 막힌 점과 실제 카트 m | 가장 가까운 LETHAL 칸 (막힌 점에서 m) | "
         "그 칸과 실제 물체 m | 앞 3 s AMCL 방향 오차 최대 ° | 그 칸과 'AMCL 오차로 옮겨 찍힌 카트' m |", "|" + "---|" * 8]
    for r in rows:
        b = r["block"]
        if not b or b.get("costmap_t") is None:
            continue
        B.append(f"| {r['n']} | {b['point']} ({f(b['cost'])}) | {b['costmap_t']} · {f(b['costmap_cell'])} | {b['point_to_cart_m']} | "
                 f"{f(b.get('lethal_near'))} ({f(b.get('lethal_near_to_point_m'))}) | {f(b.get('lethal_near_to_real_m'))} | "
                 f"{f(b.get('yaw_err_max_deg'))} | {f(b.get('lethal_near_to_believed_cart_m'))} |")
    return L, B


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--root", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--cell", default=tj.CELL)
    ap.add_argument("--stops", type=Path, default=HERE.parent / "stop_cause" / "stop_cause.json")
    ap.add_argument("--est", type=Path, default=HERE.parent / "stop_cause" / "est_pose.json")
    ap.add_argument("--bagx", type=Path, default=HERE / "path_flip_bag.json")
    a = ap.parse_args(argv)
    stops = json.loads(a.stops.read_text(encoding="utf-8"))["stops"]
    est = sc.est_pose_list(a.est)
    bagx = json.loads(a.bagx.read_text(encoding="utf-8"))
    cfg = mv.load(tj.SCENE)
    statics = mt.arena_rects()
    used, _ = tj.a4.merge_cell(a.root, a.cell)
    legs = {r["repeat"]: r for r, _ in used if r["controller"] == tj.TB}
    rows = []
    for n, s in enumerate(stops, 1):
        if s["source"] not in FLIP_SOURCES:
            continue
        rec = legs[s["repeat"]]
        movers = [cfg["movers"][m] for m in rec.get("movers_names", [])]
        mp = sc.latest(rec["movers"], s["kept_t"]) or rec["movers"][0]
        cart_rect = mv.mover_shape(movers[0], tuple(mp[1]))
        rows.append(flip_row(n, s, rec, bagx, est, cart_rect, statics))
    a.out.mkdir(parents=True, exist_ok=True)
    (a.out / "path_flip.json").write_text(json.dumps({"flips": rows}, ensure_ascii=False, indent=1), encoding="utf-8")
    L, B = table(rows)
    count = {}
    for r in rows:
        count[r["verdict"]] = count.get(r["verdict"], 0) + 1
    H = ["# TB_drop 길 뒤집힘 6번 표(path_flip.py가 만듦, 해석은 README.md)", "",
         "- 대상 = stop_cause 멈춤 가운데 출처가 RotationShim인 6번(1 ~ 5, 7). 번호는 stop_cause.md와 같다.",
         "- AMCL 방향 오차 = 추정 − 참값(°). amcl_pose는 plan_kept 받기 전 마지막 메시지(나이 = 받은 시각 차), est_pose는 bag tf "
         "map→odom ∘ odom→base_footprint.",
         "- plan_keep 결정 = bag /pode1/plan_keep/decision(노드가 plan_kept를 내기 바로 앞에 냄, node.py `_decide`). "
         "verdict: same = 새 길이 앞 길 남은 부분에서 0.20 m 안이라 새 길 씀, blocked = 앞 길이 전역 비용 지도 99 이상 칸에 걸려 "
         "새 길 씀, shorter = 새 길이 확실히 짧아 새 길 씀, keep = 앞 길 유지.",
         "- 길이 카트 x(0.90)를 지나는 곳: 카트 남쪽 틈 = y 0.404 ~ 0.595(남쪽 진열대 윗면 ~ 카트 남쪽 면), 남쪽 진열대 아래 = y ≤ 0.364"
         "(서쪽으로 되돌아 남쪽 진열대를 돌아가는 길), 카트 북쪽 = y > 0.695. 앞 길은 plan_keep 규칙처럼 새 길 첫 점에 가장 가까운 점부터 본다.",
         "- 새→앞 최대 = plan_keep same 규칙의 값(한 방향), 양방향 = Hausdorff. 다른 길 = 지나는 곳 이름이 다르거나 양방향 > 0.20 m.",
         "- shim 각 = 길 첫 점에서 0.15 m 이상 떨어진 첫 점 쪽(stop_cause와 같음), 판단 시각의 참 자세 · 추정 자세(est_pose)로 잼.",
         f"- 판정 수: {', '.join(f'{k} {v}' for k, v in count.items())}", ""]
    BH = ["", "## plan_keep이 blocked로 길을 바꾼 때의 전역 비용 지도", "",
          "- 그림은 bag_extract.py가 뽑은 x 0.70 ~ 1.10, y 0.38 ~ 0.76 창(1 cm 칸). LETHAL = 값 100. 실제 물체 = 카트(참값) · 경기장 사각형.",
          "- 'AMCL 오차로 옮겨 찍힌 카트' = 비용 지도 받기 전 3 s 동안 est_pose ∘ 참 자세⁻¹로 카트 사각형을 옮긴 자리(0.25 s 간격). "
          "로봇이 믿던 자세로 scan을 찍으면 카트가 찍힐 자리다.", ""]
    (a.out / "path_flip.md").write_text("\n".join(H + L + BH + B) + "\n", encoding="utf-8")
    print("\n".join(L + [""] + B))
    print("판정 수:", count)
    return 0


if __name__ == "__main__":
    sys.exit(main())
