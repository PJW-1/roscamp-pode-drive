#!/usr/bin/env python3
"""12-12 13:11 감속 회전 구간 판(TB_drop)에서 TB가 낸 0.5 s 넘는 멈춤의 까닭을 기록만으로 한 줄씩 적는다.
Gazebo는 띄우지 않는다. 판정을 다시 내리지 않는다.
  python3 stop_cause.py --root ~/gz_runs/turn_band_2026-12-12/sim --out <이 폴더>
- 멈춤 정의는 results/2026-12-12/turn_band/scripts/tb_judge.py의 long_stops 그대로(|v| < 0.005, |w| < turn_wz,
  0.5 s 넘는 덩어리, 시작 때 goal arrive_m 안이면 뺌). 구간마다 tb_judge.long_stops와 수가 같은지 확인한다.
- 길 방향 각 두 가지(몸 방향 기준, 왼쪽 +):
  shim 각 = 멈춤 시작 때 받아 둔 plan_kept의 첫 점에서 0.15 m 이상 떨어진 첫 점 쪽(TB · RotationShim이 쓰는 점, sm.shim_angle).
  앞 각 = 그 plan_kept 위 몸에 가장 가까운 점에서 길을 따라 0.10 m · 0.20 m 간 두 점을 잇는 방향.
- 명령 출처: sm.label_cmds(같은 controller의 compute_ms가 명령 15 ms 앞 ~ 5 ms 뒤에 있으면 mppi = TB가 안쪽 MPPI로 넘김,
  아니고 v == 0, w != 0이면 rot = 바깥 RotationShim 회전 또는 TB 제자리 회전).
- 거리: 몸(nav2 footprint)과 카트 · 경기장 사각형(벽 · 진열대) 사이, sim/truth 자세로.
"""
from __future__ import annotations

import argparse
import bisect
import collections
import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[3]
sys.path.insert(0, str(REPO / "results" / "2026-12-12" / "turn_band" / "scripts"))
import tb_judge as tj  # noqa: E402

mt, mv, sm = tj.mt, tj.mv, tj.sm
BAND_DEG = (29.0, 75.0)
PRE_S = 0.3
AHEAD_M = (0.10, 0.20)


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def find_stops(rec, turn_wz, arrive_m):
    """tb_judge.long_stops가 세는 덩어리를 [(첫 명령 번호, 끝 번호, 시작 t, 끝 t)]로 낸다(같은 규칙)."""
    t0, t1 = rec["t_start"], rec["t_end"]
    cmd = tj.within(rec["cmd"], t0, t1)
    truth = tj.within(rec["truth"], t0, t1)
    goal = rec["goal"]
    first = next((c[0] for c in cmd if abs(c[1]) > tj.MOVE_V or abs(c[2]) > tj.MOVE_V), None)
    if first is None:
        return cmd, []
    cmd = [c for c in cmd if c[0] >= first]

    def stop(c):
        return abs(c[1]) < tj.STOP_V and abs(c[2]) < turn_wz

    out, i = [], 0
    while i < len(cmd):
        if not stop(cmd[i]):
            i += 1
            continue
        j = i
        while j + 1 < len(cmd) and stop(cmd[j + 1]):
            j += 1
        end = cmd[j + 1][0] if j + 1 < len(cmd) else t1
        if end - cmd[i][0] > tj.STOP_S:
            p = sm.pose_at(truth, cmd[i][0]) if truth else None
            if p is None or math.hypot(goal["x"] - p[0], goal["y"] - p[1]) > arrive_m:
                out.append((i, j, cmd[i][0], end))
        i = j + 1
    return cmd, out


def latest(stamped, t):
    """t 이전(같음 포함)에 받은 마지막 [t, 값]. 없으면 None."""
    ts = [s[0] for s in stamped]
    k = bisect.bisect_right(ts, t) - 1
    return stamped[k] if k >= 0 else None


def ahead_angle(path, pose, d0=AHEAD_M[0], d1=AHEAD_M[1]):
    """path 위 pose에 가장 가까운 점에서 길을 따라 d0 · d1 간 두 점의 방향과 몸 방향 차이(rad, 왼쪽 +)."""
    if len(path) < 2:
        return None
    best = (math.inf, 0.0)
    s = 0.0
    cum = [0.0]
    for a, b in zip(path, path[1:], strict=False):
        cum.append(cum[-1] + math.dist(a, b))
    for k, (a, b) in enumerate(zip(path, path[1:], strict=False)):
        ax, ay = b[0] - a[0], b[1] - a[1]
        n = ax * ax + ay * ay
        u = 0.0 if n == 0 else max(0.0, min(1.0, ((pose[0] - a[0]) * ax + (pose[1] - a[1]) * ay) / n))
        d = math.dist(pose[:2], (a[0] + u * ax, a[1] + u * ay))
        if d < best[0]:
            best = (d, cum[k] + u * math.sqrt(n))
    s = best[1]

    def at(q):
        q = min(q, cum[-1])
        k = max(0, min(len(path) - 2, bisect.bisect_right(cum, q) - 1))
        seg = cum[k + 1] - cum[k]
        u = 0.0 if seg == 0 else (q - cum[k]) / seg
        return (path[k][0] + u * (path[k + 1][0] - path[k][0]), path[k][1] + u * (path[k + 1][1] - path[k][1]))

    p0, p1 = at(s + d0), at(s + d1)
    if math.dist(p0, p1) < 1e-6:
        return None
    return wrap(math.atan2(p1[1] - p0[1], p1[0] - p0[0]) - pose[2])


def in_band(a_rad):
    return a_rad is not None and BAND_DEG[0] <= abs(math.degrees(a_rad)) <= BAND_DEG[1]


NAMES = {"mppi": "MPPI", "rot": "v=0", "other": "TB 구간", "zero": "0 · 0"}
TB_ROTATE_TOTAL = 9  # launch_1.out 끝 줄 rotate_cycles(TB 5판 합계). README 참고


def guess_source(labels, deg_true, deg_est, rot_run):
    """멈춤 안 명령의 출처 추정과 근거. deg_*: 판단 시점의 shim 각(°, 참값 · 로봇이 믿던 자세), rot_run: 이어진 rot 명령 수.
    controller는 Nav2 구조상 로봇이 믿던 자세(AMCL map→odom ∘ odom)로 각을 잰다. 둘이 75° 양쪽으로 갈리면 경계로 적는다."""
    c = collections.Counter(labels)
    if c["mppi"] == len(labels):
        return "MPPI", "멈춤 안 명령 모두 compute_ms와 맞음(TB가 안쪽으로 넘김)"
    if c["rot"] < len(labels) / 2:
        return "섞임", repr(dict(c))
    over = (f"compute_ms 없는 v=0은 RotationShim 또는 TB 제자리 회전, TB 제자리 회전은 5판 합계 {TB_ROTATE_TOTAL}주기라 "
            f"이어진 v=0 명령 {rot_run}개 중 TB 몫은 많아야 {TB_ROTATE_TOTAL}개")
    angs = [abs(x) for x in (deg_true, deg_est) if x is not None]
    if angs and min(angs) > BAND_DEG[1]:
        return "대부분 RotationShim", f"shim 각 참값 · 추정 자세 모두 > 75°, {over}"
    if angs and max(angs) > BAND_DEG[1]:
        return "대부분 RotationShim(경계)", (f"shim 각이 참값 {deg_true}° · 추정 자세 {deg_est}°로 75° 양쪽, {over}")
    return "RotationShim 또는 TB 제자리 회전", f"shim 각 {deg_true}° · {deg_est}°가 75° 안인데 v=0, {over}"


def est_pose_list(path):
    if path is None or not Path(path).is_file():
        return []
    return json.loads(Path(path).read_text(encoding="utf-8"))["poses"]


def stop_rows(rec, cfg, body, statics, est=()):
    cmd, stops = find_stops(rec, cfg["turn_wz"], cfg["arrive_m"])
    t0, t1 = rec["t_start"], rec["t_end"]
    truth = tj.within(rec["truth"], t0, t1)
    est = tj.within(list(est), t0, t1)
    compute_t = sorted(c[0] for c in rec.get("compute", []) if c[1] == rec["controller"] and t0 <= c[0] <= t1)
    labels = sm.label_cmds(cmd, compute_t)
    kept = tj.within(rec.get("kept", []), t0, t1)
    movers = [cfg["movers"][n] for n in rec.get("movers_names", [])]
    deg = (lambda a: None if a is None else round(math.degrees(a), 1))
    rows = []
    for i, j, ts, te in stops:
        # 판단 시점: 멈춤 안 첫 비-mppi 명령(바깥 shim · TB가 직접 낸 첫 명령), 없으면 멈춤 시작
        d = next((k for k in range(i, j + 1) if labels[k] != "mppi"), i)
        td = cmd[d][0]
        r0 = d
        while r0 > 0 and labels[r0 - 1] == "rot":
            r0 -= 1
        r1 = d
        while r1 + 1 < len(cmd) and labels[r1 + 1] == "rot":
            r1 += 1
        rot_run = r1 - r0 + 1 if labels[d] == "rot" else 0
        pose = sm.pose_at(truth, ts)
        pose_d = sm.pose_at(truth, td)
        pose_e = sm.pose_at(est, td) if est else None  # 로봇이 믿던 자세(controller가 쓴 것과 같은 tf)
        pose_end = sm.pose_at(truth, te)
        k = latest(kept, td)
        shim = None if k is None else sm.shim_angle(k[1], pose_d)
        shim_e = None if k is None or pose_e is None else sm.shim_angle(k[1], pose_e)
        ahead = None if k is None else ahead_angle(k[1], pose_d)
        ahead_e = None if k is None or pose_e is None else ahead_angle(k[1], pose_e)
        kp = None if k is None or kept.index(k) == 0 else kept[kept.index(k) - 1]
        shim_prev = None if kp is None else sm.shim_angle(kp[1], pose_e if pose_e is not None else pose_d)
        k0 = latest(kept, ts)
        shim0 = None if k0 is None else sm.shim_angle(k0[1], pose)
        pre = [(c, lab) for c, lab in zip(cmd, labels, strict=False) if ts - PRE_S <= c[0] < ts]
        shape = mv.to_world(body, pose[0], pose[1], pose[2])
        shelf = min(mv.poly_dist(shape, r) for r in statics)
        cart = None
        if movers and rec.get("movers"):
            mp = latest(rec["movers"], ts) or rec["movers"][0]
            cart = min(mv.poly_dist(shape, mv.mover_shape(m, tuple(p))) for m, p in zip(movers, mp[1:], strict=False))
        src, why = guess_source(labels[i:j + 1], deg(shim), deg(shim_e), rot_run)
        rows.append({
            "repeat": rec["repeat"], "t_start": round(ts, 3), "dur_s": round(te - ts, 3),
            "pose": [round(pose[0], 3), round(pose[1], 3), round(math.degrees(pose[2]), 1)],
            "goal_m": round(math.hypot(rec["goal"]["x"] - pose[0], rec["goal"]["y"] - pose[1]), 3),
            "t_decide": round(td, 3), "kept_t": None if k is None else round(k[0], 3),
            "kept_age_s": None if k is None else round(td - k[0], 3),
            "shim_deg": deg(shim), "shim_in_band": in_band(shim), "shim_est_deg": deg(shim_e),
            "shim_est_in_band": in_band(shim_e), "ahead_deg": deg(ahead), "ahead_in_band": in_band(ahead),
            "ahead_est_deg": deg(ahead_e), "ahead_est_in_band": in_band(ahead_e),
            "shim_at_start_deg": deg(shim0), "shim_prev_kept_deg": deg(shim_prev),
            "est_yaw_err_deg": None if pose_e is None else round(math.degrees(wrap(pose_e[2] - pose_d[2])), 1),
            "pre_n": len(pre),
            "pre_v_mean": None if not pre else round(sum(c[1] for c, _ in pre) / len(pre), 3),
            "pre_w_mean": None if not pre else round(sum(c[2] for c, _ in pre) / len(pre), 3),
            "pre_last": None if not pre else [round(pre[-1][0][1], 3), round(pre[-1][0][2], 3)],
            "pre_labels": dict(collections.Counter(lab for _, lab in pre)),
            "pre_tb_last": next(([round(c[1], 3), round(c[2], 3)] for c, lab in reversed(pre) if lab == "other"), None),
            "stop_labels": dict(collections.Counter(labels[i:j + 1])), "rot_run": rot_run,
            "stop_w_first_last": [round(cmd[i][2], 3), round(cmd[j][2], 3)],
            "turned_deg": round(math.degrees(wrap(pose_end[2] - pose[2])), 1),
            "moved_m": round(math.dist(pose[:2], pose_end[:2]), 4),
            "cart_m": None if cart is None else round(cart, 3), "shelf_m": round(shelf, 3),
            "source": src, "source_why": why,
        })
    return rows


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--root", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--cell", default=tj.CELL)
    ap.add_argument("--summary", type=Path,
                    default=REPO / "results" / "2026-12-12" / "turn_band" / "judge" / "summary.json")
    ap.add_argument("--est", type=Path, default=HERE / "est_pose.json",
                    help="est_pose.py가 bag tf(map→odom→base_footprint)에서 뽑은 추정 자세. 없으면 참값만")
    a = ap.parse_args(argv)
    est = est_pose_list(a.est)
    cfg = {**mv.load(tj.SCENE), "cmd_period_s": 0.05}
    body, statics = mt.footprint(), mt.arena_rects()
    used, _ = tj.a4.merge_cell(a.root, a.cell)
    used = [(r, s) for r, s in used if tj.a4.rtf(r) is not None and r["controller"] == tj.TB]
    judged = {g["repeat"]: g["stops_over_0p5"] for g in json.loads(a.summary.read_text(encoding="utf-8"))["legs"]
              if g["controller"] == tj.TB}
    rows, check = [], []
    for rec, _ in sorted(used, key=lambda x: x[0]["repeat"]):
        rs = stop_rows(rec, cfg, body, statics, est)
        again = tj.long_stops(rec, cfg["turn_wz"], cfg["arrive_m"])
        check.append({"repeat": rec["repeat"], "found": len(rs), "long_stops": again,
                      "summary": judged.get(rec["repeat"])})
        rows += rs
    a.out.mkdir(parents=True, exist_ok=True)
    (a.out / "stop_cause.json").write_text(json.dumps({"check": check, "stops": rows}, ensure_ascii=False, indent=1),
                                           encoding="utf-8")
    yn = (lambda b: "안" if b else "밖")
    f = (lambda x: "-" if x is None else f"{x}")
    L = ["| # | 판 | 시작 sim s | 길이 s | 판단 시각 s (plan_kept 받은 뒤 s) | shim 각 ° 참값 · 추정 자세 (구간) | "
         "바로 앞 plan_kept shim 각 ° (추정 자세) | 앞 0.10~0.20 m 각 ° 참값 · 추정 자세 (구간) | "
         "직전 0.3 s cmd_vel 전체 v · w 평균 (끝 값) {출처별 수} | 직전 0.3 s TB 구간 명령 마지막 v · w | 원호 검사(멈춤별) | "
         "멈춤 안 w 처음 → 끝 | 몸이 돈 각 ° · 간 거리 m | 카트 m | 진열대 · 벽 m | 출처 추정 | 근거 |",
         "|" + "---|" * 17]
    tbcmd = (lambda x: "없음" if x is None else f"{x[0]} · {x[1]}")
    labs = (lambda d: ", ".join(f"{NAMES.get(k, k)} {v}" for k, v in d.items()))
    for n, r in enumerate(rows, 1):
        L.append(f"| {n} | {r['repeat']} | {r['t_start']:.2f} | {r['dur_s']:.2f} | {r['t_decide']:.2f} ({f(r['kept_age_s'])}) | "
                 f"{f(r['shim_deg'])} · {f(r['shim_est_deg'])} ({yn(r['shim_in_band'])} · {yn(r['shim_est_in_band'])}) | {f(r['shim_prev_kept_deg'])} | "
                 f"{f(r['ahead_deg'])} · {f(r['ahead_est_deg'])} ({yn(r['ahead_in_band'])} · {yn(r['ahead_est_in_band'])}) | {f(r['pre_v_mean'])} · {f(r['pre_w_mean'])} "
                 f"({f(r['pre_last'])}) {{{labs(r['pre_labels'])}}} | {tbcmd(r.get('pre_tb_last'))} | 모름 | {r['stop_w_first_last'][0]} → {r['stop_w_first_last'][1]} | "
                 f"{r['turned_deg']} · {r['moved_m']} | {f(r['cart_m'])} | {r['shelf_m']} | {r['source']} | {r['source_why']} |")
    C = ["| 판 | 찾은 수 | tb_judge.long_stops | summary.json |", "|---|---|---|---|"]
    C += [f"| {c['repeat']} | {c['found']} | {c['long_stops']} | {c['summary']} |" for c in check]
    H = ["# TB_drop 0.5 s 넘는 멈춤 원인 표(stop_cause.py가 만듦, 해석은 README.md)", "",
         "- 멈춤 정의 = tb_judge.long_stops. 아래 첫 표는 판마다 수 확인(찾은 수 · 판정 함수 다시 셈 · 판정 요약).",
         "- 판단 시각 = 멈춤 안 첫 비-MPPI 명령(없으면 멈춤 시작). 각은 그때 받아 둔 plan_kept로 잰다(몸 방향 기준, 왼쪽 +).",
         "- shim 각 = plan_kept 첫 점에서 0.15 m 이상 떨어진 첫 점 쪽(TB · RotationShim이 쓰는 점). "
         "앞 각 = 몸에 가장 가까운 길 위 점에서 길 따라 0.10 m · 0.20 m 두 점을 잇는 방향.",
         "- 참값 = sim/truth, 추정 자세 = bag tf map→odom ∘ odom→base_footprint(controller가 쓴 자세, est_pose.json). "
         "구간 = 29 ~ 75°.",
         "- 직전 0.3 s = 멈춤 시작 앞 0.3 s 명령(cmd_vel). 출처는 shim_metrics.label_cmds: MPPI(compute_ms와 맞음), "
         "v=0(compute 없음 · v 정확히 0: RotationShim 또는 TB 제자리 회전), TB 구간(compute 없음 · v ≠ 0). "
         "거리 = nav2 footprint와 카트 · 경기장 사각형(참값 자세).",
         "- 원호 검사(멈춤별) = 주기마다 기록되지 않아 모름. 5판 합계만 있음(launch_1.out:196): band 262 · slowed 82 · "
         "rotate 9 · blocked 0. blocked 0은 네 시도가 모두 막힌 주기가 없다는 뜻이고, 앞 시도가 막혀 줄인 주기"
         "(slowed 82, rotate 9)는 있었다.", ""]

    (a.out / "stop_cause.md").write_text("\n".join(H + C + [""] + L) + "\n", encoding="utf-8")
    print("\n".join(C + [""] + L))
    bad = [c for c in check if not (c["found"] == c["long_stops"] == c["summary"])]
    if bad:
        print("수가 다름:", bad)
    return 0


if __name__ == "__main__":
    sys.exit(main())
