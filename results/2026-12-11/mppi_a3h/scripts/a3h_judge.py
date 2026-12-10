#!/usr/bin/env python3
"""A3h 판 판정(기준 docs/mppi_a3h_criteria_2026-12-11.md 4절). v2_analyze.py의 구간 지표 · 시연 기준 판정을 그대로 쓰고,
판 수(5) · 카트 옆 통과 문턱(4/5) · 장면 파일만 바꾼 뒤 안전 조건(4.3절)과 바꿀 이유(4.3절)를 더한다.
  source /opt/ros/jazzy/setup.bash      # 넘김(지나침) 분석이 bag을 읽는다
  python3 a3h_judge.py --root ~/gz_runs/mppi_a3h_2026-12-11/sim --out <결과 폴더>
  python3 a3h_judge.py --root ... --out ... --gate CELL   # 사슬(v2_chain.sh GATE_CMD)용: 같은 실패 두 번이면 0이 아닌 값
칸 이름: A3h_<장면>(RPP · A3g · A3h1) · A3h2_<장면>(A3h2만). A3h2 칸의 RPP · A3g는 같은 장면 A3h 칸의 것을 쓴다(4.2절).
"""
from __future__ import annotations

import argparse
import json
import math
import statistics
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[3]
sys.path.insert(0, str(REPO / "results" / "2026-12-09" / "mppi_v2" / "scripts"))
sys.path.insert(0, str(HERE))
import v2_analyze as va  # noqa: E402
import clearance_speed as cs  # noqa: E402

SCENE_DIR = HERE.parent / "scenes"
SCENES = ("v4s_wide", "v4s_two", "v4s_hall", "v4s_side")  # 4.1절 순서
CELL_OF = {"v4s_wide": "wide", "v4s_two": "two", "v4s_hall": "hall", "v4s_side": "side"}
RPP = va.RPP
A3G = "FollowPathMPPI_G_settle_A3_e_f_g"
H1, H2 = A3G + "_h1", A3G + "_h2"
CANDS = (H1, H2)
REPS = 5
PASS_MIN = 4  # 카트 옆 통과 판 4/5(12-10 기준 11.3절의 8/10과 같은 비율)
SAFE_TOL_M = 0.005  # 4.3절 안전 조건: 몸 최소 거리가 A3g보다 이만큼 넘게 줄면 미달
FASTER = 1.10  # 4.3절 바꿀 이유: 10 ~ 15 cm 구간 평균 명령 속도가 A3g의 이 배를 넘음
MIN_SAMPLES = 50  # 그 구간 표본이 후보 · A3g 모두 이만큼은 있어야 판정
GOAL_SKIP_M = 0.3  # goal 앞 감속 표본은 뺀다(참값이 goal에서 이 거리 안)


def setup():
    """v2_analyze를 이 판에 맞춘다(판 수, 통과 문턱, 장면 파일, 카트 옆 통과 띠)."""
    va.REPS = va.sa.REPS = REPS
    va.PASS_MIN = PASS_MIN
    va.sa.SCENES.update({"v4s_wide": SCENE_DIR / "v4s_a3h.yaml", "v4s_hall": SCENE_DIR / "v4s_a3h.yaml",
                         "v4s_two": SCENE_DIR / "v4s_two_a3h.yaml", "v4s_side": SCENE_DIR / "v4s_side_a3h.yaml"})
    va.V4S_TWO_SCENES = ("v4s_two", "v4s_side")
    va.V4S_TWO_BANDS = {**va.V4S_TWO_BANDS, "side_cart": ("남쪽", (0.0, 0.364))}


def speed_samples(rec, goal_skip=GOAL_SKIP_M):
    """구간 기록 → [(라이다 최솟값, 명령 vx)]: 구간 창 안, vx > 0.01, 참값이 goal에서 goal_skip 밖인 명령만."""
    t0, t1 = rec["t_start"], rec["t_end"]
    goal = rec.get("goal")
    scan = [s for s in rec.get("scan_min", []) if s[1] is not None]
    st = [s[0] for s in scan]
    truth = rec.get("truth", [])
    tt = [p[0] for p in truth]
    out = []
    for t, v, *_ in rec.get("cmd", []):
        if not (t0 <= t <= t1) or v <= cs.MOVING:
            continue
        s, p = cs.latest(st, scan, t), cs.latest(tt, truth, t)
        if s is None or p is None:
            continue
        if goal and math.hypot(p[1] - goal["x"], p[2] - goal["y"]) < goal_skip:
            continue
        out.append((s[1], v))
    return out


def reason(samples_by_ctl, cand):
    """4.3절 바꿀 이유: (참 · 거짓 · None, 후보 평균, A3g 평균, 후보 수, A3g 수)."""
    def m(c):
        b = cs.bin_means(samples_by_ctl.get(c, [])).get(cs.REASON_BIN)
        return b if b else (None, 0)
    (mc, nc), (mg, ng) = m(cand), m(A3G)
    if nc < MIN_SAMPLES or ng < MIN_SAMPLES:
        return None, mc, mg, nc, ng
    return mc > FASTER * mg, mc, mg, nc, ng


def safety(stats, cand):
    """4.3절 안전 조건, 장면마다: (참 · 거짓 · None, {장면: (후보 최소, A3g 최소)})."""
    det, ok = {}, True
    for sc in SCENES:
        s, g = stats.get(sc, {}).get(cand), stats.get(sc, {}).get(A3G)
        if s is None or g is None or s["gap_min"] is None or g["gap_min"] is None:
            det[sc] = (None, None)
            ok = None if ok is not False else False
            continue
        det[sc] = (s["gap_min"], g["gap_min"])
        if s["gap_min"] < g["gap_min"] - SAFE_TOL_M:
            ok = False
    return ok, det


def unseen(used):
    """controller마다 카트가 costmap에 안 보인 채 goal을 보낸 구간 수(cart_seen이 거짓 · 기록 없음)."""
    out = {}
    for r, _ in used:
        if r.get("cart_seen") is not True:
            out[r["controller"]] = out.get(r["controller"], 0) + 1
    return out


def unseen_why(used_all, c):
    """후보 c를 판정 못 함으로 만드는 '카트 안 보임' 까닭: c 자신과 비교 기준(RPP 회전 · A3g 안전 · 속도)의 구간."""
    why = []
    for sc, used in used_all.items():
        n = unseen(used)
        why += [f"{sc} {va.short(k)} 카트가 costmap에 안 보인 채 보낸 구간 {n[k]}개" for k in (c, RPP, A3G) if n.get(k)]
    return list(dict.fromkeys(why))


def bad_cond_cells(root: Path, used):
    """판정에 쓴 기록이 나온 칸(보충 칸 포함) 가운데 1 cm 지도 인자가 없는 칸 → {칸: 판정 못 함이 되는 controller}.
    그 칸 기록을 쓴 controller만, 다만 비교 기준(RPP · A3g) 기록이 있으면 두 후보도."""
    out = {}
    for rec, src in used:
        if not cell_cond_ok(root / src):
            out.setdefault(src, set()).add(rec["controller"])
    for ctls in out.values():
        if ctls & {RPP, A3G}:
            ctls.update(CANDS)
    return {src: sorted(ctls) for src, ctls in out.items()}


def grade(demo, s_ok, r_ok):
    """4.3절 등급: 본 실패가 먼저, 다음 모르는 값, 다음 바꿀 이유."""
    if demo == "미달" or s_ok is False:
        return "미달"
    if demo == "판정 못 함" or s_ok is None or r_ok is None:
        return "판정 못 함"
    return "바꿀 이유 없음" if r_ok is False else "통과"


def same_fail_twice(cands):
    """4.5절: 같은 후보가 같은 꼭 채울 항목(1 성공 · 2 접촉 · 3 10 s 멈춤)을 두 장면에서 못 채움 → [(후보, 항목)].
    A3g는 비교 기준이라 세지 않는다."""
    out = []
    for c, j in cands.items():
        if c not in CANDS:
            continue
        for item in ("1", "2", "3"):
            if sum(1 for f in j["failed"] if f.endswith(f":{item}")) >= 2:
                out.append((c, item))
    return out


def pick(final):
    """4.4절: 둘 다 채운 후보 가운데 네 장면 성공 구간 시간 평균이 짧은 것, 같으면 회전 평균, 그래도 같으면 A3h1."""
    ok = [(v["time_mean"], v["turn_mean"], i, c) for i, (c, v) in enumerate(final.items()) if v["grade"] == "통과"]
    return min(ok)[3] if ok else A3G


LAUNCH_EXTRA = "launch_extra nav_map_variant:=a1"  # 4.1절 좁은 틈 costmap 조건(전역 1 cm 지도)


def cell_cond_ok(d: Path) -> bool:
    """칸 기록(cell.txt)에 전역 1 cm 지도 인자가 있는가(local 1.25 cm · 발자국은 run_a3h.sh check가 빌드에서 본다)."""
    p = d / "cell.txt"
    return p.is_file() and LAUNCH_EXTRA in p.read_text(encoding="utf-8").splitlines()


def gather(root: Path, out: Path, handoff: bool):
    stats, valid, used_all, samples = {}, {}, {}, {}
    for sc in SCENES:
        rows, used = [], []
        cells = [c for c in (f"A3h_{CELL_OF[sc]}", f"A3h2_{CELL_OF[sc]}") if (root / c / "legs").is_dir()]
        if not cells:
            continue
        valid[sc] = {}
        for cell in cells:
            _, r, _, u = va.cell_rows(root, cell)
            for bad, ctls in bad_cond_cells(root, u).items():
                valid[sc][f"{bad}_cond"] = {c: {"narrow_gap_map": False} for c in ctls}
            rows, used = rows + r, used + u
            co = out / cell
            co.mkdir(parents=True, exist_ok=True)
            valid[sc].update(va.cell_valid(root, co, cell, sc, handoff))
        handoffs = skips = None
        if handoff:
            hd = out / f"handoff_{sc}"
            hd.mkdir(parents=True, exist_ok=True)
            handoffs, skips = va.classify(root, sc, used, hd), va.skip_counts(hd)
        stats[sc] = va.ctl_stats(rows, sc, handoffs, skips)
        used_all[sc] = used
        for rec, _ in used:
            samples.setdefault(rec["controller"], []).extend(speed_samples(rec))
    return stats, valid, used_all, samples


def judge(stats, valid, used_all, samples):
    scenes = [sc for sc in SCENES if sc in stats]
    res = {}
    for c in (A3G, *CANDS):
        j = va.judge_cand(c, stats, valid, SCENES, demo=True)
        lack, wait, unknown = va.passby_check(stats, scenes, (c, RPP))
        if lack or wait or unknown:
            j["why"].append(f"카트 옆 통과 판 {PASS_MIN}/{REPS} 미만 또는 모름: {', '.join(lack + wait + unknown)}")
        j["why"] += unseen_why({sc: used_all[sc] for sc in scenes}, c)
        times = [t for sc in scenes if c in stats[sc] for t in stats[sc][c]["times"]]
        turns = [stats[sc][c]["turn_mean"] for sc in scenes if c in stats[sc] and stats[sc][c]["turn_mean"] is not None]
        v = {"demo": j, "time_mean": statistics.fmean(times) if times else None,
             "turn_mean": statistics.fmean(turns) if turns else None}
        if c != A3G:
            v["safety"] = safety(stats, c)
            v["reason"] = reason(samples, c)
        res[c] = v
    for c in CANDS:
        v, j = res[c], res[c]["demo"]
        demo = "미달" if j["failed"] else ("판정 못 함" if j["why"] else "통과")
        v["grade"] = grade(demo, v["safety"][0], v["reason"][0])
    return res


def f3(x):
    return "-" if x is None else f"{x:.3f}"


def report(res, stats, choice):
    L = [f"# A3h 판정 (기준 docs/mppi_a3h_criteria_2026-12-11.md 4절)", "",
         f"**월요일 후보: {va.short(choice)}**" + (" (둘 다 채운 후보 없음 → A3g)" if choice == A3G else ""), "",
         "| 후보 | 등급 | 시연 기준(못 채움) | 안전(장면마다 몸 최소 거리 후보 / A3g, m) | 10 ~ 15 cm 평균 명령 속도 후보 / A3g (표본) | 구간 시간 평균 s | 회전 평균 s |",
         "|---|---|---|---|---|---|---|"]
    for c in (A3G, *CANDS):
        v, j = res[c], res[c]["demo"]
        demo = ", ".join(j["failed"]) or ("판정 못 함: " + "; ".join(j["why"]) if j["why"] else "다섯 모두 채움")
        if c == A3G:
            L.append(f"| A3g | (기준) | {demo} | - | - | {f3(v['time_mean'])} | {f3(v['turn_mean'])} |")
            continue
        ok, det = v["safety"]
        safe = "; ".join(f"{sc} {f3(a)} / {f3(b)}" for sc, (a, b) in det.items()) + f" → {ok}"
        r = v["reason"]
        L.append(f"| {va.short(c)} | {v['grade']} | {demo} | {safe} | {f3(r[1])} / {f3(r[2])} ({r[3]} / {r[4]}) → {r[0]} | "
                 f"{f3(v['time_mean'])} | {f3(v['turn_mean'])} |")
    L += ["", "장면 · controller마다(성공 / 구간, 접촉, 10 s 멈춤, 회전 평균, 지나침 평균, 몸 최소 거리):", "",
          "| 장면 | controller | 성공 | 접촉 | 10 s 멈춤 | 회전 s | 지나침 ° | 몸 최소 m |", "|---|---|---|---|---|---|---|---|"]
    for sc, st in stats.items():
        for c, s in st.items():
            L.append(f"| {sc} | {va.short(c)} | {s['ok']}/{s['legs']} | {s['contact']} | {s['stalled']} | "
                     f"{f3(s['turn_mean'])} | {f3(s['over_mean'])} | {f3(s['gap_min'])} |")
    return L


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--root", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--gate", metavar="CELL", help="사슬 판정: 같은 실패 두 번이면 3을 돌려 사슬을 멈춘다")
    ap.add_argument("--no-handoff", action="store_true", help="지나침(bag)을 세지 않음(ROS 없이)")
    a = ap.parse_args(argv)
    setup()
    stats, valid, used_all, samples = gather(a.root, a.out, not a.no_handoff)
    res = judge(stats, valid, used_all, samples)
    twice = same_fail_twice({c: res[c]["demo"] for c in res})
    if a.gate:
        print(f"{a.gate}: " + ("같은 실패 두 번 " + ", ".join(f"{va.short(c)} 항목 {i}" for c, i in twice)
                               if twice else "계속"))
        return 3 if twice else 0
    choice = pick({c: res[c] for c in CANDS})
    L = report(res, stats, choice)
    if twice:
        L += ["", "같은 실패 두 번(4.5절): " + ", ".join(f"{va.short(c)} 항목 {i}" for c, i in twice)]
    a.out.mkdir(parents=True, exist_ok=True)
    (a.out / "summary.md").write_text("\n".join(L) + "\n", encoding="utf-8")
    (a.out / "summary.json").write_text(json.dumps({"choice": choice, "res": res, "stats": stats, "twice": twice},
                                                   ensure_ascii=False, indent=1, default=str), encoding="utf-8")
    print("\n".join(L))
    return 0


if __name__ == "__main__":
    sys.exit(main())
