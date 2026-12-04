"""잡음 다시 뽑기 칸 분석과 판정(docs/mppi_regen_criteria_2026-12-04.md 3 · 4 · 5 · 6절). 칸 폴더는 바꾸지 않는다.
  python3 regen_analyze.py --root <원자료>/sim --out <저장소>/results/2026-12-04/mppi_regen/sim [--no-handoff]
  python3 regen_analyze.py --short <원자료>/sim <장면> <A|B>   # 실시간 비, 모자란 판("short <controller> <수>"), 빠진 판
  python3 regen_analyze.py --valid <칸 폴더> <A|B>              # 칸 하나의 유효 조건. 유효하면 0
- 장면마다 A 칸(G · G_settle_v3)과 B 칸(G_regen · G_settle_v3_regen)을 따로 묶는다. 칸 = RG_<oe3|e3box>_<A|B><1|2>,
  보충 칸 = RG_<…>_<A|B>_r1. 쓸 판은 칸 순서(1 → 2 → 보충)대로 앞에서부터 고른다.
- 구간 지표 · 칸 통계 · 넘김 · 멈춘 자리는 정착 칸 도구(settle_analyze · settle_metrics · settle_extra)를 그대로 쓴다.
- 유효 조건: 칸 폴더의 valid_<controller>.json(run_regen.sh가 g_valid.py로 만든다), launch 로그의 정착 요약 줄,
  params.txt(run_regen.sh가 ros2 param get으로 읽은 regenerate_noises).
"""
from __future__ import annotations

import argparse
import collections
import csv
import json
import math
import re
import statistics
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[3]
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(REPO / "results" / "2026-12-04" / "mppi_settle" / "scripts"))
import settle_analyze as sa  # noqa: E402
import settle_extra as se  # noqa: E402

a4, tp, mt, tr, stm = sa.a4, sa.tp, sa.mt, sa.tr, sa.stm

G = "FollowPathMPPI_G"
GS = "FollowPathMPPI_G_settle"
GR = "FollowPathMPPI_G_regen"
GSR = "FollowPathMPPI_G_settle_regen"
GROUP = {"A": (G, GS), "B": (GR, GSR)}
ORDER = [GR, G, GSR, GS]
PAIRS = [(GR, G), (GSR, GS)]  # (대상 X, 비교 Y)
NAMES = {G: "G", GS: "G_settle_v3", GR: "G_regen", GSR: "G_settle_v3_regen"}
SETTLE_ON = (GS, GSR)
REGEN_ON = (GR, GSR)
TAG = {"oe3": "oe3", "e3_box": "e3box"}
SCENES = ("oe3", "e3_box")
REPS = 10
RTF_MIN = 0.9
CONTACT_M = sa.CONTACT_M
BAND = (0.05, 0.25)


def short(c):
    return NAMES.get(c, c)


def cells(scene, group):
    """(본 칸 둘, 보충 칸)."""
    t = TAG[scene]
    return [f"RG_{t}_{group}1", f"RG_{t}_{group}2"], f"RG_{t}_{group}_r1"


def run_key(r):
    return r["controller"], r["repeat"]


def slow_runs(recs):
    """실시간 비가 0.9 미만이거나 모르는 구간이 있는 판."""
    return {run_key(r) for r in recs if (x := a4.rtf(r)) is None or x < RTF_MIN}


def want_legs(scene):
    return set(tp.SCENE_LEGS.get(scene, ("",)))


def runs_of(recs, ctl, want):
    """controller의 판 번호마다 구간 이름 집합."""
    have = collections.defaultdict(set)
    for r in recs:
        if r["controller"] == ctl:
            have[r["repeat"]].add(r["leg"])
    return {k: v for k, v in have.items() if want <= v}


# ---- 판 고르기 ----
def merge(root: Path, scene: str, group: str):
    """쓸 구간 [(구간 기록, 출처 칸)]과 기록. 구간 기록의 repeat은 칸 순서로 다시 매긴다(칸1 r, 칸2 10 + r, 보충 100 + r),
    원래 판 번호는 cell_repeat에 둔다."""
    mains, top = cells(scene, group)
    want = want_legs(scene)
    used, dropped, count = [], [], collections.Counter()
    for k, c in enumerate(mains):
        if not (root / c / "legs").is_dir():
            continue
        recs = a4.load_legs(root / c)
        slow = slow_runs(recs)
        dropped += [(c, ctl, n) for ctl, n in sorted(slow)]
        for ctl in GROUP[group]:
            for n in sorted(runs_of(recs, ctl, want)):
                if (ctl, n) in slow:
                    continue
                count[ctl] += 1
                used += [(dict(r, repeat=10 * k + n, cell_repeat=n), c) for r in recs
                         if r["controller"] == ctl and r["repeat"] == n]
    added, short_ = {}, {}
    trecs = a4.load_legs(root / top) if (root / top / "legs").is_dir() else []
    tslow = slow_runs(trecs)
    dropped += [(top, ctl, n) for ctl, n in sorted(tslow)]
    for ctl in GROUP[group]:
        need = max(0, REPS - count[ctl])
        reps = [n for n in sorted(runs_of(trecs, ctl, want)) if (ctl, n) not in tslow][:need]
        used += [(dict(r, repeat=100 + r["repeat"], cell_repeat=r["repeat"]), top) for r in trecs
                 if r["controller"] == ctl and r["repeat"] in reps]
        added[ctl], short_[ctl] = reps, need - len(reps)
    return used, {"dropped": dropped, "added": added, "short": short_}


def incomplete(root: Path, scene: str, group: str):
    """원자료에서 구간이 빠진 판이 있는 (칸, controller). 실행 고장이라 보충하지 않는다."""
    mains, top = cells(scene, group)
    want = want_legs(scene)
    out = []
    for c in [*mains, top]:
        d = root / c
        if not (d / "legs").is_dir():
            continue
        recs = a4.load_legs(d)
        words = sa.cell_words(d)
        n = int(words[words.index("repeats") + 1])
        for ctl in sa.cell_ctls(d):
            have = collections.defaultdict(set)
            for r in recs:
                if r["controller"] == ctl:
                    have[r["repeat"]].add(r["leg"])
            if len(have) < n or any(not want <= v for v in have.values()):
                out.append((c, ctl))
    return out


def shortfall(root: Path, scene: str, group: str):
    lines = []
    mains, top = cells(scene, group)
    for c in [*mains, top]:
        if not (root / c / "legs").is_dir():
            continue
        for r in a4.load_legs(root / c):
            x = a4.rtf(r)
            lines.append(f"rtf {c} {r['controller']} {r['repeat']} {r['leg']} "
                         f"{'none' if x is None else f'{x:.3f}'}{' drop' if x is None or x < RTF_MIN else ''}")
    _, info = merge(root, scene, group)
    for ctl, k in info["short"].items():
        if k > 0:
            lines.append(f"short {ctl} {k}")
    for c, ctl in incomplete(root, scene, group):
        lines.append(f"incomplete {ctl} {c}")
    return lines


# ---- 구간 지표 ----
def band_of(place):
    """띠 안이면 True. 자리를 모르면 띠 안으로 센다(기준 3절). 반올림 전 거리(goal_m_raw)가 있으면 그것으로."""
    if place is None:
        return False
    d = place.get("goal_m_raw", place.get("goal_m"))
    return d is None or BAND[0] < d < BAND[1]


def goal_m_raw(rec, cfg):
    """settle_extra.stall_place와 같은 창의 goal 거리(반올림 없음). 창이 없으면 None."""
    t0, t1 = rec["t_start"], rec["t_end"]
    truth = sorted((p for p in rec["truth"] if t0 <= p[0] <= t1), key=lambda p: p[0])
    if not truth:
        return None
    g = (rec["goal"]["x"], rec["goal"]["y"])
    win = se.stall_window(truth, g, cfg["blocked_window_s"], cfg["blocked_move_m"], sa.mt.sm.XY_TOL)
    if win is None:
        win = se.blocked_window(truth, cfg["blocked_window_s"], cfg["blocked_move_m"])
    if win is None:
        return None
    return math.dist(se.pose_at(truth, (win[0] + win[1]) / 2), g)


def rows_of(root: Path, scene: str, pairs):
    """pairs = [(구간 기록, 출처 칸)] → 구간 줄."""
    cfg = {**sa.mt_cfg(scene), "cmd_period_s": 0.05}
    body, statics = mt.footprint(), mt.arena_rects()
    missed, out = {}, []
    for rec, src in pairs:
        if src not in missed:
            missed[src] = tr.cell_missed(root / src / "legs")
        row = mt.leg_metrics(rec, cfg, body, statics, missed=missed[src])
        row.update(stm.leg_settle(rec))
        row["compute_ms"] = [c[2] for c in rec.get("compute", [])
                             if c[1] == rec["controller"] and rec["t_start"] <= c[0] <= rec["t_end"]]
        row["source"] = src
        row["cell_repeat"] = rec.get("cell_repeat", rec["repeat"])
        row["cpu_s"], row["wall_s"], row["t_start"] = rec.get("cpu_s"), rec.get("wall_s"), rec["t_start"]
        row["status"] = rec.get("status")
        row["wall_t0"] = rec.get("wall_t0")
        place = se.stall_place(rec, row, cfg)
        if place is not None:
            place["trial"] = row["cell_repeat"]
            place["goal_m_raw"] = goal_m_raw(rec, cfg) if place.get("goal_m") is not None else None
        row["place"] = place
        row["band"] = band_of(place)
        out.append(row)
    return out


def seen_pairs(root: Path, scene: str, group: str):
    """본 구간 전체(버린 판 · 보충 칸 남는 판 포함)."""
    mains, top = cells(scene, group)
    out = []
    for c in [*mains, top]:
        if (root / c / "legs").is_dir():
            out += [(r, c) for r in a4.load_legs(root / c) if r["controller"] in GROUP[group]]
    return out


def cpu_pct(rows):
    rs = [r for r in rows if r.get("cpu_s") is not None and r.get("wall_s") and r.get("rtf") is not None
          and r["rtf"] >= RTF_MIN]
    w = sum(r["wall_s"] for r in rs)
    return {"pct": 100.0 * sum(r["cpu_s"] for r in rs) / w if w else None, "legs": len(rs)}


def overshoots(hrows):
    return [math.degrees(a4.fnum(r["overshoot_size"])) for r in hrows if a4.fnum(r["overshoot_size"]) is not None]


def ctl_stats(rows, scene, handoffs=None):
    """settle_analyze.ctl_stats를 이 칸 controller 목록으로 부르고 띠 · CPU · 지나침 목록을 더한다."""
    old = sa.ORDER, sa.DC
    sa.ORDER, sa.DC = ORDER, tuple(ORDER)
    try:
        st = sa.ctl_stats(rows, scene, handoffs)
    finally:
        sa.ORDER, sa.DC = old
    for c, s in st.items():
        rc = [r for r in rows if r["controller"] == c]
        s["band"] = sum(r["band"] for r in rc)
        s["out_band"] = sum(sa.stalled(r) and not r["band"] for r in rc)
        s["cpu"] = cpu_pct(rc)
        s["over_list"] = overshoots((handoffs or {}).get(c, []))
    return st


def seen_bad(rows):
    """controller마다 본 구간 전체의 띠 안 멈춤 · 실패 · 접촉 · 몸 거리 모름."""
    out = {}
    for c in ORDER:
        rc = [r for r in rows if r["controller"] == c]
        out[c] = {"legs": len(rc), "band": sum(r["band"] for r in rc), "fail": sum(not r["ok"] for r in rc),
                  "contact": sum(r["body_min_m"] is not None and r["body_min_m"] <= CONTACT_M for r in rc),
                  "unknown": sum(r["body_min_m"] is None for r in rc)}
    return out


# ---- 유효 조건 ----
def settle_ok(text: str, name: str):
    """정착 켠 블록: 줄이 있고 handoffs > 0, settles > 0이면 True, 줄이 없으면 None. 끈 블록: 줄이 없으면 True."""
    s = sa.parse_settle(text, name)
    if name in SETTLE_ON:
        if s is None or "handoffs" not in s or "settles" not in s:
            return None
        return s["handoffs"] > 0 and s["settles"] > 0
    return s is None


def parse_params(text: str):
    """params.txt → {블록: True/False}. 줄 꼴: '<블록> Boolean value is: True'."""
    out = {}
    for line in text.splitlines():
        m = re.match(r"(\S+)\s+Boolean value is:\s*(True|False)\s*$", line.strip())
        if m:
            out[m.group(1)] = m.group(2) == "True"
    return out


def cell_valid(cell_dir: Path, group: str):
    """{항목: True · False · None(모름)}. 항목: <controller>(g_valid ok), <controller>:settle, <controller>:regen."""
    scen = sa.cell_scene(cell_dir)
    ctls = [c for c in sa.cell_ctls(cell_dir) if c in GROUP[group]]
    text = sa.launch_text(cell_dir / scen)
    pf = cell_dir / "params.txt"
    params = parse_params(pf.read_text(encoding="utf-8", errors="replace")) if pf.is_file() else {}
    v = {}
    for c in ctls:
        f = cell_dir / f"valid_{c}.json"
        try:
            v[c] = json.loads(f.read_text(encoding="utf-8"))["valid"]["ok"] if f.is_file() else None
        except (ValueError, KeyError):
            v[c] = None
        v[f"{c}:settle"] = settle_ok(text, c)
        v[f"{c}:regen"] = None if c not in params else params[c] == (c in REGEN_ON)
    if not ctls:
        v["controllers"] = None
    return v


def all_valid(root: Path):
    out = {}
    for scene in SCENES:
        for g in GROUP:
            mains, top = cells(scene, g)
            for c in [*mains, top]:
                if (root / c / "legs").is_dir():
                    out[c] = {"group": g, "scene": scene, "items": cell_valid(root / c, g)}
    return out


def ok_all(items):
    vals = list(items.values())
    return None if any(x is None for x in vals) else all(vals)


# ---- 판정 (4절) ----
def judge_pair(x, y, st, seen, valid, info):
    """st = {장면: ctl_stats}, seen = {장면: seen_bad}, valid = all_valid 결과, info = {장면: {묶음: merge 기록}}."""
    out = {"target": short(x), "base": short(y), "why": [], "items": {}}
    sx = [seen[s][x] for s in SCENES]
    # 1 띠 안 멈춤(본 구간 전체)
    c1 = sum(s["band"] for s in sx) == 0
    # 2 띠 밖 멈춤(쓴 구간, X ≤ Y)
    # X · Y 쓴 구간이 두 장면 모두 다 찼을 때만 견준다(빠진 Y 구간에 멈춤이 있을 수 있음)
    have = all(c in st[s] and st[s][c]["complete"] for s in SCENES for c in (x, y))
    ox = sum(st[s][x]["out_band"] for s in SCENES if x in st[s])
    oy = sum(st[s][y]["out_band"] for s in SCENES if y in st[s])
    c2 = ox <= oy if have else None
    out["out_band"] = [ox, oy]
    # 3 성공(쓴 구간 장면마다 20/20, 본 구간에 실패 없음)
    if any(s["fail"] for s in sx):
        c3 = False
    elif all(x in st[s] and st[s][x]["complete"] for s in SCENES):
        c3 = all(st[s][x]["ok"] == st[s][x]["legs"] for s in SCENES)
    else:
        c3 = None
    # 4 접촉
    c4 = False if any(s["contact"] for s in sx) else (None if any(s["unknown"] for s in sx) else True)
    # 5 지나침(장면마다 X − Y ≤ 2 SE)
    over = {}
    for s in SCENES:
        a = st[s].get(x, {}).get("over_list", [])
        b = st[s].get(y, {}).get("over_list", [])
        if len(a) < 2 or len(b) < 2:
            over[s] = None
            out["why"].append(f"{s} 넘김 모자람({short(x)} {len(a)}, {short(y)} {len(b)})")
            continue
        d, e = tp.welch(a, b)
        over[s] = [statistics.fmean(a), statistics.fmean(b), d, e, d <= 2 * e]
    out["over"] = over
    c5 = (False if any(v is not None and not v[4] for v in over.values())
          else None if any(v is None for v in over.values()) else True)
    out["items"] = {"1_band": c1, "2_out_band": c2, "3_success": c3, "4_contact": c4, "5_overshoot": c5}
    # 판정 못 함 조건
    for s in SCENES:
        for c in ORDER:
            if c not in st[s] or not st[s][c]["complete"]:
                out["why"].append(f"{s} {short(c)} 판 모자람(방향마다 {REPS}판)")
        for g, inf in info[s].items():
            for c, k in inf["short"].items():
                if k > 0:
                    out["why"].append(f"{s} {short(c)} 실시간 비 보충 뒤에도 {k}판 모자람")
            for cell, c in inf.get("incomplete", []):
                out["why"].append(f"{cell} {short(c)} 원자료에 구간이 빠진 판(실행 고장)")
    if any(s["unknown"] for s in sx):
        out["why"].append(f"{short(x)} 몸 거리 모르는 구간 있음")
    bad_cells = [c for c, v in valid.items() if (x in v["items"] or y in v["items"]) and not ok_all(v["items"])]
    if bad_cells:
        out["why"].append("유효하지 않거나 모르는 칸: " + ", ".join(bad_cells))
    vals = list(out["items"].values())
    if any(v is False for v in vals):
        out["verdict"] = "미달"
        out["failed"] = [k for k, v in out["items"].items() if v is False]
    elif any(v is None for v in vals) or out["why"]:
        out["verdict"] = "판정 못 함"
    else:
        out["verdict"] = "통과"
    return out


# ---- 판정 밖 숫자 ----
PROGRESS_FAIL = re.compile(r"\[(\d+\.\d+)\] \[[^\]]*controller_server\]: Failed to make progress")


def progress_fails(text):
    """launch 로그의 "Failed to make progress" 줄 벽시계 시각들."""
    return [float(m.group(1)) for m in PROGRESS_FAIL.finditer(text)]


def a_repeats(rows_by_scene, fails=None):
    """A 칸 G · G_settle_v3 멈춤을 (controller, 판 번호, 방향)으로 묶는다. 앞 구간 실패 여부와
    그 구간 시작 전 그 칸의 progress 실패 수(작업 끝 = reset이 늘어 잡음 순서가 밀림)도 적는다."""
    fails = fails or {}
    groups = collections.defaultdict(list)
    for scene, rows in rows_by_scene.items():
        by_cell = collections.defaultdict(list)
        for r in rows:
            if r["source"].endswith(("A1", "A2")):
                by_cell[r["source"]].append(r)
        for cell, rs in by_cell.items():
            rs.sort(key=lambda r: r["t_start"])
            for i, r in enumerate(rs):
                if r["controller"] in GROUP["A"] and sa.stalled(r):
                    prior = any(q["status"] != "SUCCEEDED" for q in rs[:i])
                    t0 = r.get("wall_t0")
                    pf = None if t0 is None or cell not in fails else sum(t < t0 for t in fails[cell])
                    groups[(short(r["controller"]), r["cell_repeat"], r["leg"])].append(
                        {"cell": cell, "prior_fail": prior, "prior_progress_fails": pf,
                         "goal_m": (r["place"] or {}).get("goal_m")})
    return [{"controller": k[0], "repeat": k[1], "leg": k[2], "cells": v, "n": len(v)}
            for k, v in sorted(groups.items())]


def stall_list(rows, used_ids):
    out = []
    for r in rows:
        if sa.stalled(r):
            p = r["place"] or {}
            out.append({"cell": r["source"], "controller": short(r["controller"]), "repeat": r["cell_repeat"],
                        "leg": r["leg"], "x": p.get("x"), "y": p.get("y"), "goal_m": p.get("goal_m"),
                        "band": r["band"], "how": p.get("how"), "stall_s": r.get("stall_far_s"),
                        "blocked": r.get("blocked"), "used": (r["source"], r["controller"], r["cell_repeat"],
                                                              r["leg"]) in used_ids})
    return out


def dir_times(st, x, y):
    out = {}
    if x in st and y in st:
        for d in st[x]["dir"]:
            a, b = st[x]["dir"][d]["times"], st[y]["dir"][d]["times"]
            out[d] = [tp.mean(a), tp.mean(b), *tp.welch(a, b)]
    return out


# ---- 표 ----
def f(x, d=2):
    return "-" if x is None else (f"{x:.{d}f}" if isinstance(x, float) else str(x))


def mark(v):
    return {True: "채움", False: "**못 채움**", None: "모름"}[v]


def tables(res):
    L = ["# 잡음 다시 뽑기 칸 요약 (`regen_analyze.py` 출력)", ""]
    L += ["## 판정 (기준 4절)", "",
          "| 대상 (비교) | 1 띠 안 멈춤 0 | 2 띠 밖 멈춤 X ≤ Y | 3 성공 20/20 | 4 접촉 0 | 5 지나침 X − Y ≤ 2 SE | 판정 |",
          "|---|---|---|---|---|---|---|"]
    for j in res["verdict"]:
        it = j["items"]
        ov = "; ".join(f"{s} {f(v[0], 1)} 대 {f(v[1], 1)}° (차이 {f(v[2], 1)}, 2 SE {f(2 * v[3], 1)})" if v else f"{s} 모름"
                       for s, v in j["over"].items())
        L.append(f"| {j['target']} ({j['base']}) | {mark(it['1_band'])} | {mark(it['2_out_band'])} "
                 f"({j['out_band'][0]} 대 {j['out_band'][1]}) | {mark(it['3_success'])} | {mark(it['4_contact'])} "
                 f"| {mark(it['5_overshoot'])} ({ov}) | **{j['verdict']}** |")
    for j in res["verdict"]:
        if j["why"]:
            L.append(f"- {j['target']}: " + " / ".join(j["why"]))
    L += ["", "## controller · 장면 (쓴 구간)", "",
          "| 장면 | controller | 성공 | 10 s 멈춤 (띠 안 · 밖) | 접촉 | 시간 s (방향별 평균) | 지나침 ° (평균 · 가운데 · n) "
          "| compute ms (p50 · p95 · 최대 · >50) | CPU % (구간) | 재개입 s/구간 | 주기 놓침 |",
          "|---|---|---|---|---|---|---|---|---|---|---|"]
    for s in SCENES:
        for c in ORDER:
            x = res["stats"][s].get(c)
            if not x:
                continue
            h = x.get("handoff") or {}
            t = " · ".join(f"{d} {f(tp.mean(v['times']), 1)}" for d, v in x["dir"].items())
            L.append(f"| {s} | {short(c)} | {x['ok']}/{x['legs']} | {x['band']} · {x['out_band']} | {x['contact']} | {t} "
                     f"| {f(h.get('over_deg_mean'), 1)} · {f(h.get('over_deg_p50'), 1)} · {h.get('n', 0)} "
                     f"| {f(x['comp_p50'])} · {f(x['comp_p95'])} · {f(x['comp_max'])} · {x['comp_over50']} "
                     f"| {f(x['cpu']['pct'], 1)} ({x['cpu']['legs']}) | {f(x['reint_mean'])} | {f(x['missed'])} |")
    L += ["", "## 방향별 시간 차이 (X − Y, 판정 밖)", ""]
    for s in SCENES:
        for x, y in PAIRS:
            for d, v in res["dir_times"].get(s, {}).get(short(x), {}).items():
                L.append(f"- {s} {short(x)} − {short(y)} {d}: {f(v[0], 2)} 대 {f(v[1], 2)} s, 차이 {f(v[2], 2)}, SE {f(v[3], 2)}")
    L += ["", "## 칸별 CPU % (쓴 구간 전체)", ""]
    for c, v in sorted(res["cell_cpu"].items()):
        L.append(f"- {c}: {f(v['pct'], 1)} % ({v['legs']}구간)")
    L += ["", "## 10 s 멈춤 (본 구간 전체)", "",
          "| 칸 | controller | 판 | 방향 | x | y | goal m | 띠 안 | 찾은 창 | stall_far s | BLOCKED | 쓴 구간 |",
          "|---|---|---|---|---|---|---|---|---|---|---|---|"]
    for p in res["stalls"]:
        L.append(f"| {p['cell']} | {p['controller']} | {p['repeat']} | {p['leg']} | {f(p['x'], 3)} | {f(p['y'], 3)} "
                 f"| {f(p['goal_m'], 3)} | {p['band']} | {p['how']} | {f(p['stall_s'], 1)} | {p['blocked']} | {p['used']} |")
    L += ["", "## A 칸 판 번호 반복 (판정 밖, 기준 4절 \"5번 판을 읽는 법\")", ""]
    for g in res["a_repeats"]:
        cs = ", ".join(f"{c['cell']} (앞 progress 실패 {f(c['prior_progress_fails'])}{', 앞 구간 실패' if c['prior_fail'] else ''})"
                       for c in g["cells"])
        L.append(f"- {g['controller']} 판 {g['repeat']} {g['leg']}: {g['n']}칸 — {cs}")
    if not res["a_repeats"]:
        L.append("- A 칸 멈춤 없음")
    L += ["", "## 버린 판 · 보충", ""]
    for s in SCENES:
        for g, inf in res["info"][s].items():
            L.append(f"- {s} {g}: 버림 {inf['dropped'] or '없음'}, 보충 {inf['added']}, 모자람 {inf['short']}, "
                     f"빠진 판 {inf.get('incomplete') or '없음'}")
    L += ["", "## 칸 유효 조건 (기준 5절)", ""]
    for c, v in res["valid"].items():
        L.append(f"- {c}: {'유효' if ok_all(v['items']) else ('**유효 아님**' if ok_all(v['items']) is False else '**모름**')} "
                 f"{json.dumps(v['items'], ensure_ascii=False)}")
    L += ["", "## 정착 요약 줄", ""]
    for c, v in res["settle_lines"].items():
        L.append(f"- {c}: {json.dumps(v, ensure_ascii=False)}")
    return "\n".join(L) + "\n"


LEG_COLS = ["source", "controller", "cell_repeat", "repeat", "leg", "status", "ok", "time_s", "body_min_m", "stall_far_s",
            "blocked", "band", "rtf", "cpu_s", "wall_s", "reint_s", "used"]


def write_csv(path: Path, rows):
    with open(path, "w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)
        w.writerow(LEG_COLS)
        for r in rows:
            w.writerow([r.get(k) for k in LEG_COLS])


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--root", type=Path)
    ap.add_argument("--out", type=Path)
    ap.add_argument("--no-handoff", action="store_true")
    ap.add_argument("--short", nargs=3, metavar=("ROOT", "SCENE", "GROUP"))
    ap.add_argument("--valid", nargs=2, metavar=("CELL_DIR", "GROUP"))
    a = ap.parse_args(argv)
    if a.short:
        print("\n".join(shortfall(Path(a.short[0]), a.short[1], a.short[2])))
        return 0
    if a.valid:
        v = cell_valid(Path(a.valid[0]), a.valid[1])
        print(json.dumps(v, ensure_ascii=False))
        return 0 if ok_all(v) else 1
    if not (a.root and a.out):
        ap.error("--root와 --out이 필요하다")
    a.out.mkdir(parents=True, exist_ok=True)
    res = {"stats": {}, "seen": {}, "info": {}, "dir_times": {}, "cell_cpu": {}, "settle_lines": {}}
    rows_used, rows_seen, used_ids = {}, {}, set()
    for s in SCENES:
        used, res["info"][s] = [], {}
        for g in GROUP:
            u, res["info"][s][g] = merge(a.root, s, g)
            res["info"][s][g]["incomplete"] = incomplete(a.root, s, g)
            used += u
        # 쓸 판이 없어도 본 구간(버린 판)의 띠 안 멈춤 · 실패 · 접촉은 본다
        rs = rows_of(a.root, s, [p for g in GROUP for p in seen_pairs(a.root, s, g)])
        res["seen"][s] = seen_bad(rs)
        rows_seen[s] = rs
        if not used:
            res["stats"][s], rows_used[s] = {}, []
            for r in rs:
                r["used"] = False
            continue
        handoffs = None
        if not a.no_handoff:
            hd = a.out / "handoff" / TAG[s]
            hd.mkdir(parents=True, exist_ok=True)
            handoffs = a4.classify(a.root, "", s, used, hd)
        ru = rows_of(a.root, s, used)
        for r in ru:
            used_ids.add((r["source"], r["controller"], r["cell_repeat"], r["leg"]))
        for r in rs:
            r["used"] = (r["source"], r["controller"], r["cell_repeat"], r["leg"]) in used_ids
        rows_used[s] = ru
        res["stats"][s] = ctl_stats(ru, s, handoffs)
        res["dir_times"][s] = {short(x): dir_times(res["stats"][s], x, y) for x, y in PAIRS}
        for c in sorted({r["source"] for r in ru}):
            res["cell_cpu"][c] = cpu_pct([r for r in ru if r["source"] == c])
            text = sa.launch_text(a.root / c / s)
            res["settle_lines"][c] = {short(n): sa.parse_settle(text, n) for n in SETTLE_ON if n in sa.cell_ctls(a.root / c)}
    res["valid"] = all_valid(a.root)
    res["verdict"] = [judge_pair(x, y, res["stats"], res["seen"], res["valid"], res["info"]) for x, y in PAIRS]
    res["stalls"] = stall_list([r for s in SCENES for r in rows_seen[s]], used_ids)
    fails = {}
    for s in SCENES:
        for c in {r["source"] for r in rows_seen[s]}:
            fails[c] = progress_fails(sa.launch_text(a.root / c / s))
    res["a_repeats"] = a_repeats(rows_seen, fails)
    write_csv(a.out / "legs_seen.csv", [r for s in SCENES for r in rows_seen[s]])
    slim = {k: v for k, v in res.items() if k != "stats"}
    slim["stats"] = {s: {short(c): {k: v for k, v in x.items() if k not in ("reint_list",)} for c, x in st.items()}
                     for s, st in res["stats"].items()}
    (a.out / "summary.json").write_text(json.dumps(slim, ensure_ascii=False, indent=1, default=str), encoding="utf-8")
    md = tables(res)
    (a.out / "summary.md").write_text(md, encoding="utf-8")
    print(md)
    return 0


if __name__ == "__main__":
    sys.exit(main())
