"""MPPI v2 시뮬 칸 판정(docs/mppi_v2_criteria_2026-12-09.md 2 ~ 5절). 칸 폴더는 바꾸지 않는다.
  python3 v2_analyze.py --root <원자료>/sim --out <폴더> --stage V1|V2|V3|V4 [--cells 칸...] [--prev V2/summary.json]
                        [--no-handoff]
- 칸: V1~V3는 <단계>_oe3 · <단계>_e3box, V4는 V4_c_moving · V4_e_corridor · V4_f_cart. controller 이름은 cell.txt에서 읽는다.
- 구간 지표는 정착 v3 도구(settle_analyze.cell_rows)를 그대로 쓴다. 실시간 비 0.9 미만 판은 보충 칸으로 바뀐다(a4_analyze.merge_cell).
- 지나침(°): handoff_classify.py를 칸 bag에 돌린다(RPP 포함, ROS 환경 필요). --no-handoff면 건너뛰고 4번은 "모름"이다.
- 유효 조건: 지연 보상 요약 줄(g_valid.parse_summary), odom 간격(bag, --no-handoff면 건너뛰어 "모름"), 정착 요약 줄, 도착 요약 줄.
"""
from __future__ import annotations

import argparse
import collections
import csv
import json
import math
import re
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[3]
sys.path.insert(0, str(REPO / "results" / "2026-12-04" / "mppi_settle" / "scripts"))
import settle_analyze as sa  # noqa: E402
import settle_extra as sx  # noqa: E402

a4, tp, mt = sa.a4, sa.tp, sa.mt
sys.path.insert(0, str(REPO / "results" / "2026-12-03" / "mppi_0b6" / "sim"))
import g_valid as gv  # noqa: E402

RPP = sa.RPP
BASE = sa.GS
A1 = BASE + "_A1"
REPS = sa.REPS
ARRIVE_CYCLES_KEY = "arrive_cycles"
ODOM = "/pode1"
NAV = REPO / "tools" / "nav_bench"
STAGE_CELLS = {"V1": ["V1_oe3", "V1_e3box"], "V2": ["V2_oe3", "V2_e3box"], "V3": ["V3_oe3", "V3_e3box"],
               "V4": ["V4_c_moving", "V4_e_corridor", "V4_f_cart"]}
STAGE_SCENES = {"V1": ("oe3", "e3_box"), "V2": ("oe3", "e3_box"), "V3": ("oe3", "e3_box"),
                "V4": ("c_moving", "e_corridor", "f_cart")}
sa.SCENES.update({"c_moving": NAV / "scenarios.yaml", "e_corridor": NAV / "scenarios.yaml",
                  "f_cart": REPO / "docs" / "mppi_light_2026-11-27" / "gz_demo.yaml"})

short, f2, mean, quant = sa.short, sa.f2, sa.mean, sa.quant


# ---- 넘김(지나침) ----
def classify(root: Path, scen: str, used, out: Path):
    """controller마다 handoff_classify 줄(csv dict). a4_analyze.classify와 달리 RPP도 돌린다."""
    rows = collections.defaultdict(list)
    for src in sorted({s for _, s in used}):
        bag = root / src / scen / "bag"
        for ctl in sorted({r["controller"] for r, s in used if s == src}):
            win = out / f"windows_{src}_{ctl}.csv"
            with open(win, "w", newline="", encoding="utf-8") as fh:
                w = csv.writer(fh)
                w.writerow(["t0", "t1"])
                for r, s in used:
                    if s == src and r["controller"] == ctl:
                        w.writerow([r["t_start"], r["t_end"]])
            hc, hs = out / f"handoffs_{src}_{ctl}.csv", out / f"summary_{src}_{ctl}.json"
            p = subprocess.run([sys.executable, "-B", str(a4.CLS), "--bag", str(bag), "--ns", ODOM, "--out", str(hc),
                                "--summary", str(hs), "--windows", str(win)],
                               capture_output=True, text=True, cwd=str(a4.CLS.parent))
            (out / f"handoff_stdout_{src}_{ctl}.txt").write_text(p.stdout + p.stderr, encoding="utf-8")
            if p.returncode != 0:
                raise RuntimeError(f"handoff_classify failed for {src} {ctl}: {p.stderr[-500:]}")
            with open(hc, encoding="utf-8") as fh:
                rows[ctl] += list(csv.DictReader(fh))
    return rows


def overshoot_deg(hrows):
    """넘김 줄의 지나침 크기(°) 목록."""
    v = [a4.fnum(r["overshoot_size"]) for r in hrows]
    return [math.degrees(x) for x in v if x is not None]


def skip_counts(hd: Path):
    """controller마다 분석기가 뺀 넘김 수(경로 없음 · 짧은 창). summary_<칸>_<controller>.json에서."""
    out = collections.Counter()
    for f in sorted(hd.glob("summary_*.json")):
        try:
            sk = json.loads(f.read_text(encoding="utf-8")).get("skipped", {})
        except (OSError, ValueError):
            continue
        i = f.stem.find("_FollowPath")
        if i < 0:
            continue
        out[f.stem[i + 1:]] += int(sk.get("window_short", 0)) + int(sk.get("no_path", 0))
    return out


# ---- 칸 통계 ----
def order_of(rows):
    ctls = list(dict.fromkeys(r["controller"] for r in rows))
    return sorted(ctls, key=lambda c: c != RPP)


def ctl_stats(rows, scen, handoffs=None, skips=None):
    """controller마다 통계. handoffs = {controller: 넘김 줄} 또는 None(안 돌림 → 지나침 모름)."""
    legs = tp.SCENE_LEGS.get(scen, ("",))
    out = {}
    for c in order_of(rows):
        rs = [r for r in rows if r["controller"] == c]
        mppi = c != RPP
        comp = [x for r in rs for x in r["compute_ms"]]
        fast = [r for r in rs if r.get("rtf") is not None and r["rtf"] >= sa.RTF_MIN]
        ov = None if handoffs is None else overshoot_deg(handoffs.get(c, []))
        s = {"legs": len(rs), "ok": sum(bool(r["ok"]) for r in rs), "complete": tp.complete(rs, legs, REPS),
             "extra": len(rs) > REPS * len(legs), "stalled": sum(sa.stalled(r) for r in rs),
             "contact": sum(r["body_min_m"] is not None and r["body_min_m"] <= sa.CONTACT_M for r in rs),
             "unknown": sum(r["body_min_m"] is None or r["time_s"] is None for r in rs),
             "turn_mean": mean(r["turn_s"] for r in rs),
             "over_mean": None if ov is None else (mean(ov) if ov else 0.0),
             "handoff_n": None if ov is None else len(ov),
             "handoff_skip": None if ov is None else (skips or {}).get(c, 0),
             "times": [r["time_s"] for r in rs if r["ok"]],
             "reint_mean": mean(r["reint_s"] for r in rs) if mppi else None,
             "missed": None if any(r.get("missed_loops") is None for r in fast) else sum(r["missed_loops"] for r in fast),
             "missed_legs": len(fast),
             "comp_p50": quant(comp, 0.5), "comp_p95": quant(comp, 0.95),
             "comp_max": max(comp) if comp else None, "comp_over50": sum(x > 50.0 for x in comp), "dir": {}}
        for d in legs:
            rd = [r for r in rs if r["leg"] == d]
            s["dir"][d] = {"n": len(rd), "times": [r["time_s"] for r in rd if r["ok"]],
                           "reint_mean": mean(r["reint_s"] for r in rd) if mppi else None}
        out[c] = s
    return out


# ---- 유효 조건 ----
def parse_kv(text: str, prefix: str, name: str):
    """`<prefix> <name>: ...`의 마지막 줄에서 key=value 또는 key value를 읽는다. 줄이 없으면 None."""
    found = None
    for line in text.splitlines():
        m = re.search(re.escape(prefix) + " " + re.escape(name) + r": (.*)$", line)
        if m:
            found = m.group(1)
    if found is None:
        return None
    return {k: float(v) for k, v in re.findall(r"([A-Za-z_]\w*)\s*[= ]\s*(-?\d+(?:\.\d+)?)", found)}


def settle_state(text, name):
    """정착 요약 줄: handoffs > 0, settles > 0이면 True. 줄 · 키가 없으면 None."""
    s = parse_kv(text, "delay_comp_settle", name)
    if s is None or "handoffs" not in s or "settles" not in s:
        return None
    return s["handoffs"] > 0 and s["settles"] > 0


def arrive_state(text, name):
    """도착 요약 줄: 도착 단계에 들어간 주기 > 0이면 True. 줄 · 키가 없으면 None."""
    s = parse_kv(text, "delay_comp_arrive", name)
    if s is None or ARRIVE_CYCLES_KEY not in s:
        return None
    return s[ARRIVE_CYCLES_KEY] > 0


def odom_p50(run: Path, cache: Path, enabled: bool):
    """bag odom 간격 가운데값. 캐시(g_valid 출력) → 없으면 g_valid.py(ROS 필요)."""
    if not cache.is_file():
        if not enabled:
            return None
        p = subprocess.run([sys.executable, "-B", str(gv.HERE / "g_valid.py"), "--run", str(run), "--name", "x",
                            "--others"], capture_output=True, text=True)
        try:
            json.loads(p.stdout)
        except ValueError:
            return None
        cache.write_text(p.stdout, encoding="utf-8")
    return json.loads(cache.read_text(encoding="utf-8"))["odom_interval"]["p50"]


def fill_missing(root: Path, cell: str, used, info):
    """merge_cell은 실시간 비로 버린 판만 보충한다. controller마다 완비 판(모든 방향을 가진 판)이 REPS개가 안 되면
    보충 칸의 완비 판(모든 방향이 실시간 비 0.9 이상, 아직 안 쓴 것)을 판째로 더한다(기준 2절 2번 · 5절).
    한 방향만 있는 판(짝 없음)이 있으면 그 controller는 채우지 않고 info["orphans"]에 적는다(판정 못 함으로 남김)."""
    info["filled"], info["orphans"] = {}, {}
    top_dir = root / f"{cell}_r1"
    if not top_dir.is_dir():
        return used
    legs = set(tp.SCENE_LEGS.get(sa.cell_scene(root / cell), ("",)))
    top = a4.load_legs(top_dir)
    for c in sa.cell_ctls(root / cell):
        have = collections.defaultdict(set)
        for r, src in used:
            if r["controller"] == c:
                have[(src, r["repeat"])].add(r["leg"])
        orphan = sorted(f"{k[0]}:{k[1]}" for k, v in have.items() if not legs <= v)
        if orphan:
            info["orphans"][c] = orphan
            continue
        need = REPS - len(have)
        if need <= 0:
            continue
        used_top = {k[1] % 100 for k in have if k[0] == f"{cell}_r1"}
        cand = collections.defaultdict(list)
        for r in top:
            if r["controller"] == c:
                cand[r["repeat"]].append(r)
        reps = [n for n in sorted(cand) if n not in used_top and {r["leg"] for r in cand[n]} >= legs
                and all((x := a4.rtf(r)) is not None and x >= sa.RTF_MIN for r in cand[n])][:need]
        for n in reps:
            for r in cand[n]:
                if r["leg"] in legs:
                    used.append((dict(r, repeat=200 + n), f"{cell}_r1"))
        info["filled"][c] = reps
    return used


def cell_rows(root: Path, cell: str):
    """settle_analyze.cell_rows와 같고, 모자란 판 보충(fill_missing)을 더함."""
    scen = sa.cell_scene(root / cell)
    cfg = {**sa.mt_cfg(scen), "cmd_period_s": 0.05}
    body, statics = sa.mt.footprint(), sa.mt.arena_rects()
    used, info = a4.merge_cell(root, cell)
    used = fill_missing(root, cell, used, info)
    missed, rows = {}, []
    for rec, src in used:
        if src not in missed:
            missed[src] = sa.tr.cell_missed(root / src / "legs")
        row = sa.mt.leg_metrics(rec, cfg, body, statics, missed=missed[src])
        row.update(sa.stm.leg_settle(rec))
        row["compute_ms"] = [c[2] for c in rec.get("compute", [])
                             if c[1] == rec["controller"] and rec["t_start"] <= c[0] <= rec["t_end"]]
        row["source"] = src
        rows.append(row)
    return scen, rows, info, used


def scope_rpp_valid(v, used):
    """RPP 유효 조건은 RPP 판을 실제로 가져온 칸만 남긴다."""
    rpp_src = {src for r, src in used if r["controller"] == RPP}
    for src, x in v.items():
        if src not in rpp_src:
            x.pop(RPP, None)
    return v


def expect_v2(listed):
    """V2는 세 후보가 모두 칸에 있어야 한다. 없는 꼴은 자리표로 넣어 판정 못 함이 되게 한다."""
    return list(listed) + [f"(빠짐){suf}" for suf in V2_ORDER if not any(c.endswith(suf) for c in listed)]


def cell_valid(root: Path, out_cell: Path, cell: str, scen: str, ros: bool):
    """{칸 폴더: {controller: {항목: True · False · None(모름)}}}. 본 칸과 보충 칸(있으면)을 따로 본다."""
    out = {}
    for src in (cell, f"{cell}_r1"):
        if not (root / src).is_dir():
            continue
        run = root / src / scen
        text = sa.launch_text(run)
        p50 = odom_p50(run, out_cell / f"valid_odom_{src}.json", ros)
        v = {}
        if RPP in sa.cell_ctls(root / src):  # RPP 값도 판정에 쓰므로 odom 간격만 본다
            v[RPP] = {"odom": None if p50 is None else gv.ODOM_LO <= p50 <= gv.ODOM_HI}
        for c in (c for c in sa.cell_ctls(root / src) if c != RPP):
            summ = gv.parse_summary(text, c)
            val = gv.valid(summ, p50) if summ is not None else None
            if val is None:
                dc = None  # 요약 줄이 없으면 모름
            else:
                bad = [x for x in (val["odom_interval"], val["predicted"], val["unknown_cmd"]) if x is False]
                dc = True if val["ok"] else (False if bad else None)
            v[c] = {"dc": dc}
            if c.startswith(BASE):
                v[c]["settle"] = settle_state(text, c)
            if "_A3" in c:
                v[c]["arrive"] = arrive_state(text, c)
        out[src] = v
    return out


# ---- 판정 (4절) ----
def judge_cand(cand, stats, valid, scenes):
    """후보 하나. stats = {장면: ctl_stats}, valid = {장면: cell_valid}."""
    out = {"scenes": {}, "why": [], "failed": [], "failed_items": []}
    for sc in scenes:
        st = stats.get(sc)
        if st is None or cand not in st:
            out["why"].append(f"{sc} 칸에 {short(cand)} 없음")
            continue
        if RPP not in st:
            out["why"].append(f"{sc} 칸에 RPP 없음")
        s, r = st[cand], st.get(RPP)
        it = {}
        n = REPS * len(tp.SCENE_LEGS.get(sc, ("",)))
        if s["ok"] < s["legs"]:
            it["1"] = False
        elif not s["complete"] or s["extra"] or s["legs"] != n:
            it["1"] = None
            out["why"].append(f"{sc} 칸 {short(cand)} 구간 수 {s['legs']} (방향마다 {REPS}판이어야 함)")
        else:
            it["1"] = True
        it["2"] = s["stalled"] == 0
        it["3"] = s["contact"] == 0
        if s["unknown"]:
            out["why"].append(f"{sc} 칸 {short(cand)} 값을 모르는 구간 {s['unknown']}개")
        it["4"], det = None, {}
        if r is not None:
            ok4 = (s["complete"] and r["complete"] and not s["extra"] and not r["extra"]
                   and not s["unknown"] and not r["unknown"])
            if not ok4:
                out["why"].append(f"{sc} 칸 4번: 구간 모자람 또는 모르는 값(후보 또는 RPP)")
            elif s["over_mean"] is None or r["over_mean"] is None:
                out["why"].append(f"{sc} 칸 4번: 지나침을 안 셈(--no-handoff)")
            elif s["handoff_n"] == 0:
                out["why"].append(f"{sc} 칸 4번: {short(cand)} 잰 넘김 0개(뺀 넘김 {s.get('handoff_skip')}), 지나침 모름")
            else:
                over_ok = s["over_mean"] <= r["over_mean"]
                turn_ok = s["turn_mean"] <= r["turn_mean"]
                it["4"] = over_ok and turn_ok
                det = {"over": [s["over_mean"], r["over_mean"]], "turn": [s["turn_mean"], r["turn_mean"]],
                       "over_ok": over_ok, "turn_ok": turn_ok}
        out["scenes"][sc] = {"items": it, "detail": det, "ok": f"{s['ok']}/{s['legs']}", "stalled": s["stalled"],
                             "contact": s["contact"]}
        for k, x in it.items():
            if x is False:
                out["failed"].append(f"{sc}:{k}")
                if k not in out["failed_items"]:
                    out["failed_items"].append(k)
        for cell in valid.get(sc, {}).values():
            for c in (cand, RPP):
                for key, x in cell.get(c, {}).items():
                    if x is not True:
                        out["why"].append(f"{sc} 칸 {short(c)} 유효 조건 {key} {'못 채움' if x is False else '모름'}")
    out["failed_items"].sort()
    out["grade"] = "미달" if out["failed"] else (f"판정 못 함({out['why'][0]})" if out["why"] else "통과")
    if not out["failed"] and not out["why"] and not out["scenes"]:
        out["grade"] = "판정 못 함(칸 없음)"
    return out


def candidates(stats):
    return list(dict.fromkeys(c for st in stats.values() for c in st if c != RPP))


def pooled_time(cand, stats):
    return mean(t for st in stats.values() if cand in st for t in st[cand]["times"])


def judge_all(stats, valid, scenes, cands=None):
    return {c: judge_cand(c, stats, valid, scenes) for c in (cands if cands is not None else candidates(stats))}


# ---- 쌓는 규칙 (2절) ----
def stage_v1(stats, valid, scenes):
    """A1 채택(기준 2절 1번): 두 장면 모두 성공 20/20, 접촉 0, 10 s 멈춤이 바탕보다 많지 않음, turn_s 평균이 바탕보다 작음.

    유효한 칸에서 확정된 미달(본 접촉 · 실패 구간, 다 있는 장면의 회전 · 멈춤)은 다른 장면을 몰라도 미채택이다(4절과 같은 뜻)."""
    res = {"rule": "A1 채택", "per_scene": {}, "why": [], "fails": []}
    verdict = True
    for sc in scenes:
        st = stats.get(sc)
        if st is None or A1 not in st or BASE not in st:
            res["why"].append(f"{sc} 칸에 {short(A1)} 또는 바탕 없음")
        valid_ok = True
        for cell in valid.get(sc, {}).values():
            for c in (A1, BASE):
                for key, x in cell.get(c, {}).items():
                    if x is not True:
                        valid_ok = False
                        res["why"].append(f"{sc} 칸 {short(c)} 유효 조건 {key} {'못 채움' if x is False else '모름'}")
        if st is None or A1 not in st:
            continue
        a = st[A1]
        if valid_ok and not a["extra"]:  # 본 접촉 · 실패 구간은 바탕 없이도 확정
            if a["contact"] > 0:
                res["fails"].append(f"{sc} 접촉 {a['contact']}")
            if a["ok"] < a["legs"]:
                res["fails"].append(f"{sc} 실패 구간 {a['legs'] - a['ok']}")
        if BASE not in st:
            continue
        b = st[BASE]
        known = lambda x: x["complete"] and not x["unknown"] and not x["extra"]  # noqa: E731
        if not (known(a) and known(b)):
            res["why"].append(f"{sc} 칸 구간 모자람 또는 모르는 값")
        n = REPS * len(tp.SCENE_LEGS.get(sc, ("",)))
        c1 = a["turn_mean"] < b["turn_mean"]
        c2 = a["ok"] == n and a["legs"] == n and a["contact"] == 0 and a["stalled"] <= b["stalled"]
        res["per_scene"][sc] = {"turn": [a["turn_mean"], b["turn_mean"]], "ok": [a["ok"], b["ok"]],
                                "stalled": [a["stalled"], b["stalled"]], "contact": [a["contact"], b["contact"]],
                                "turn_better": c1, "not_worse": c2}
        verdict = verdict and c1 and c2
        if valid_ok and not a["extra"]:
            if known(b) and a["stalled"] > b["stalled"]:  # A1 판이 늘면 멈춤은 늘기만 한다
                res["fails"].append(f"{sc} 10 s 멈춤 {a['stalled']} > 바탕 {b['stalled']}")
            if known(a) and known(b) and not c1:
                res["fails"].append(f"{sc} 회전 s 평균 {f2(a['turn_mean'])} ≥ 바탕 {f2(b['turn_mean'])}")
    if res["fails"]:
        res["adopt"] = False
        res["text"] = "A1 미채택(바탕 그대로): " + ", ".join(res["fails"])
    elif res["why"]:
        res["adopt"], res["text"] = None, f"모름({res['why'][0]})"
    else:
        res["adopt"] = verdict
        res["text"] = "A1 채택" if verdict else "A1 미채택(바탕 그대로)"
    return res


V2_ORDER = ("_A2_40", "_A2_30", "_A2p")


def v2_rank(c):
    return next((i for i, suf in enumerate(V2_ORDER) if c.endswith(suf)), len(V2_ORDER))


def stage_v2(cands, after_fill=False):
    """cands = judge_all 결과. 판정 못 함이 있으면 보충 칸 먼저(after_fill이면 통과로 치지 않고 넘어감)."""
    res = {"rule": "A2 · A2' 고르기"}
    passed = [c for c, j in cands.items() if j["grade"] == "통과"]
    unsure = [c for c, j in cands.items() if j["grade"] not in ("통과", "미달")]
    res["passed"], res["unsure"] = passed, unsure
    if not cands:
        res["text"] = "판정 못 함(후보 없음)"
        return res
    if unsure and not after_fill:
        res["text"] = "판정 못 함: 보충 칸 먼저(" + ", ".join(short(c) for c in unsure) + ")"
        return res
    if passed:
        res["pick"] = None
        res["text"] = "통과 후보 있음"
        return res
    res["text"] = "A3를 돈다(A2 · A2' 가운데 통과 없음)"
    return res


def pick_v2(res, cands, stats):
    """통과 후보 가운데 두 장면 구간 시간 평균이 가장 작은 것. 같으면 turn_s 평균, 그래도 같으면 A2_40 → A2_30 → A2p."""
    if res.get("passed") and res.get("text") == "통과 후보 있음":
        times = {c: pooled_time(c, stats) for c in res["passed"]}
        turns = {c: mean(st[c]["turn_mean"] for st in stats.values() if c in st) for c in res["passed"]}
        res["times"] = times
        res["pick"] = min(res["passed"], key=lambda c: (times[c], turns[c], v2_rank(c)))
        res["text"] = f"고름: {short(res['pick'])} (구간 시간 평균 {f2(times[res['pick']], 1)} s)"
    return res


def stage_v3(cands, prev=None):
    res = {"rule": "A3 통과 여부"}
    a3 = {c: j for c, j in cands.items() if "_A3" in c}
    res["a3"] = list(a3)
    if not a3:
        res["text"] = "판정 못 함(A3 후보 없음)"
        return res
    passed = [c for c, j in a3.items() if j["grade"] == "통과"]
    if passed:
        res["pick"], res["text"] = passed[0], f"A3 통과: {short(passed[0])}"
        return res
    grades = {c: j["grade"] for c, j in a3.items()}
    res["text"] = "A3 미달" if grades and all(g == "미달" for g in grades.values()) else "판정 못 함"
    stall = [c for c, j in a3.items() if "2" in j["failed_items"]]
    if prev and stall:
        v2 = prev["verdict"]["cands"]
        if v2 and all("2" in j["failed_items"] for j in v2.values()):
            res["text"] = "같은 실패 두 번: v2 멈춤 (A2 · A2'와 A3가 모두 10 s 멈춤으로 못 채움)"
            res["same_twice"] = True
    return res


def stage_v4(stats, valid, scenes):
    """접촉 0이면 통과. 성공 · 멈춤 · 시간은 숫자로만. RPP는 돌지 않는다."""
    res = {"rule": "A4 접촉 0", "per_cell": {}}
    for sc in scenes:
        st = stats.get(sc)
        if st is None:
            res["per_cell"][sc] = {"grade": "판정 못 함(칸 없음)"}
            continue
        for c, s in st.items():
            if c == RPP:
                continue
            bad = [f"{k} {'못 채움' if x is False else '모름'}" for cell in valid.get(sc, {}).values()
                   for k, x in cell.get(c, {}).items() if x is not True]
            if s["contact"] > 0:
                g = "미달(접촉)"
            elif not s["complete"] or s["extra"] or s["unknown"] or bad:
                g = "판정 못 함(" + (f"유효 조건 {bad[0]}" if bad else "구간 모자람 또는 모르는 값") + ")"
            else:
                g = "통과"
            res["per_cell"][f"{sc}:{c}"] = {"grade": g, "ok": f"{s['ok']}/{s['legs']}", "stalled": s["stalled"],
                                            "contact": s["contact"], "time_mean": mean(s["times"])}
    res["quality"] = [k for k, v in res["per_cell"].items() if "time_mean" in v and (
        int(v["ok"].split("/")[0]) < 0.9 * int(v["ok"].split("/")[1]) or v["stalled"] >= 2)]
    gs = [v["grade"] for v in res["per_cell"].values()]
    miss = [sc for sc in scenes if sc not in stats]
    per = {sc: [c for c in stats.get(sc, {}) if c != RPP] for sc in scenes}
    miss += [sc for sc, cs in per.items() if sc in stats and len(cs) != 1]
    if len({cs[0] for cs in per.values() if len(cs) == 1}) > 1:
        miss.append("장면마다 후보가 다름")
    res["text"] = ("미달(접촉)" if any(g.startswith("미달") for g in gs) else
                   "통과" if gs and not miss and all(g == "통과" for g in gs) else "판정 못 함")
    if res["quality"]:
        res["text"] += " / 장애물 장면 주행 품질 문제: " + ", ".join(res["quality"])
    return res


# ---- 출력 ----
def y(b):
    return "모름" if b is None else ("채움" if b else "못 채움")


def tables(stage, headline, cells, cands, valid, stalls):
    L = [f"**판정: {headline}**", "", f"# MPPI v2 {stage} 칸 요약 (v2_analyze.py가 만든다)", "",
         "- 기준: `docs/mppi_v2_criteria_2026-12-09.md` 2 ~ 5절.", ""]
    if cands:
        L += ["## 후보 판정 (4절)", "", "| 후보 | 장면 | 1 성공 20/20 | 2 10 s 멈춤 0 | 3 접촉 0 | 4 지나침 · 회전 ≤ RPP (후보 · RPP) | 판정 |",
              "|---|---|---|---|---|---|---|"]
        for c, j in cands.items():
            for sc, x in j["scenes"].items():
                it, d = x["items"], x["detail"]
                dt = (f" (지나침 {f2(d['over'][0], 1)} · {f2(d['over'][1], 1)}°, 회전 {f2(d['turn'][0])} ·"
                      f" {f2(d['turn'][1])} s)") if d else ""
                L.append(f"| {short(c)} | {sc} | {y(it['1'])} ({x['ok']}) | {y(it['2'])} ({x['stalled']}) |"
                         f" {y(it['3'])} ({x['contact']}) | {y(it['4'])}{dt} | **{j['grade']}** |")
        for c, j in cands.items():
            if j["why"]:
                L.append(f"- {short(c)} 판정 못 함 까닭: " + "; ".join(dict.fromkeys(j["why"])))
        L.append("")
    L += ["## 유효 조건", ""]
    for sc, cv in valid.items():
        for src, v in cv.items():
            L.append(f"- {src}: " + ", ".join(f"{short(c)} " + "/".join(f"{k} {y(x)}" for k, x in d.items())
                                              for c, d in v.items()))
    for cell, (scen, st, info) in cells.items():
        L += ["", f"## {cell} ({scen})", "",
              "| controller | 구간 | 성공 | 10 s 멈춤 | 접촉 | 모르는 구간 | 완비 | 회전 s 평균 | 지나침 ° 평균 (넘김 수)"
              " | 시간 s (방향별 평균 ± SE) | 재개입 s/구간 | compute ms p50 · p95 · 최대 (> 50) | 주기 놓침 (합 / rtf ≥ 0.9 구간) |",
              "|" + "---|" * 13]
        for c, s in st.items():
            tt = ", ".join(f"{d} {f2(a4.mean_se(x['times'])[0], 1)} ± {f2(a4.mean_se(x['times'])[1], 1)}"
                           for d, x in s["dir"].items())
            ov = "모름" if s["over_mean"] is None else f"{f2(s['over_mean'], 1)} ({s['handoff_n']}, 뺌 {s.get('handoff_skip')})"
            L.append(f"| {short(c)} | {s['legs']} | {s['ok']}/{s['legs']} | {s['stalled']} | {s['contact']}"
                     f" | {s['unknown']} | {'예' if s['complete'] and not s['extra'] else '아니오'}"
                     f" | {f2(s['turn_mean'])} | {ov} | {tt} | {f2(s['reint_mean'])}"
                     f" | {f2(s['comp_p50'])} · {f2(s['comp_p95'])} · {f2(s['comp_max'])} ({s['comp_over50']})"
                     f" | {s['missed'] if s['missed'] is not None else '모름'} / {s['missed_legs']} |")
        L += ["", f"- 실시간 비: 버린 판 {len(info['dropped'])}개 {info['dropped'] or ''}, 붙인 판 {info['added'] or '없음'},"
              f" 못 채운 판 {dict(info['short']) or '없음'}, 실시간 비를 모르는 구간 {info['legs_without_rtf']}",
              f"- 모자란 판 보충: {info.get('filled') or '없음'}, 짝 없는 판(채우지 않음) {info.get('orphans') or '없음'}"]
        if stalls.get(cell):
            L += ["", "10 s 멈춤 구간 (자리 = 멈춤 창 가운데 시각의 참값, 목표 앞 = E-3 목표 0.30 m 안):", "",
                  "| controller | 방향 | 판 | x | y | goal까지 m | E-3 목표 앞 | 멈춤 s | BLOCKED |", "|---|---|---|---|---|---|---|---|---|"]
            for p in stalls[cell]:
                L.append(f"| {short(p['controller'])} | {p['leg']} | {p['trial']} | {f2(p['x'], 3)} | {f2(p['y'], 3)}"
                         f" | {f2(p['goal_m'], 3)} | {p['e3_front']} | {f2(p['stall_s'], 1)} | {p['blocked']} |")
    return L


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--root", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--stage", choices=sorted(STAGE_CELLS), required=True)
    ap.add_argument("--cells", nargs="*")
    ap.add_argument("--prev", type=Path, help="V3: V2의 summary.json")
    ap.add_argument("--no-handoff", action="store_true", help="넘김 꼴 · bag odom 간격을 건너뜀(ROS 없이)")
    ap.add_argument("--after-fill", action="store_true", help="V2: 보충 칸을 채운 뒤. 판정 못 함은 통과로 치지 않음")
    a = ap.parse_args(argv)
    root, out, stage = a.root.resolve(), a.out.resolve(), a.stage
    scenes = STAGE_SCENES[stage]
    cells, stats, valid, stalls, listed = {}, {}, {}, {}, []
    for cell in a.cells or STAGE_CELLS[stage]:
        if not (root / cell / "legs").is_dir():
            print(f"{cell}: 칸 원본 없음, 건너뜀")
            continue
        scen, rows, info, used = cell_rows(root, cell)
        listed += [c for c in sa.cell_ctls(root / cell) if c != RPP and c not in listed]
        co = out / cell
        co.mkdir(parents=True, exist_ok=True)
        if rows:
            sa.write_csv(co / "v2_legs.csv", rows)
        handoffs, skips = None, None
        if not a.no_handoff:
            hd = co / "handoff"
            hd.mkdir(exist_ok=True)
            handoffs = classify(root, scen, used, hd)
            skips = skip_counts(hd)
        st = ctl_stats(rows, scen, handoffs, skips)
        cells[cell] = (scen, st, info)
        stats[scen] = st
        valid[scen] = cell_valid(root, co, cell, scen, not a.no_handoff)
        scope_rpp_valid(valid[scen], used)
        cfg = sa.mt_cfg(scen)
        stalls[cell] = [{**p, "source": s} for (rec, s), row in zip(used, rows)
                        if (p := sx.stall_place(rec, row, cfg)) is not None]
    if stage == "V2":
        listed = expect_v2(listed)
    cands = judge_all(stats, valid, scenes, listed)
    prev = json.loads(a.prev.read_text(encoding="utf-8")) if a.prev else None
    if stage == "V1":
        res = stage_v1(stats, valid, scenes)
    elif stage == "V2":
        res = pick_v2(stage_v2(cands, a.after_fill), cands, stats)
    elif stage == "V3":
        res = stage_v3(cands, prev)
    else:
        res = stage_v4(stats, valid, scenes)
    headline = f"{stage} {res['rule']}: {res['text']}"
    L = tables(stage, headline, cells, {} if stage in ("V1", "V4") else cands, valid, stalls)
    out.mkdir(parents=True, exist_ok=True)
    (out / "summary.md").write_text("\n".join(L) + "\n", encoding="utf-8")
    dump = {"stage": stage, "verdict": {"headline": headline, "stage": res, "cands": {} if stage == "V4" else cands}, "valid": valid,
            "stalls": stalls,
            "cells": {k: {"scen": s, "merge": i, "stats": st} for k, (s, st, i) in cells.items()}}
    (out / "summary.json").write_text(json.dumps(dump, ensure_ascii=False, indent=1, default=str), encoding="utf-8")
    print("\n".join(L))
    return 0


if __name__ == "__main__":
    sys.exit(main())
