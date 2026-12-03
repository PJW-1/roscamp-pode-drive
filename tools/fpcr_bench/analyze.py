"""재현 판 기록(trials.jsonl)을 기준 문서 2.4 정의로 판정해 summary.json · summary.md를 낸다.

  python3 analyze.py RUN_DIR [RUN_DIR ...] --out OUT_DIR

RUN_DIR마다 trials.jsonl과 stack.log를 읽는다. 같은 변형의 여러 RUN_DIR은 합친다.
`Forgot to handle a preemption` · `NAV_CMD_LOST` 줄은 stack.log의 시각으로 판에 붙인다.
"""
import argparse
import gzip
import json
import math
import re
import statistics
from collections import defaultdict
from pathlib import Path

# ---- 기준 문서 2.4의 시간 값 ----
WIN_S = 3.0  # 판 하나를 보는 시간(B 뒤)
UNACCEPTED_S = 1.0
H2_S = 1.0
RECOVER_S = 1.5
TERMINAL = {4: "SUCCEEDED", 5: "CANCELED", 6: "ABORTED"}
ABORTED = 6
GAP_CASES = ("g0", "g1", "g5", "g20", "near")
LOG_RE = re.compile(r"\[([A-Z]+)\] \[(\d+\.\d+)\] \[([^\]]+)\]: (.*)$")
FORGOT = "Forgot to handle a preemption"
LOST = "NAV_CMD_LOST"
# V2 코드(pode_fsm 감지 · 다시 보내기)의 로그 줄
KINDS = {"FOLLOW_LOST_H1": "lost_h1", "FOLLOW_LOST_H2": "lost_h2", "got no feedback, resent": "resent",
         LOST: "lost"}


# ---- A의 FollowPath goal(이 판에서 A 뒤 수락)에 취소가 닿았는지(CANCELING · CANCELED) ----
def fp_cancel_seen(rec: dict) -> bool:
    start = rec.get("a_sent", -2.5)
    return any(g["known"] and g["first"] >= start and any(s in (3, 5) for _, s in g["st"])
               for g in rec.get("goals", []))


# ---- 판 하나 판정 ----
def classify(rec: dict) -> dict:
    """시각은 모두 B를 보낸 때부터의 초. 못 잰 판은 unmeasured에 사유를 넣는다."""
    out = {"h1": False, "h1_after_h2": False, "h2": False, "unaccepted": False, "rejected": False,
           "recovered": False, "rec_s": None, "b_goal": None, "unmeasured": ""}
    if rec.get("error"):
        out["unmeasured"] = rec["error"]
        return out
    b = rec.get("b_moveto") or {}
    seen_new = any(not g["known"] and g["first"] >= 0.0 for g in rec.get("goals", []))
    if b.get("reason") == "PATH_NOT_CONNECTED" and not seen_new:
        # 판이 보낸 B 경로가 로봇 자리와 이어지지 않았다(판 쪽 잘못): B goal을 가릴 수 없다
        out["unmeasured"] = "B path not connected (bench)"
        return out
    if b.get("accepted") is False:
        out["rejected"] = True
    obs_end = rec["obs_end"]
    # B MoveTo가 끝났으면 판이 거기서 끝난다(기준 2.4). 아니면 3.0 s까지 봐야 잰 판이다
    ended = b.get("result_t") is not None or out["rejected"]
    win = min(WIN_S, obs_end)
    short = obs_end < WIN_S and not ended
    new = sorted((g for g in rec["goals"] if not g["known"] and g["first"] >= 0.0),
                 key=lambda g: g["first"])
    new = [g for g in new if g["first"] <= win]
    if short and (not new or new[0]["first"] > UNACCEPTED_S) and obs_end < UNACCEPTED_S:
        out["unmeasured"] = "observed less than 1.0 s"
        return out
    out["unaccepted"] = not new or new[0]["first"] > UNACCEPTED_S
    if new:
        g = new[0]
        out["b_goal"] = g["id"]
        # 판 창(3.0 s) 밖의 피드백 · 끝 상태는 보지 않는다
        fb = g["fb_first"] if g["fb_first"] is not None and g["fb_first"] <= win else None
        ends = [t for t, s in g["st"] if s in TERMINAL and t <= win]
        end = min(ends) if ends else None
        out["h1"] = fb is None and any(s == ABORTED and t <= win for t, s in g["st"])
        lim = g["first"] + H2_S
        if (fb is None or fb > lim) and (end is None or end > lim):
            if lim <= win:
                out["h2"] = True
                # 글자 그대로의 H1(피드백 없이 ABORTED)이 H2 뒤 밀려나며 생긴 것(예: 다시 보낸 goal이 대기 칸을 밀어냄)
                out["h1_after_h2"] = out["h1"]
            elif short:
                out["unmeasured"] = "B goal observed less than 1.0 s"
                return out
    # 되살아남: B 뒤 수락된 goal의 피드백 뒤에 0 아닌 cmd_vel
    cmds = rec["cmd_nonzero"]
    best = None
    for g in new:
        fb = g["fb_first"]
        if fb is None or fb > RECOVER_S:
            continue
        after = [c for c in cmds if c > fb and c <= RECOVER_S]
        if after and (best is None or after[0] < best):
            best = after[0]
    out["recovered"] = best is not None
    out["rec_s"] = best
    if short and obs_end < RECOVER_S and best is None:
        out["unmeasured"] = "observed less than 1.5 s"
    return out


# ---- stack.log(커밋할 때 줄인 stack.log.gz도) 열기 ----
def open_log(run: Path):
    if (run / "stack.log").exists():
        return open(run / "stack.log", encoding="utf-8", errors="replace")
    if (run / "stack.log.gz").exists():
        return gzip.open(run / "stack.log.gz", "rt", encoding="utf-8", errors="replace")
    return None


# ---- stack.log 줄을 판 시각 창에 붙이기 ----
def log_hits(run: Path, recs: list) -> None:
    hits = []
    f = open_log(run)
    if f is not None:
        with f:
            for line in f:
                kind = FORGOT if FORGOT in line else next((v for k, v in KINDS.items()
                                                            if k in line), None)
                if kind is None:
                    continue
                m = LOG_RE.search(line.strip())
                if m:
                    hits.append((float(m.group(2)), kind))
    for r in recs:
        r["_forgot"] = r["_forgot_other"] = 0
        for v in set(KINDS.values()):
            r["_" + v] = r["_" + v + "_other"] = 0
        w = r.get("wall")
        if not w:
            continue
        b = w["b"] if w.get("b") else w["a"]
        for t, kind in hits:
            key = "_forgot" if kind == FORGOT else "_" + kind
            if w.get("b") and b <= t <= b + min(WIN_S, r.get("obs_end", 0.0)):
                r[key] += 1
            elif w["a"] <= t <= w["clean_end"]:
                r[key + "_other"] += 1


def pct(vals, q):
    if not vals:
        return None
    s = sorted(vals)
    k = (len(s) - 1) * q
    lo, hi = math.floor(k), math.ceil(k)
    return s[lo] + (s[hi] - s[lo]) * (k - lo)


def mean_track(trajs, step=0.01):
    """궤적마다 1 cm 간격으로 다시 뽑아 같은 번째 점끼리 평균을 낸다.
    긴 궤적 끝까지 보고, 짧은 궤적은 끝점에 머문 것으로 친다(뒤쪽 차이를 버리지 않게)."""
    res = []
    for tr in trajs:
        pts = [(p[1], p[2]) for p in tr]
        if len(pts) < 2:
            continue
        out, walked, nxt = [pts[0]], 0.0, step
        for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
            d = math.hypot(x1 - x0, y1 - y0)
            while d > 0 and nxt <= walked + d:
                f = (nxt - walked) / d
                out.append((x0 + (x1 - x0) * f, y0 + (y1 - y0) * f))
                nxt += step
            walked += d
        if walked > nxt - step + 1e-6:
            out.append(pts[-1])  # 마지막 1 cm 표본 뒤의 실제 끝점
        res.append(out)
    if not res:
        return []
    n = max(len(r) for r in res)
    return [(statistics.fmean(r[min(i, len(r) - 1)][0] for r in res),
             statistics.fmean(r[min(i, len(r) - 1)][1] for r in res)) for i in range(n)]


# ---- 경우 하나 요약 ----
def summarize_case(recs):
    cl = [r["_cl"] for r in recs]
    measured = [c for c in cl if not c["unmeasured"]]
    rec_s = [c["rec_s"] for c in measured if c["rec_s"] is not None]
    s = {
        "trials": len(recs), "measured": len(measured), "unmeasured": len(cl) - len(measured),
        "unmeasured_reasons": sorted({c["unmeasured"] for c in cl if c["unmeasured"]}),
        "h1": sum(c["h1"] for c in measured), "h2": sum(c["h2"] for c in measured),
        "h1_after_h2": sum(c["h1_after_h2"] for c in measured),
        "unaccepted": sum(c["unaccepted"] for c in measured),
        "moveto_rejected": sum(c["rejected"] for c in measured),
        "recovered_1_5s": sum(c["recovered"] for c in measured),
        "h2_recovered": sum(c["h2"] and c["recovered"] for c in measured),
        "unaccepted_recovered": sum(c["unaccepted"] and c["recovered"] for c in measured),
        "rec_median_s": pct(rec_s, 0.5), "rec_p95_s": pct(rec_s, 0.95),
        "forgot_in_trial": sum(r["_forgot"] for r in recs),
        "forgot_other": sum(r["_forgot_other"] for r in recs),
        "nav_cmd_lost": sum(r["_lost"] for r in recs),
        "follow_lost_h1_log": sum(r["_lost_h1"] for r in recs),
        "follow_lost_h2_log": sum(r["_lost_h2"] for r in recs),
        "resent_log": sum(r["_resent"] for r in recs),
        # 판 창 밖(A 구간 · 정리의 밀어내기)에서 나온 감지 · 다시 보냄 줄
        "detect_other_log": sum(r["_lost_other"] + r["_lost_h1_other"] + r["_lost_h2_other"]
                                + r["_resent_other"] for r in recs),
        "fp_cancel_seen": sum(fp_cancel_seen(r) for r in recs),
    }
    return s


def override_set(recs):
    """덮어쓰기 세트(2.6): g0에서 H1 · H2 · B 미수락이 없던 판."""
    ok = [r for r in recs if not r["_cl"]["unmeasured"] and not (
        r["_cl"]["h1"] or r["_cl"]["h2"] or r["_cl"]["unaccepted"] or r["_cl"]["rejected"])]
    first = [r["first_cmd"] for r in ok if r.get("first_cmd") is not None]
    succ = [r["b_moveto"]["result_t"] for r in ok
            if r["b_moveto"].get("success") and r["b_moveto"].get("result_t") is not None]
    return {"trials": len(ok), "first_cmd_median_s": pct(first, 0.5),
            "b_success_n": len(succ), "b_success_median_s": pct(succ, 0.5),
            "mean_track": mean_track([r["traj"] for r in ok if r.get("traj")])}


def single_set(recs):
    ok = [r for r in recs if not r.get("error") and r.get("single", {}).get("success")]
    arr = [r["single"]["arrival_s"] for r in ok]
    return {"trials": len(recs), "success": len(ok),
            "arrival_mean_s": statistics.fmean(arr) if arr else None,
            "arrival_sd_s": statistics.pstdev(arr) if len(arr) > 1 else None,
            "arrival_min_s": min(arr) if arr else None, "arrival_max_s": max(arr) if arr else None,
            "mean_track": mean_track([r["single"]["traj"] for r in ok])}


def fmt(v, nd=3):
    return "-" if v is None else (f"{v:.{nd}f}" if isinstance(v, float) else str(v))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    by_var = defaultdict(lambda: defaultdict(list))
    for run in a.runs:
        run = Path(run)
        recs = [json.loads(line) for line in open(run / "trials.jsonl", encoding="utf-8")
                if line.strip()]
        log_hits(run, recs)
        for r in recs:
            r["_cl"] = classify(r) if r["case"] != "single" else {}
            by_var[r["variant"]][r["case"]].append(r)
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    summs = {}
    for var, cases in sorted(by_var.items()):
        summ = {"variant": var, "cases": {}}
        for case, recs in sorted(cases.items()):
            if case == "single":
                summ["single"] = single_set(recs)
                continue
            summ["cases"][case] = summarize_case(recs)
            if case == "g0":
                summ["override_g0"] = override_set(recs)
        allc = [s for c, s in summ["cases"].items()]
        summ["total"] = {k: sum(s[k] for s in allc) for k in
                         ("trials", "measured", "unmeasured", "h1", "h1_after_h2", "h2", "unaccepted",
                          "moveto_rejected", "forgot_in_trial", "forgot_other", "nav_cmd_lost",
                          "follow_lost_h1_log", "follow_lost_h2_log", "resent_log")}
        (out / f"summary_{var}.json").write_text(json.dumps(summ, indent=1, ensure_ascii=False),
                                                 encoding="utf-8")
        lines = [f"# 재현 판 요약 {var}", "",
                 "| 경우 | 판 | 잰 판 | 못 잰 | H1(그중 H2 뒤) | H2 | B 미수락 | MoveTo 거절 | 1.5 s 안 되살아남 "
                 "| H2 중 되살아남 | 되살아남 중앙값 s | 95% s | Forgot(판 안) | Forgot(정리 등) "
                 "| NAV_CMD_LOST | FOLLOW_LOST_H1/H2 줄 | 다시 보냄 줄 | A 취소가 controller에 닿음 |",
                 "|---|" + "---|" * 17]
        for case, s in summ["cases"].items():
            lines.append(
                f"| {case} | {s['trials']} | {s['measured']} | {s['unmeasured']} | {s['h1']}({s['h1_after_h2']}) "
                f"| {s['h2']} | {s['unaccepted']} | {s['moveto_rejected']} "
                f"| {s['recovered_1_5s']} | {s['h2_recovered']} | {fmt(s['rec_median_s'])} "
                f"| {fmt(s['rec_p95_s'])} | {s['forgot_in_trial']} | {s['forgot_other']} "
                f"| {s['nav_cmd_lost']} | {s['follow_lost_h1_log']}/{s['follow_lost_h2_log']} "
                f"| {s['resent_log']} | {s['fp_cancel_seen']} |")
        if "override_g0" in summ:
            o = summ["override_g0"]
            lines += ["", f"덮어쓰기 세트(g0, 유실 없는 판 {o['trials']}): B→첫 cmd_vel 중앙값 "
                      f"{fmt(o['first_cmd_median_s'])} s, B→MoveTo 성공 중앙값 "
                      f"{fmt(o['b_success_median_s'])} s (성공 {o['b_success_n']})"]
        if "single" in summ:
            s = summ["single"]
            lines += ["", f"단독 주행 세트: {s['success']}/{s['trials']} 성공, 도착 평균 "
                      f"{fmt(s['arrival_mean_s'])} s (sd {fmt(s['arrival_sd_s'])}, "
                      f"{fmt(s['arrival_min_s'])}~{fmt(s['arrival_max_s'])})"]
        for case, s in summ["cases"].items():
            if s["unmeasured_reasons"]:
                lines.append(f"- {case} 못 잰 사유: {', '.join(s['unmeasured_reasons'])}")
        (out / f"summary_{var}.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
        print("\n".join(lines))
        summs[var] = summ
    if "V0" in summs and "V2" in summs:
        compare(summs["V0"], summs["V2"], out)


def track_gap(a, b):
    """두 평균 궤적의 같은 번째 점 사이 최대 거리. 짧은 쪽은 끝점을 늘여 긴 쪽 끝까지 견준다."""
    if not a or not b:
        return None
    n = max(len(a), len(b))
    return max(math.dist(a[min(i, len(a) - 1)], b[min(i, len(b) - 1)]) for i in range(n))


# ---- 정상 경우 V0 · V2 견주기(기준 2.6) ----
def compare(v0, v2, out: Path) -> None:
    res = {}
    s0, s2 = v0.get("single"), v2.get("single")
    if s0 and s2 and s0["arrival_mean_s"] is not None and s2["arrival_mean_s"] is not None:
        d = s2["arrival_mean_s"] - s0["arrival_mean_s"]
        g = track_gap(s0["mean_track"], s2["mean_track"])
        res["single"] = {"arrival_diff_s": d, "arrival_ok": abs(d) <= 0.1,
                         "track_gap_m": g, "track_ok": g is not None and g <= 0.01}
    o0, o2 = v0.get("override_g0"), v2.get("override_g0")
    if o0 and o2:
        def le(x2, x0):
            return None if x2 is None or x0 is None else x2 <= x0 + 0.1
        g = track_gap(o0["mean_track"], o2["mean_track"])
        res["override_g0"] = {
            "first_cmd_ok": le(o2["first_cmd_median_s"], o0["first_cmd_median_s"]),
            "b_success_ok": le(o2["b_success_median_s"], o0["b_success_median_s"]),
            "track_gap_m": g, "track_ok": g is not None and g <= 0.02}
    (out / "compare_V0_V2.json").write_text(json.dumps(res, indent=1, ensure_ascii=False),
                                            encoding="utf-8")
    print(json.dumps(res, indent=1, ensure_ascii=False))


if __name__ == "__main__":
    main()
