"""R3 reward runs (r3a: person collision -50, r3b: -100) against the two speed policies r0vp of 12-22, and
the evaluation-only diagnosis of those two policies. Rules: docs/rl_person_wait_2026-12-22.md. No Isaac.

R3 pass, each candidate alone, both training seeds k:
  1. x_cross person collision rate < 36 % (the raw rate, the user's number)
  2. demo1 and aisle success rate: Delta_k > -T_k, Delta_k = candidate_k - r0vp_k,
     T_k = max(2 SE_k, |r0vp_1 - r0vp_2|), SE from d_stage_judge (paired when the scenes match)
Everything else (x_cross success, person collision difference, timeouts, w sign flips) is a record.

Strict (imit): the teacher rule and the policies that imitate it, docs/rl_band_imitation_2026-12-22.md. The two
conditions above and, for both training seeds k:
  3. x_cross success rate: Delta_k > T_k
  4. x_cross timeout rate <= 10 %
ppo_next: a trained policy (not the rule) with 1, 3 and 4 met for both seeds and only 2 failed, the only case that
goes on to PPO.

Use: python person_wait_judge.py r3   <result dir> <pv21 dir> <out.json> <out.md> [candidate ...]
     (default r3a r3b; other candidates, e.g. r3b600 r3b900, are judged by the same criteria)
     python person_wait_judge.py imit <result dir> <pv21 dir> <out.json> <out.md> <candidate ...>
     python person_wait_judge.py diag <diag result dir> <pv21 dir> <out.json> <out.md>
     python person_wait_judge.py pick <mem_try result dir> <out.json>
     (the loss for the memory runs, docs/rl_band_memory_2026-12-23.md 3: only x_cross success of the short runs counts)
"""

from __future__ import annotations

import json
import os
import sys

import d_stage_judge as dsj
import numpy as np

CTRL = "r0vp"
CANDS = ("r3a", "r3b")
LESS_FIRST = ("r3a", "r3b", "r3b600", "r3b900")  # smaller change / less training first: the choice when rates are equal
SEEDS = dsj.SEEDS
CELLS = dsj.CELLS
LIMIT = 0.36  # x_cross person collision rate, both seeds below it
TIMEOUT_LIMIT = 0.10  # strict: x_cross timeout rate, both seeds at most this
DECIDE = ((2, "success", "demo1", "gt_neg"), (2, "success", "aisle", "gt_neg"))
RECORD = (
    ("person_collision", "xcross"), ("success", "xcross"),
    *(("timeout", c) for c in CELLS), *(("flips", c) for c in CELLS),
)
FAR_D_M = 0.70  # diagnosis: the person starts (d) before the rule's 0.65 m stop


def missing(root: str, runs, cells=CELLS, done=True) -> list[str]:
    """Evaluations without episodes.npz, or (done) without the .done that queue.sh writes after exit code 0."""
    need = ("episodes.npz", ".done") if done else ("episodes.npz",)
    dirs = [dsj.eval_dir(root, r, c) for r in runs for c in cells]
    return [d for d in dirs if not all(os.path.isfile(os.path.join(d, f)) for f in need)]


def load_all(root: str, runs, cells=CELLS) -> dict:
    return {(r, c): dsj.load(dsj.eval_dir(root, r, c)) for r in runs for c in cells}


def row(data: dict, cand: str, k: int, metric: str, cell: str) -> dict:
    x, c = data[(f"{cand}_s{k}", cell)], data[(f"{CTRL}_s{k}", cell)]
    c1, c2 = (dsj.rate(data[(f"{CTRL}_s{j}", cell)], metric) for j in SEEDS)
    paired = dsj.same_episodes(x, c)
    delta, se = dsj.compare(x, c, metric, paired)
    return {"cand_name": cand, "seed": k, "metric": metric, "cell": cell, "cand": dsj.rate(x, metric),
            "ctrl": dsj.rate(c, metric), "delta": delta, "se": se, "S": abs(c1 - c2),
            "T": max(2.0 * se, abs(c1 - c2)), "paired": paired}


# ---- R3 ----
def choose(candidates: dict) -> dict | None:
    """The passing candidate and seed to export (section 5): the lower mean x_cross person collision rate; means
    closer than the larger seed spread count as equal, then the first in LESS_FIRST, whatever the order of the arguments. Seed: the lower rate."""
    rates = {n: c["person_collision_xcross"] for n, c in candidates.items() if c["pass"]}
    if not rates:
        return None
    mean = {n: sum(r.values()) / len(r) for n, r in rates.items()}
    best = min(mean, key=mean.get)
    if len(rates) == 2:
        spread = max(abs(r[SEEDS[0]] - r[SEEDS[1]]) for r in rates.values())
        first, second = sorted(mean, key=lambda n: (LESS_FIRST.index(n) if n in LESS_FIRST else len(LESS_FIRST), n))
        if abs(mean[first] - mean[second]) < spread:
            best = first
    return {"candidate": best, "seed": min(rates[best], key=rates[best].get)}


def time_taken(x: dict, c: dict) -> dict:
    """Seconds to the goal in the scenes that both runs finish (paired by env)."""
    both = (x["success"] > 0) & (c["success"] > 0)
    a, b = x["length_s"][both], c["length_s"][both]
    q = lambda v, p: float(np.percentile(v, p)) if len(v) else float("nan")  # noqa: E731
    return {"both": int(both.sum()), "median": q(a, 50), "ctrl_median": q(b, 50), "diff_median": q(a - b, 50),
            "diff_p90": q(a - b, 90), "share_over_2s": float((a - b > 2.0).mean()) if len(a) else float("nan")}


def is_rule(cand: str) -> bool:
    """ruleT, ruleN (docs/rl_person_band_2026-12-22.md 2): an earlier checkpoint with a rule on top."""
    return cand.startswith("rule")


def unseen_hits(d: str) -> tuple[int, int]:
    """(person collisions, those inside the strip with the person unseen) of one evaluation with --person_band watch."""
    z = np.load(os.path.join(d, "episodes.npz"))
    names = [str(x) for x in z["band_names"]]
    hit = (z["code"] == [str(x) for x in z["keys"]].index("collision")) & (
        z["hit_kind"] == [str(x) for x in z["hit_kinds"]].index("mover"))
    has, inside, known = (z["band_end"][:, names.index(c)] > 0 for c in ("has", "inside", "known"))  # no walker, no strip
    return int(hit.sum()), int((hit & has & inside & ~known).sum())


def pick_loss(root: str) -> dict:
    """Huber (0.05) only when its x_cross success beats the squared error by more than 2 SE, both with the new cells."""
    runs = ("mem", "memH", "H", "r0vp")
    data = {r: dsj.load(dsj.eval_dir(root, r, "xcross")) for r in runs}
    if not all(dsj.same_episodes(data["mem"], data[r]) for r in runs):
        raise ValueError("the short runs were not evaluated on the same scenes")
    out = {r: {m: dsj.rate(data[r], m) for m in ("success", "person_collision", "timeout")} for r in runs}
    for r in runs:
        n, bad = unseen_hits(dsj.eval_dir(root, r, "xcross"))
        out[r]["unseen_inside_share"] = bad / n if n else 0.0
    pairs = {f"{a}-{b}": dict(zip(("delta", "se"), dsj.compare(data[a], data[b], "success", True), strict=True))
             for a, b in (("memH", "mem"), ("memH", "H"), ("mem", "r0vp"))}
    gain = pairs["memH-mem"]
    return {"huber": 0.05 if gain["delta"] > 2 * gain["se"] else 0, "runs": out, "success": pairs}


def unseen_inside(root: str, cand: str) -> dict:
    """x_cross person collisions of both seeds together: the share that ended inside the strip (true person) while the
    policy did not see the person (play.py --person_band watch). memory_next: more than half (document, 5)."""
    n = bad = 0
    for k in SEEDS:
        hits, unseen = unseen_hits(dsj.eval_dir(root, f"{cand}_s{k}", "xcross"))
        n, bad = n + hits, bad + unseen
    share = bad / n if n else 0.0
    return {"collisions": n, "unseen_inside": bad, "share": share, "memory_next": share > 0.5}


def held_s(d: str) -> dict:
    """Seconds per episode that the strip rule held the robot."""
    z = np.load(os.path.join(d, "episodes.npz"))
    v = z["band_end"][:, list(z["band_names"]).index("held_s")]
    return {"median": float(np.median(v)), "p90": float(np.percentile(v, 90))}


def judge_r3(root: str, ctrl_root: str, cands=CANDS, strict: bool = False) -> dict:
    gone = missing(ctrl_root, [f"{CTRL}_s{k}" for k in SEEDS], done=False)
    if gone:
        return {"complete": False, "missing": gone, "candidates": {}, "chosen": None}
    data = load_all(ctrl_root, [f"{CTRL}_s{k}" for k in SEEDS])
    out = {"complete": True, "missing": [], "candidates": {}}
    for cand in cands:
        runs = [f"{cand}_s{k}" for k in SEEDS]
        gone = missing(root, runs)
        if not is_rule(cand):
            train = [os.path.join(root, f"t_{r}") for r in runs]
            gone += [d for d in train if not os.path.isfile(os.path.join(d, ".done"))]
        if gone:
            out["complete"] = False
            out["missing"] += gone
            continue
        data.update(load_all(root, runs))
        rates = {k: dsj.rate(data[(f"{cand}_s{k}", "xcross")], "person_collision") for k in SEEDS}
        rows = []
        for num, metric, cell, kind in DECIDE:
            for k in SEEDS:
                r = row(data, cand, k, metric, cell)
                rows.append({"cond": num, **r, "met": dsj.met(r["delta"], r["T"], kind)})
        ok1 = {k: rates[k] < LIMIT for k in SEEDS}
        out["candidates"][cand] = {
            "pass": all(ok1.values()) and all(r["met"] for r in rows),
            "person_collision_xcross": rates, "cond1_by_seed": ok1, "rows": rows,
            "record": [row(data, cand, k, m, c) for m, c in RECORD for k in SEEDS],
            "time": [{"cell": c, "seed": k, **time_taken(data[(f"{cand}_s{k}", c)], data[(f"{CTRL}_s{k}", c)])}
                     for c in CELLS for k in SEEDS if dsj.same_episodes(data[(f"{cand}_s{k}", c)], data[(f"{CTRL}_s{k}", c)])],
        }
        c = out["candidates"][cand]
        rose = {k: r["delta"] > r["T"] for k in SEEDS for r in (row(data, cand, k, "success", "xcross"),)}
        if strict:
            late = {k: dsj.rate(data[(f"{cand}_s{k}", "xcross")], "timeout") for k in SEEDS}
            in_time = {k: v <= TIMEOUT_LIMIT for k, v in late.items()}
            xcross_ok, others_ok = all((*ok1.values(), *rose.values(), *in_time.values())), all(r["met"] for r in rows)
            c.update(rose_by_seed=rose, timeout_xcross=late, timeout_ok_by_seed=in_time,
                     **{"pass": xcross_ok and others_ok, "ppo_next": xcross_ok and not others_ok and not is_rule(cand)})
        if strict and not is_rule(cand):
            c["unseen_inside"] = u = unseen_inside(root, cand)
            u["memory_next"] &= not (c["pass"] or c["ppo_next"])  # 5: only a failed policy, after the PPO step if that applies
        if is_rule(cand):
            c["xcross_success_rose"] = all(rose.values())
            c["held_s"] = {(c, k): held_s(dsj.eval_dir(root, f"{cand}_s{k}", c)) for c in CELLS for k in SEEDS}
    trained = {n: c for n, c in out["candidates"].items() if not is_rule(n)}
    out["chosen"] = choose(trained) if out["complete"] else None  # every candidate judged; a rule has nothing to export
    return out


def md_rows(rows, decide: bool) -> list[str]:
    head = "| metric | cell | seed | candidate | r0vp | Delta | SE | S | T | paired |" + (" met |" if decide else "")
    out = [head, "|" + "---|" * (head.count("|") - 1)]
    for r in rows:
        m = r["metric"]
        v = (lambda x: f"{x:.2f}") if m == "flips" else (lambda x: f"{100 * x:.2f} %")
        f = [dsj.fmt(r[k], m).lstrip("+") for k in ("se", "S", "T")]
        out.append(f"| {m} | {r['cell']} | {r['seed']} | {v(r['cand'])} | {v(r['ctrl'])} | {dsj.fmt(r['delta'], m)} | "
                   f"{' | '.join(f)} | {'yes' if r['paired'] else 'no'} |" + (f" {'O' if r['met'] else 'X'} |" if decide else ""))
    return out


def md_r3(res: dict) -> str:
    lines = ["# R3 judge (rule: docs/rl_person_wait_2026-12-22.md)", "",
             "Rates, Delta, SE, S and T in percentage points; w sign flips per minute."]
    for cand, c in res["candidates"].items():
        lines += ["", f"## {cand}: {'PASS' if c['pass'] else 'FAIL'}", ""]
        for k in SEEDS:
            lines.append(f"- x_cross person collision seed {k}: {100 * c['person_collision_xcross'][k]:.2f} % "
                         f"(< {100 * LIMIT:.0f} %: {'O' if c['cond1_by_seed'][k] else 'X'})")
        if "ppo_next" in c:
            lines += [f"- x_cross success rose by more than T, seed {k}: {'O' if c['rose_by_seed'][k] else 'X'}" for k in SEEDS]
            lines += [f"- x_cross timeouts seed {k}: {100 * c['timeout_xcross'][k]:.2f} % (<= {100 * TIMEOUT_LIMIT:.0f} %: "
                      f"{'O' if c['timeout_ok_by_seed'][k] else 'X'})" for k in SEEDS]
            lines.append(f"- a policy where only demo1 or aisle failed (go on to PPO): {'yes' if c['ppo_next'] else 'no'}")
            if "unseen_inside" in c:
                u = c["unseen_inside"]
                lines.append(f"- x_cross person collisions inside the strip with the person unseen, both seeds: {u['unseen_inside']} of "
                             f"{u['collisions']} ({100 * u['share']:.1f} %); go on to the memory step: {'yes' if u['memory_next'] else 'no'}")
        elif "held_s" in c:
            lines.append("- x_cross success rose by more than T for both seeds: " + (
                "O" if c["xcross_success_rose"] else
                "X (it passes, but the fewer collisions became timeouts, not arrivals)" if c["pass"] else "X"))
        if "held_s" in c:
            lines += [f"- held by the rule, {cell} seed {k}: median {h['median']:.1f} s, p90 {h['p90']:.1f} s"
                      for (cell, k), h in c["held_s"].items()]
        lines += ["", *md_rows(c["rows"], True), "", "Record only:", "", *md_rows(c["record"], False)]
        lines += ["", "Time taken in the scenes both finish (s):", "",
                  "| cell | seed | scenes | candidate median | r0vp median | median difference | p90 difference | share > 2 s longer |",
                  "|" + "---|" * 8]
        lines += [f"| {t['cell']} | {t['seed']} | {t['both']} | {t['median']:.1f} | {t['ctrl_median']:.1f} | {t['diff_median']:+.2f} | "
                  f"{t['diff_p90']:+.2f} | {100 * t['share_over_2s']:.1f} % |" for t in c["time"]]
    if res["chosen"]:
        lines += ["", f"Chosen (section 5): {res['chosen']['candidate']} seed {res['chosen']['seed']}"]
    if res["missing"]:
        lines += ["", "Missing or unfinished evaluations:", ""] + [f"- `{d}`" for d in res["missing"]]
    return "\n".join(lines) + "\n"


# ---- diagnosis: speed cells at 0, stop-and-wait rule on top of the same checkpoints (x_cross only) ----
def person_start(d: str) -> tuple[np.ndarray, np.ndarray]:
    """(start distance d, person never started) in env order."""
    z = np.load(os.path.join(d, "episodes.npz"))
    order = np.argsort(z["env"], kind="stable")
    return z["splus_d"][order], z["splus_waiting"][order]


def part(x: dict, c: dict, sel: np.ndarray, waiting: np.ndarray) -> dict:
    diff = x["person_collision"][sel] - c["person_collision"][sel]
    now, new = float(c["person_collision"][sel].mean()), float(x["person_collision"][sel].mean())
    return {"episodes": int(sel.sum()), "collision_now": now, "collision": new, "delta": new - now,
            "se": float(np.std(diff, ddof=1) / np.sqrt(sel.sum())),
            "avoided_share": (now - new) / now if now > 0 else None,
            "success_now": float(c["success"][sel].mean()), "success": float(x["success"][sel].mean()),
            "timeout_now": float(c["timeout"][sel].mean()), "timeout": float(x["timeout"][sel].mean()),
            "timeout_person_never_started": float((x["timeout"][sel] * waiting[sel]).mean())}


def judge_diag(root: str, ctrl_root: str) -> dict:
    runs = [f"{r}_s{k}" for r in ("vel0", "rule") for k in SEEDS] + ["same_s1"]
    gone = missing(root, runs, ("xcross",)) + missing(ctrl_root, [f"{CTRL}_s{k}" for k in SEEDS], ("xcross",), done=False)
    if gone:
        return {"complete": False, "missing": gone}
    data = load_all(root, runs, ("xcross",))
    data.update(load_all(ctrl_root, [f"{CTRL}_s{k}" for k in SEEDS], ("xcross",)))
    out = {"complete": True, "runs": {}}
    for run in runs:
        k = int(run[-1])
        x, c = data[(run, "xcross")], data[(f"{CTRL}_s{k}", "xcross")]
        if not dsj.same_episodes(x, c):
            raise ValueError(f"{run}: the first scenes differ from {CTRL}_s{k}")
        d, waiting = person_start(dsj.eval_dir(root, run, "xcross"))
        far = d >= FAR_D_M
        delta, se = dsj.compare(x, c, "flips", True)
        out["runs"][run] = {
            "all": part(x, c, np.ones(len(d), bool), waiting), "d_far": part(x, c, far, waiting),
            "d_near": part(x, c, ~far, waiting), "flips": dsj.rate(x, "flips"), "flips_delta": delta, "flips_se": se,
        }
    return out


def md_diag(res: dict) -> str:
    if not res["complete"]:
        return "# Diagnosis\n\nMissing:\n\n" + "\n".join(f"- `{d}`" for d in res["missing"]) + "\n"
    p = lambda v: "-" if v is None else f"{100 * v:.2f}"  # noqa: E731
    lines = ["# x_cross diagnosis of the two speed policies (percent, paired with the same seed's 12-22 run)", "",
             f"d_far: the person starts at d >= {FAR_D_M} m, before the rule's 0.65 m stop. d_near: the rest.", "",
             "| run | part | episodes | collision now | collision | Delta | 2 SE | avoided share | success now | success | "
             "timeout now | timeout | of it, person never started |", "|" + "---|" * 13]
    for run, r in res["runs"].items():
        for name in ("all", "d_far", "d_near"):
            q = r[name]
            lines.append(f"| {run} | {name} | {q['episodes']} | {p(q['collision_now'])} | {p(q['collision'])} | "
                         f"{100 * q['delta']:+.2f} | {200 * q['se']:.2f} | {p(q['avoided_share'])} | {p(q['success_now'])} | "
                         f"{p(q['success'])} | {p(q['timeout_now'])} | {p(q['timeout'])} | {p(q['timeout_person_never_started'])} |")
    lines += ["", "w sign flips per minute:", ""]
    lines += [f"- {run}: {r['flips']:.2f} (Delta {r['flips_delta']:+.2f}, SE {r['flips_se']:.2f})" for run, r in res["runs"].items()]
    return "\n".join(lines) + "\n"


def main(argv):
    if len(argv) == 4 and argv[1] == "pick":
        res = pick_loss(argv[2])
        with open(argv[3], "w", encoding="utf-8") as f:
            json.dump(res, f, indent=1)
        print(json.dumps(res, indent=1))
        return 0
    if len(argv) < 6 or argv[1] not in ("r3", "imit", "diag") or (argv[1] == "imit" and len(argv) < 7) or (argv[1] == "diag" and len(argv) != 6):
        raise SystemExit(__doc__)
    md = md_diag if argv[1] == "diag" else md_r3
    res = (judge_diag(argv[2], argv[3]) if argv[1] == "diag" else
           judge_r3(argv[2], argv[3], tuple(argv[6:]) or CANDS, strict=argv[1] == "imit"))
    text = md(res)
    with open(argv[4], "w", encoding="utf-8") as f:
        for c in res.get("candidates", {}).values():
            if "held_s" in c:
                c["held_s"] = {f"{cell}_s{k}": h for (cell, k), h in c["held_s"].items()}
        json.dump(res, f, indent=1, ensure_ascii=False, default=bool)
    with open(argv[5], "w", encoding="utf-8") as f:
        f.write(text)
    print(text)
    return 0 if res["complete"] else 3  # 3: runs still missing (1 is a Python error)


if __name__ == "__main__":
    sys.exit(main(sys.argv))
