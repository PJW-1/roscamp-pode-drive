"""Person velocity runs (R0 + V + velocity, "r0vp") against the 12-02 runs R0 and R0+V, which are not
retrained. Pass rule (user, 2026-12-21; docs/rl_person_velocity_2026-12-21.md section 5), for each
control C in {R0, R0+V} and each training seed k in {1, 2}:
  1. x_cross person collision rate: Delta_k < -T_k
  2. demo1 and aisle success rate:  Delta_k > -T_k
with Delta_k = X_k - C_k, T_k = max(2 SE_k, S_C), S_C = |C_1 - C_2| (same metric, same cell), SE from
d_stage_judge (paired when the env sets and first-episode scene hashes match, else independent).
Timeout and w sign flips are reported for reference and do not decide the verdict. No Isaac needed.

Use: python person_vel_judge.py <new result dir> <d12 dir> <out.json> <out.md>
"""

from __future__ import annotations

import json
import os
import sys

import d_stage_judge as dsj

CAND = "r0vp"
CONTROLS = ("r0", "r0v")
SEEDS = dsj.SEEDS
CELLS = dsj.CELLS
DECIDE = (
    (1, "person_collision", "xcross", "lt_neg"),
    (2, "success", "demo1", "gt_neg"),
    (2, "success", "aisle", "gt_neg"),
)
REFERENCE = (
    *((3, "timeout", c, "lt_pos") for c in CELLS),
    *((4, "flips", c, "lt_pos") for c in CELLS),
)


def missing(new_root: str, ctrl_root: str) -> list[str]:
    want = [(new_root, f"{CAND}_s{k}") for k in SEEDS]
    want += [(ctrl_root, f"{c}_s{k}") for c in CONTROLS for k in SEEDS]
    out = []
    for root, run in want:
        for cell in CELLS:
            d = dsj.eval_dir(root, run, cell)
            if not os.path.isfile(os.path.join(d, "episodes.npz")):
                out.append(d)
    return out


def rows_for(data: dict, ctrl: str, conditions) -> list[dict]:
    rows = []
    for num, metric, cell, kind in conditions:
        c1, c2 = (data[(f"{ctrl}_s{k}", cell)] for k in SEEDS)
        s = abs(dsj.rate(c1, metric) - dsj.rate(c2, metric))
        for k in SEEDS:
            x, c = data[(f"{CAND}_s{k}", cell)], data[(f"{ctrl}_s{k}", cell)]
            paired = dsj.same_episodes(x, c)
            delta, se = dsj.compare(x, c, metric, paired)
            t = max(2.0 * se, s)
            rows.append({"cond": num, "metric": metric, "cell": cell, "seed": k, "control": ctrl,
                         "cand": dsj.rate(x, metric), "ctrl": dsj.rate(c, metric), "delta": delta,
                         "se": se, "S": s, "T": t, "paired": paired, "met": dsj.met(delta, t, kind)})
    return rows


def judge(new_root: str, ctrl_root: str) -> dict:
    gone = missing(new_root, ctrl_root)
    if gone:
        return {"complete": False, "missing": gone}
    data = {}
    for k in SEEDS:
        for cell in CELLS:
            data[(f"{CAND}_s{k}", cell)] = dsj.load(dsj.eval_dir(new_root, f"{CAND}_s{k}", cell))
            for c in CONTROLS:
                data[(f"{c}_s{k}", cell)] = dsj.load(dsj.eval_dir(ctrl_root, f"{c}_s{k}", cell))
    decide = [r for c in CONTROLS for r in rows_for(data, c, DECIDE)]
    reference = [r for c in CONTROLS for r in rows_for(data, c, REFERENCE)]
    notes = []
    unpaired = sorted({f"{r['control']}/{r['cell']}/seed {r['seed']}" for r in decide if not r["paired"]})
    if unpaired:
        notes.append("not paired (env set or first-episode scene hash differs): " + ", ".join(unpaired))
    ties = [r for r in decide if r["cond"] > 1 and r["delta"] == 0.0 and r["T"] == 0.0]
    if ties:
        notes.append("Delta = 0 and T = 0 rows fail by the strict inequality (as in d12): "
                     + ", ".join(f"{r['control']}/{r['metric']}/{r['cell']}/seed {r['seed']}" for r in ties))
    ok = all(r["met"] for r in decide)
    return {"complete": True, "pass": bool(ok), "verdict": "PASS" if ok else "FAIL",
            "rows": decide, "reference_rows": reference, "notes": notes}


def md_rows(rows) -> list[str]:
    out = ["| cond | metric | cell | control | seed | cand | ctrl | Delta | SE | S | T | paired | met |",
           "|---|---|---|---|---|---|---|---|---|---|---|---|---|"]
    for r in rows:
        m = r["metric"]
        v = (lambda x: f"{x:.2f}") if m == "flips" else (lambda x: f"{100 * x:.2f} %")
        out.append(
            f"| {r['cond']} | {m} | {r['cell']} | {r['control']} | {r['seed']} | {v(r['cand'])} | "
            f"{v(r['ctrl'])} | {dsj.fmt(r['delta'], m)} | {dsj.fmt(r['se'], m).lstrip('+')} | "
            f"{dsj.fmt(r['S'], m).lstrip('+')} | {dsj.fmt(r['T'], m).lstrip('+')} | "
            f"{'yes' if r['paired'] else 'no'} | {'O' if r['met'] else 'X'} |")
    return out


def to_md(res: dict) -> str:
    if not res["complete"]:
        return "# Person velocity judge\n\nNot judged: evaluations missing:\n\n" + "\n".join(
            f"- `{d}`" for d in res["missing"]) + "\n"
    lines = ["# Person velocity judge (rule: docs/rl_person_velocity_2026-12-21.md section 5)", "",
             "Rates, Delta, SE, S and T in percentage points; w sign flips per minute.", "",
             f"## Verdict: {res['verdict']} (R0+V+vel vs R0 and vs R0+V, both seeds)", ""]
    lines += md_rows(res["rows"])
    lines += ["", "## Reference only (not in the verdict): timeouts and w sign flips", ""]
    lines += md_rows(res["reference_rows"])
    if res["notes"]:
        lines += ["", "## Notes", ""] + [f"- {n}" for n in res["notes"]]
    return "\n".join(lines) + "\n"


def main(argv):
    if len(argv) != 5:
        raise SystemExit(__doc__)
    res = judge(argv[1], argv[2])
    with open(argv[3], "w", encoding="utf-8") as f:
        json.dump(res, f, indent=1, ensure_ascii=False, default=bool)
    with open(argv[4], "w", encoding="utf-8") as f:
        f.write(to_md(res))
    print(to_md(res))
    return 0 if res["complete"] else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv))
