"""3단계 판정 (plan_escape.md 4절). 보류 갇힌 자세 평가 넷을 같은 행(stuck_row)끼리 짝지어 견준다.

    python esc_judge.py <R> <후보 E0|E1|E1B|E2> [out.json] [out.md]

R 안의 e_old_held, e_rule_held, e_<후보>_s1_held, e_<후보>_s2_held 를 읽는다.
- 빠져나온 비율 E: stuck_escape_s <= escape_s (eval.json 의 by_stuck_kind.all_stuck.escape_rate 와 같은 정의)
- 접촉 K: 결과가 collision 인 비율
- 대조 C(기존, 룰)마다 seed k 마다 Delta_k = X_k - C, T_k = max(2 SE_k, S_X), S_X = |X_1 - X_2|,
  SE_k = 행별 차이의 표준편차 / sqrt(n). 합격: E 는 Delta_k > T_k, K 는 Delta_k < T_k, 8줄 모두.
"""

import json
import math
import os
import sys

import numpy as np

SEEDS = (1, 2)
CONTROLS = ("old", "rule")
ESCAPE_S = 10.0  # ArenaSpec.escape_s (Nav2 movement_time_allowance)


def load(d: str) -> dict:
    ep = np.load(os.path.join(d, "episodes.npz"))
    with open(os.path.join(d, "eval.json"), encoding="utf-8") as f:
        ev = json.load(f)
    keys = [str(k) for k in ep["keys"]]
    kind = ep["stuck_kind"]
    sel = kind >= 0
    row, esc, code = ep["stuck_row"][sel], ep["stuck_escape_s"][sel].astype(float), ep["code"][sel]
    order = np.argsort(row, kind="stable")
    row, esc, code = row[order], esc[order], code[order]
    if len(np.unique(row)) != len(row):
        raise ValueError(f"{d}: a stuck row was evaluated more than once")
    e = (esc <= ESCAPE_S).astype(float)  # 아래에서 eval.json 의 escape_rate 와 같은지 확인한다
    k = (code == keys.index("collision")).astype(float)
    want = ev["by_stuck_kind"]["all_stuck"]
    if abs(e.mean() - want["escape_rate"]) > 1e-4 or abs(k.mean() - want["collision"]) > 1e-4:
        raise ValueError(f"{d}: recomputed rates differ from eval.json by_stuck_kind")
    return {"dir": d, "row": row, "E": e, "K": k, "table": ev.get("stuck_table"), "policy": ev.get("policy")}


def pair(x: dict, c: dict, metric: str) -> tuple[float, float]:
    """(Delta, 짝 SE). 두 평가의 행 집합이 같아야 한다."""
    if not np.array_equal(x["row"], c["row"]):
        raise ValueError(f"rows differ: {x['dir']} vs {c['dir']}")
    diff = x[metric] - c[metric]
    se = float(diff.std(ddof=1) / math.sqrt(len(diff))) if len(diff) > 1 else 0.0
    return float(diff.mean()), se


def judge(data: dict) -> dict:
    """data: {'old', 'rule', 's1', 's2'} -> 결과."""
    tables = {n: d["table"] for n, d in data.items()}
    if len(set(map(str, tables.values()))) != 1:
        return {"verdict": "not judged", "why": "stuck_table differs", "tables": tables}
    rows = []
    for metric in ("E", "K"):
        s_x = abs(data["s1"][metric].mean() - data["s2"][metric].mean())
        for ctrl in CONTROLS:
            for k in SEEDS:
                delta, se = pair(data[f"s{k}"], data[ctrl], metric)
                t = max(2.0 * se, s_x)
                met = delta > t if metric == "E" else delta < t
                rows.append({"metric": metric, "control": ctrl, "seed": k,
                             "cand": float(data[f"s{k}"][metric].mean()), "ctrl": float(data[ctrl][metric].mean()),
                             "delta": delta, "se": se, "S": s_x, "T": t, "met": bool(met)})
    return {"verdict": "pass" if all(r["met"] for r in rows) else "fail", "rows": rows,
            "n": int(len(data["old"]["row"])), "table": tables["old"]}


def to_md(res: dict, cand: str) -> str:
    if "rows" not in res:
        return f"판정 못 함: {res['why']}\n"
    out = [f"후보 {cand}, 보류 자세 {res['n']}행, 판정 **{res['verdict']}**", "",
           "| 지표 | 대조 | seed | 새 정책 | 대조 | Δ | 2SE | S | T | 충족 |", "|---|---|---|---|---|---|---|---|---|---|"]
    name = {"E": "빠져나온 비율", "K": "접촉"}
    for r in res["rows"]:
        out.append(f"| {name[r['metric']]} | {r['control']} | {r['seed']} | {100 * r['cand']:.2f} % | {100 * r['ctrl']:.2f} % "
                   f"| {100 * r['delta']:+.2f} | {200 * r['se']:.2f} | {100 * r['S']:.2f} | {100 * r['T']:.2f} | "
                   f"{'예' if r['met'] else '아니오'} |")
    return "\n".join(out) + "\n"


def main(argv):
    root, cand = argv[1], argv[2]
    names = {"old": "e_old_held", "rule": "e_rule_held", "s1": f"e_{cand}_s1_held", "s2": f"e_{cand}_s2_held"}
    data = {n: load(os.path.join(root, d)) for n, d in names.items()}
    res = judge(data)
    if len(argv) > 3:
        with open(argv[3], "w", encoding="utf-8") as f:
            json.dump(res, f, indent=1)
    md = to_md(res, cand)
    if len(argv) > 4:
        with open(argv[4], "w", encoding="utf-8") as f:
            f.write(md)
    print(md)
    return 0 if res["verdict"] == "pass" else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv))
