"""RL D단계 (합친 방식) 판정: {R0, R2} × {V 없음, V 있음} × 학습 seed {1, 2} 의 평가 결과를 미리 정한 기준
(docs/rl_vision_d_stage_2026-12-02.md 3절, 계획 7-1 · 7-2 · 7-3) 으로 읽는다. Isaac 불필요.

판 이름: 학습 t_<판>, 평가 e_<판>_<칸>. 판 = r0_s1, r2_s1, r0v_s1, r2v_s1, r0_s2, ... 칸 = xcross, demo1, aisle.
지표 (칸마다 4096 에피소드, env 마다 첫 에피소드 하나):
  x_cross 사람 충돌률 = 충돌이고 충돌 순간 가장 가까운 것이 mover (x_cross 는 사람만 있음),
  성공률, 시간 초과 비율, w 부호 바뀜 (회/분 = 60 × 합 / 주행 시간 합).
비교 (계획 7-1): 두 평가의 env 집합과 env 마다 첫 에피소드 초기 장면 해시가 모두 같으면 에피소드 짝 SE, 아니면
독립 SE. w 부호 바뀜은 비율이라 에피소드를 다시 뽑는 부트스트랩 SE (짝이면 같은 에피소드를 두 판에서 함께).
문턱 T_k = max(2 SE_k, S), S = 대조 두 판 (학습 seed 1, 2) 의 같은 지표 · 같은 칸 값 차이의 절댓값.

사용: python d_stage_judge.py judge <결과 폴더> <out.json> <out.md>
      python d_stage_judge.py first50 <학습 폴더>    (첫 50번의 value loss 와 성공률을 first50.json 으로)
"""

from __future__ import annotations

import csv
import json
import os
import re
import sys

import numpy as np

SEEDS = (1, 2)
CELLS = ("xcross", "demo1", "aisle")
N_BOOT = 2000
BOOT_SEED = 0
REWARDS = ("r0", "r2")


def run_name(reward: str, vision: bool, seed: int) -> str:
    return f"{reward}{'v' if vision else ''}_s{seed}"


def eval_dir(root: str, run: str, cell: str) -> str:
    return os.path.join(root, f"e_{run}_{cell}")


# ---- 평가 읽기 ----
def load(d: str) -> dict:
    """episodes.npz 를 env 번호 순서로. 지표별 에피소드 값과 장면 해시."""
    z = np.load(os.path.join(d, "episodes.npz"), allow_pickle=False)
    order = np.argsort(z["env"], kind="stable")
    env = z["env"][order]
    if len(np.unique(env)) != len(env):
        raise ValueError(f"{d}: more than one episode per env")
    keys = [str(k) for k in z["keys"]]
    code = z["code"][order]
    kinds = [str(k) for k in z["hit_kinds"]]
    hit = z["hit_kind"][order]
    coll = code == keys.index("collision")
    scene = z["env_scene_hash"][env] if "env_scene_hash" in z.files else None
    return {
        "env": env,
        "person_collision": (coll & (hit == kinds.index("mover"))).astype(float),
        "success": (code == keys.index("success")).astype(float),
        "timeout": (code == keys.index("timeout")).astype(float),
        "flips": z["flips"][order].astype(float),
        "length_s": z["length_s"][order].astype(float),
        "scene": scene,
    }


def same_episodes(a: dict, b: dict) -> bool:
    """env 집합과 env 마다 첫 에피소드 초기 장면 해시가 모두 같은가 (해시가 없으면 같다고 보지 않음)."""
    if a["scene"] is None or b["scene"] is None:
        return False
    return np.array_equal(a["env"], b["env"]) and np.array_equal(a["scene"], b["scene"])


def rate(r: dict, metric: str) -> float:
    if metric == "flips":
        return float(60.0 * r["flips"].sum() / r["length_s"].sum())
    return float(r[metric].mean())


def compare(a: dict, b: dict, metric: str, paired: bool) -> tuple[float, float]:
    """(a - b, SE). 비율 지표는 %p 가 아니라 비율 그대로 (0~1), w 부호 바뀜은 회/분."""
    diff = rate(a, metric) - rate(b, metric)
    if metric == "flips":
        rng = np.random.default_rng(BOOT_SEED)
        na, nb = len(a["env"]), len(b["env"])
        out = np.empty(N_BOOT)
        for i in range(N_BOOT):
            ia = rng.integers(0, na, na)
            ib = ia if paired else rng.integers(0, nb, nb)
            out[i] = (60.0 * a["flips"][ia].sum() / a["length_s"][ia].sum()
                      - 60.0 * b["flips"][ib].sum() / b["length_s"][ib].sum())
        return diff, float(np.std(out))
    x, y = a[metric], b[metric]
    if paired:
        d = x - y
        return diff, float(np.std(d, ddof=1) / np.sqrt(len(d)))
    return diff, float(np.sqrt(np.var(x, ddof=1) / len(x) + np.var(y, ddof=1) / len(y)))


# ---- 판정 ----
# (조건 번호, 지표, 칸, 방향): "lt" 는 Δ < 경계, "gt" 는 Δ > 경계
CONDITIONS = (
    (1, "person_collision", "xcross", "lt_neg"),
    (2, "success", "demo1", "gt_neg"),
    (2, "success", "aisle", "gt_neg"),
    *((3, "timeout", c, "lt_pos") for c in CELLS),
    *((4, "flips", c, "lt_pos") for c in CELLS),
)


def met(delta: float, t: float, kind: str) -> bool:
    """조건 하나, 계획의 엄격한 부등호 그대로. 두 판이 똑같아 Δ = 0, T = 0 이면 "나빠지지 않음" 도 못
    채운다 (기준 문서 3-4절: 사용자에게 물을 것. 판정 md 가 그런 줄을 따로 적는다)."""
    if kind == "lt_neg":
        return delta < -t
    if kind == "gt_neg":
        return delta > -t
    return delta < t


def judge_pair(data: dict, cand: tuple, ctrl: tuple) -> dict:
    """후보 (보상, V) 대 대조 (보상, V) 의 seed 별 조건 1~4. data[(run, cell)] = load 결과."""
    rows, ok_all, cond1 = [], True, {}
    for num, metric, cell, kind in CONDITIONS:
        c1, c2 = (data[(run_name(*ctrl, k), cell)] for k in SEEDS)
        s = abs(rate(c1, metric) - rate(c2, metric))
        for k in SEEDS:
            x, c = data[(run_name(*cand, k), cell)], data[(run_name(*ctrl, k), cell)]
            paired = same_episodes(x, c)
            delta, se = compare(x, c, metric, paired)
            t = max(2.0 * se, s)
            good = met(delta, t, kind)
            ok_all &= good
            if num == 1:
                cond1[k] = good
            rows.append({"cond": num, "metric": metric, "cell": cell, "seed": k,
                         "cand": rate(x, metric), "ctrl": rate(c, metric), "delta": delta, "se": se,
                         "S": s, "T": t, "paired": paired, "met": good})
    one_seed = sum(cond1.values()) == 1
    return {"pass": bool(ok_all), "rows": rows, "cond1_by_seed": cond1,
            "seed3_allowed": one_seed}


def missing(root: str) -> list[str]:
    out = []
    for r in REWARDS:
        for v in (False, True):
            for k in SEEDS:
                for c in CELLS:
                    d = eval_dir(root, run_name(r, v, k), c)
                    if not os.path.isfile(os.path.join(d, "episodes.npz")):
                        out.append(d)
    return out


def judge(root: str) -> dict:
    gone = missing(root)
    if gone:
        return {"complete": False, "missing": gone}
    data = {}
    for r in REWARDS:
        for v in (False, True):
            for k in SEEDS:
                for c in CELLS:
                    run = run_name(r, v, k)
                    data[(run, c)] = load(eval_dir(root, run, c))
    reward = judge_pair(data, ("r2", False), ("r0", False))
    chosen = "r2" if reward["pass"] else "r0"
    other = "r0" if chosen == "r2" else "r2"
    vision = judge_pair(data, (chosen, True), (chosen, False))
    vision_ref = judge_pair(data, (other, True), (other, False))
    notes = []
    if reward["seed3_allowed"]:
        notes.append("보상: 한 seed 만 1번을 채움 -> '통과 아님'. 계획 7-2 에 따라 R0 · R2 에 seed 3 을 한 판씩 더 "
                     "돌릴 수 있다 (세 seed 모두 1~4 를 채워야 통과)")
    if chosen == "r2":
        notes.append("고른 보상 R2: 계획 7-2 마지막 줄에 따라 R2 와 R0 의 rand · head 평가로 2번 기준을 더 본다 "
                     "(이 큐에는 없음). 실패하면 고른 것을 취소한다")
    if vision["seed3_allowed"]:
        notes.append("비전: 한 seed 만 1번을 채움 -> '도움이 된다' 아님")
    for name, part in (("보상", reward), ("비전", vision)):
        ties = [r for r in part["rows"] if r["cond"] > 1 and r["delta"] == 0.0 and r["T"] == 0.0]
        if ties:
            where = ", ".join(f"{r['metric']}/{r['cell']}/seed {r['seed']}" for r in ties)
            notes.append(f"{name}: 두 판이 똑같아 Δ = 0, T = 0 인 줄이 있어 엄격한 부등호로 '채우지 못함' 이 됐다 "
                         f"({where}). 기준 문서 3-4절의 사용자 확인 사항")
    return {
        "complete": True,
        "reward": {"verdict": "R2 통과" if reward["pass"] else "R2 통과 아님", **reward},
        "chosen_reward": chosen.upper(),
        "vision": {"verdict": "비전이 도움이 된다" if vision["pass"] else "비전이 도움이 된다고 볼 수 없다",
                   "compare": f"{chosen.upper()}+V vs {chosen.upper()}", **vision},
        "vision_reference_other_reward": {"compare": f"{other.upper()}+V vs {other.upper()} (참고, 판정에 안 씀)",
                                          "pass": vision_ref["pass"], "rows": vision_ref["rows"]},
        "notes": notes,
    }


def fmt(x: float, metric: str) -> str:
    return f"{x:+.2f}" if metric == "flips" else f"{100 * x:+.2f}"


def md_rows(rows) -> list[str]:
    out = ["| 조건 | 지표 | 칸 | seed | 후보 | 대조 | Δ | SE | S | T | 짝 | 채움 |",
           "|---|---|---|---|---|---|---|---|---|---|---|---|"]
    for r in rows:
        m = r["metric"]
        v = (lambda x: f"{x:.2f}") if m == "flips" else (lambda x: f"{100 * x:.2f} %")
        out.append(
            f"| {r['cond']} | {m} | {r['cell']} | {r['seed']} | {v(r['cand'])} | {v(r['ctrl'])} | "
            f"{fmt(r['delta'], m)} | {fmt(r['se'], m).lstrip('+')} | {fmt(r['S'], m).lstrip('+')} | "
            f"{fmt(r['T'], m).lstrip('+')} | {'예' if r['paired'] else '아니오'} | {'O' if r['met'] else 'X'} |"
        )
    return out


def to_md(res: dict, first: dict | None = None) -> str:
    if not res["complete"]:
        return "# D단계 판정\n\n평가가 다 없어 판정하지 않았다. 없는 폴더:\n\n" + "\n".join(
            f"- `{d}`" for d in res["missing"]) + "\n"
    lines = ["# D단계 판정 (기준: docs/rl_vision_d_stage_2026-12-02.md 3절)", "",
             "비율 지표의 값 · Δ · SE · S · T 는 %p, w 부호 바뀜은 회/분이다.", "",
             f"## 보상: {res['reward']['verdict']} -> 고른 보상 {res['chosen_reward']}", ""]
    lines += md_rows(res["reward"]["rows"])
    lines += ["", f"## 비전 ({res['vision']['compare']}): {res['vision']['verdict']}", ""]
    lines += md_rows(res["vision"]["rows"])
    ref = res["vision_reference_other_reward"]
    lines += ["", f"## 참고: {ref['compare']} -> 조건 {'모두 채움' if ref['pass'] else '다 채우지 못함'}", ""]
    lines += md_rows(ref["rows"])
    if res["notes"]:
        lines += ["", "## 메모", ""] + [f"- {n}" for n in res["notes"]]
    if first:
        lines += ["", "## 학습 첫 50번", "", "| 판 | value loss 평균 (1~10번) | value loss 평균 (41~50번) | "
                  "성공률 평균 (1~10번) | 성공률 평균 (41~50번) |", "|---|---|---|---|---|"]
        for run, f in first.items():
            if f is None:
                lines.append(f"| {run} | 없음 | | | |")
                continue
            vl, sr = f["value_loss"], f["success_rate"]

            def avg(x, a, b):
                y = x[a:b]
                return f"{np.mean(y):.3f}" if len(y) else ""

            lines.append(f"| {run} | {avg(vl, 0, 10)} | {avg(vl, 40, 50)} | {avg(sr, 0, 10)} | {avg(sr, 40, 50)} |")
    return "\n".join(lines) + "\n"


# ---- 학습 첫 50번 ----
VALUE_LOSS = re.compile(r"Mean value loss:\s*([-+0-9.eE]+)")


def first50(run_dir: str, n: int = 50) -> dict:
    """stdout.log 의 rsl_rl "Mean value loss" 와 metrics.csv 의 success_rate 첫 n 개."""
    with open(os.path.join(run_dir, "stdout.log"), encoding="utf-8", errors="replace") as f:
        vl = [float(m.group(1)) for m in VALUE_LOSS.finditer(f.read())][:n]
    with open(os.path.join(run_dir, "metrics.csv"), encoding="utf-8") as f:
        sr = [float(r["success_rate"]) for r in csv.DictReader(f)][:n]
    return {"value_loss": vl, "success_rate": sr}


def main(argv):
    if argv[1] == "first50":
        out = first50(argv[2])
        with open(os.path.join(argv[2], "first50.json"), "w", encoding="utf-8") as f:
            json.dump(out, f, indent=1)
        return 0
    if argv[1] == "judge":
        root = argv[2]
        res = judge(root)
        first = {}
        for r in REWARDS:
            for v in (False, True):
                for k in SEEDS:
                    run = run_name(r, v, k)
                    p = os.path.join(root, f"t_{run}", "first50.json")
                    first[run] = json.load(open(p, encoding="utf-8")) if os.path.isfile(p) else None
        res["first50"] = first
        with open(argv[3], "w", encoding="utf-8") as f:
            json.dump(res, f, indent=1, ensure_ascii=False, default=bool)
        with open(argv[4], "w", encoding="utf-8") as f:
            f.write(to_md(res, first))
        print(to_md(res, first))
        return 0
    raise SystemExit(__doc__)


if __name__ == "__main__":
    sys.exit(main(sys.argv))
