"""배운 정책의 Isaac 판정 (../rl_person_fusion_2026-12-23.md 3.3절). Isaac 없이 돈다.
    python docs/rl_person_fusion_2026-12-23/learn_judge.py <학습 ROOT/runs> <규칙 ROOT/runs> <out.md> <imit|reward> <both|carry|clean>
"""

from __future__ import annotations

import json
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import judge as J  # noqa: E402

CARRY, CLEAN = ("carry_xcross", "carry_demo1", "carry_aisle"), ("clean_xcross",)


def why_not(learn, rule, name, cells):
    """판정할 수 없는 까닭: 빠진 판, 판 수, 섞인 커밋, 다른 체크포인트. 판정할 수 있으면 빈 글."""
    begin = r"/r0vpf_s%d\.pt"  # (폴더, 이름, 방식, 체크포인트)
    need = [(learn, f"{c}_{name}", "none", rf"/t_{name}_s%d/model_\d+\.pt") for c in cells]
    need += [(learn, f"{c}_start", "none", begin) for c in cells if c in CARRY[1:]]
    need += [(learn, f"{c}_teacher", "table", begin) for c in cells if c in CARRY]
    need += [(rule, f"{c}_{a}", a, "") for c in cells if c.endswith("xcross") for a in (("stop3", "table") if c in CLEAN else ("stop3",))]
    src = {learn: set(), rule: set()}
    left = [f"{n}_s{s}" for root, n, _, _ in need for s in J.SEEDS if not os.path.isfile(os.path.join(root, f"{n}_s{s}", ".done"))]
    if left:
        return f"빠진 판 {left}"
    for root, n, arm, ckpt in need:
        for s in J.SEEDS:
            commit, ev = J.read(root, f"{n}_s{s}")
            src[root].add(commit)
            no = J.wrong(f"{n}_s{s}", ev, arm, "net" if ckpt else "track")
            if no:
                return no
            if ckpt and not re.search(ckpt % (s - 10) + "$", ev["checkpoint"]):
                return f"{n}_s{s} 의 체크포인트가 다르다: {ev['checkpoint']}"
    return "" if max(map(len, src.values())) == 1 else f"서로 다른 커밋의 판이 섞였다: {[sorted(v) for v in src.values()]}"


def verdict(got, stop, start, robot):
    """got · start[(장면, seed)], stop[(xcross 장면, seed)] → [(조건, seed, 값, 한도, 채움)]."""
    cells, rows = (CARRY if robot == "carry" else CLEAN), []
    x = cells[0]
    for s in J.SEEDS:
        d, se = J.diff(got[x, s], stop[x, s], "person")
        rows.append((f"1 {x} 사람 충돌 정책 - stop3 < -2 SE", s, d, -2 * se, d < -2 * se))
        m, se = J.mean(got[x, s]["person"])
        rows.append((f"2 {x} 사람 충돌 + 2 SE <= 10 %", s, m + 2 * se, J.MAX_PERSON, m + 2 * se <= J.MAX_PERSON))
        m, _ = J.mean(got[x, s]["timeout"])
        rows.append((f"3 {x} 시간 초과 <= 10 %", s, m, J.MAX_LATE, m <= J.MAX_LATE))
        d, se = J.diff(got[x, s], stop[x, s], "wall")
        lim = max(2 * se, J.SLACK)
        rows.append((f"4 {x} 벽 · 상자 충돌 정책 - stop3 <= max(2 SE, 0.5 %p)", s, d, lim, d <= lim))
    for c in cells[1:]:
        gap = abs(J.mean(start[c, J.SEEDS[0]]["success"])[0] - J.mean(start[c, J.SEEDS[1]]["success"])[0])
        for s in J.SEEDS:
            d, se = J.diff(got[c, s], start[c, s], "success")
            t = max(2 * se, gap)
            rows.append((f"5 {c} 성공률 정책 - 시작 정책 >= -max(2 SE, 시작 정책 두 판의 차이)", s, d, -t, d >= -t))
    return rows


def main():
    learn, rule, out, how, who = sys.argv[1:]
    robots = ("carry", "clean") if who == "both" else (who,)
    cells = [c for r in robots for c in (CARRY if r == "carry" else CLEAN)]
    name = f"{how}_{who}"
    no = why_not(learn, rule, name, cells)
    lines, passed = [], {}
    shown = {(c, a, s): J.load(learn, c, a, s) for c in cells for a in (name, "start", "teacher") for s in J.SEEDS
             if os.path.isfile(os.path.join(learn, f"{c}_{a}_s{s}", ".done"))}
    for s in J.SEEDS:  # 청소의 선생은 줄 추종 + 표: 규칙 판에 있다
        if "clean_xcross" in cells and os.path.isfile(os.path.join(rule, f"clean_xcross_table_s{s}", ".done")):
            shown["clean_xcross", "teacher", s] = J.load(rule, "clean_xcross", "table", s)
    lines += J.table(shown, J.SEEDS, cells, (name, "start", "teacher"))
    if no:
        lines += ["", f"판정 못 함: {no}"]
    else:
        def cut(root, arm, cs):
            return {(c, s): J.load(root, c, arm, s) for c in cs for s in J.SEEDS}

        got, start = cut(learn, name, cells), cut(learn, "start", [c for c in cells if c in CARRY[1:]])
        stop = cut(rule, "stop3", [c for c in cells if c.endswith("xcross")])
        for r in robots:
            rows = verdict(got, stop, start, r)
            passed[r] = all(row[-1] for row in rows)
            lines += J.report(r, rows)
    with open(out, "w", encoding="utf-8", newline="\n") as f:
        f.write("\n".join(lines) + "\n")
    print(json.dumps({"out": out, "why_not": no, "passed": passed}, ensure_ascii=False))


if __name__ == "__main__":
    main()
