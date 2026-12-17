"""홀에서 미리 서지 않기(clean_no_prewait) 고친 뒤 다시 판정: 끔과 켬을 같은 seed로, 도킹 3 s와 26 s에서 견준다.

    python3 results/2026-12-18/clean_no_prewait2/run_prewait2.py --seeds 321-330 --out verdict    # 판정 40판
    python3 results/2026-12-18/clean_no_prewait2/run_prewait2.py --report verdict                 # 저장한 결과로 표 · 판정만 다시
    ... --seeds 301-320 --out dev --against                                                       # 옛 seed: 끔이 앞 기록과 같은지, 켬의 위반

장면 · 프로필 · 흔들림 · 재는 것은 results/2026-12-17/clean_wait의 run_wait.py · run_prewait.py 그대로이고, 판정만 이 파일의 기준(README.md)이다.
"""
from __future__ import annotations

import argparse
import json
import statistics as st
import sys
from collections import Counter
from pathlib import Path

HERE = Path(__file__).resolve().parent
OLD = HERE.parents[1] / "2026-12-17/clean_wait"
sys.path.insert(0, str(OLD))

import run_prewait as rq  # noqa: E402
import run_wait as rw  # noqa: E402
from run_prewait import ON  # noqa: E402  칸 이름 "미리 안 섬" = clean_no_prewait 켬
from run_wait import OFF  # noqa: E402

CELLS, DOCKS, SEEDS = (OFF, ON), (3.0, 26.0), range(321, 331)
REASONS = {"접촉": lambda r: r["guard_stops"] + r["touch_steps"], "격리": lambda r: r["isolated"],
           "주문 못 끝냄": lambda r: r["orders_end"] is None, "바퀴 못 끝냄": lambda r: r["lap_s"] is None}


def kinds(runs) -> Counter:
    """위반 종류마다 그 종류가 나온 판의 수."""
    return Counter(k for r in runs for k in {v.split()[0] for v in r["violations"]})


def stopped(runs) -> str:
    """켬 칸에서 같은 실패가 두 판이면 그 까닭(한 도킹 조건 안에서). 끔은 견줄 바탕이라 멈추지 않는다."""
    on, off = ([r for r in runs if r["cell"] == c] for c in (ON, OFF))
    bad = [k for k, f in REASONS.items() if sum(bool(f(r)) for r in on) >= 2]
    return ", ".join(bad + [f"새 위반 {k}" for k, n in kinds(on).items() if n >= 2 and k not in kinds(off)])


def judge(on, off) -> tuple:
    """(개선, [손해 없음 · 안전 항목]). 줄 · 늘지 않음은 짝지은 차이의 2 x 표준오차로 본다."""
    idle, mine = (rw.paired(on, off, f) for f in (lambda r: r["needless_s"], rq.blocked_s))
    slow = st.mean(map(rw.order_mean, on)) / st.mean(map(rw.order_mean, off)) - 1
    touch, apart = (sum(r["guard_stops"] + r["touch_steps"] for r in on), sum(len(r["isolated"]) for r in on))
    new = sorted(set(kinds(on)) - set(kinds(off)))
    return ((f"개선: 멍청한 대기 {idle[0]:+.1f} ± {idle[1]:.1f} s(2SE 넘게 줄어야 함)", idle[0] < -2 * idle[1]),
            [(f"손해 없음: 주문 시간 {slow:+.1%}(+20 % 안)", slow <= 0.20),
             (f"손해 없음: 운반 로봇이 청소 로봇 때문에 선 시간 {mine[0]:+.1f} ± {mine[1]:.1f} s(2SE 넘게 늘지 않음)",
              mine[0] <= 2 * mine[1]),
             (f"안전: 접촉 {touch}, 새 위반 종류 {new or 0}, 격리 {apart}", not touch and not new and not apart)])


def same_as_before(runs) -> list:
    """끔 판이 12-17의 끔 기록과 벽시계 말고 모두 같은가(seed 301 ~ 320)."""
    was = {(r["dock_s"], r["seed"]): r for name in ("prewait_recount", "prewait_confirm")
           for r in map(json.loads, (OLD / f"{name}.jsonl").read_text(encoding="utf-8").splitlines()) if r["cell"] == OFF}
    off = [r for r in json.loads(json.dumps(runs)) if r["cell"] == OFF]
    diff = [(r["dock_s"], r["seed"], k) for r in off for k, v in was[r["dock_s"], r["seed"]].items()
            if k != "wall_s" and r.get(k) != v]
    return [f"회귀: 끔 {len(off)}판이 12-17 기록과 " + ("모두 같음" if not diff else f"다름 {diff[:5]}")]


def report(runs, verdict: bool) -> str:
    runs = json.loads(json.dumps(runs))
    rows, better, checks = [], [], []
    for dock in DOCKS:
        mine = [r for r in runs if r["dock_s"] == dock]
        by = {(r["cell"], r["seed"]): r for r in mine}
        seeds = sorted({s for c, s in by if c == OFF} & {s for c, s in by if c == ON})
        if verdict:
            checks.append((dock, f"판: seed {SEEDS[0]} ~ {SEEDS[-1]}, 끔 · 켬 {len(mine)}/{2 * len(SEEDS)}판",
                           seeds == list(SEEDS) and len(mine) == 2 * len(SEEDS)))
            if stopped(mine):
                checks.append((dock, f"같은 실패 두 번({stopped(mine)})으로 멈춤", False))
        if not seeds:
            continue
        q = {c: [by[c, s] for s in seeds] for c in CELLS}
        rows += [f"## 도킹 {dock:g} s ±{rw.DOCK_SPREAD:.0%}, seed {seeds[0]} ~ {seeds[-1]}({len(seeds)}판)", "", *rq.table(q, CELLS), ""]
        for c in CELLS:
            why, held = Counter(), Counter()
            for r in q[c]:
                why.update(r["stand_why"])
                held.update(r["carrier_blocked_by"])
            rows += [f"- {c}, 청소 로봇이 선 까닭(판마다 평균 s): " + ", ".join(f"{k} {v / len(seeds):.1f}" for k, v in why.most_common(7)),
                     f"- {c}, 운반 로봇이 청소 로봇 때문에 선 곳(판마다 평균 s): "
                     + (", ".join(f"{k} {v / len(seeds):.1f}" for k, v in held.most_common(6)) or "없음")]
            rows += [f"- 위반({c}, seed {r['seed']}): {v}" for r in q[c] for v in r["violations"]]
        rows.append("")
        if len(seeds) > 1:
            first, rest = judge(q[ON], q[OFF])
            better.append((dock, *first))
            checks += [(dock, *c) for c in rest]
    if not verdict:
        return "\n".join([*rows, *(f"- 도킹 {d:g} s {n}: {'예' if g else '아니오'}" for d, n, g in (*better, *checks)), "",
                          "판정에 쓰지 않는 기록이다."])
    gain, sound = any(g for _, _, g in better), len(better) == len(DOCKS) and all(g for _, _, g in checks)
    rows += [f"## 판정({ON}): {'통과' if gain and sound else '미달'}", "", f"개선(두 조건 중 하나 이상): {'통과' if gain else '미달'}",
             *(f"- 도킹 {d:g} s {name}: {'예' if good else '아니오'}" for d, name, good in better), "",
             f"손해 없음 · 안전(두 조건 모두): {'통과' if sound else '미달'}",
             *(f"- 도킹 {d:g} s {name}: {'통과' if good else '미달'}" for d, name, good in checks)]
    return "\n".join(rows)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", default=f"{SEEDS[0]}-{SEEDS[-1]}")
    ap.add_argument("--out", default="verdict")
    ap.add_argument("--report", help="이 이름의 jsonl로 표만 만든다")
    ap.add_argument("--against", action="store_true", help="끔을 12-17 기록과 견준다(seed 301 ~ 320)")
    args = ap.parse_args()
    log = HERE / f"{args.report or args.out}.jsonl"
    runs = [json.loads(line) for line in log.read_text(encoding="utf-8").splitlines()] if log.exists() else []
    if not args.report:
        params, keys = rw.profile_params()
        print("profile:", keys, flush=True)
        lo, _, hi = args.seeds.partition("-")
        scene, have = rw.scenario(), {(r["cell"], r["seed"], r["dock_s"]) for r in runs}
        for dock in DOCKS:
            for seed in range(int(lo), int(hi or lo) + 1):
                for cell in CELLS:
                    if (cell, seed, dock) in have or (cell == ON and stopped([r for r in runs if r["dock_s"] == dock])):
                        continue
                    rq.Probe.cell = cell
                    r = rw.run(cell, seed, params, scene, dock, rq.Probe)
                    runs.append(r)
                    with log.open("a", encoding="utf-8") as f:
                        f.write(json.dumps(r, ensure_ascii=False) + "\n")
                    print(f"도킹 {dock:g} s {cell} seed {seed}: 선 시간 {rw.by_carrier(r):.1f}(멍청 {r['needless_s']}), 바퀴 {r['lap_s']}, "
                          f"운반이 선 {rq.blocked_s(r):.1f}, 주문 {r['shipped']}/{r['orders']} {rw.order_mean(r):.1f} s, 위반 {r['violations']}, "
                          f"접촉 {r['guard_stops'] + r['touch_steps']}, 격리 {len(r['isolated'])}, 벽시계 {r['wall_s']} s", flush=True)
    text = report(runs, (args.report or args.out) == "verdict")
    if args.against:
        text += "\n" + "\n".join(same_as_before(runs))
    log.with_suffix(".md").write_text(text + "\n", encoding="utf-8")
    print(text)


if __name__ == "__main__":
    main()
