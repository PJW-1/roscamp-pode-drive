#!/usr/bin/env python3
"""run.py 결과를 plan.md 5절 기준으로 판정하고 6절 값을 기록한다.

    python3 judge.py <자료 폴더> <run.py out 폴더> <out.json> > table.md
"""
import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[3] / "tools" / "real_pode" / "loc_score"))
sys.path.insert(0, str(HERE))
import bagdata as bd  # noqa: E402
import run as rn  # noqa: E402
import score as sc  # noqa: E402
import truth as tr  # noqa: E402

STILL_V, STILL_W, SEG_S = 0.01, 0.05, 2.0  # plan.md 2 · 4절
T1 = {"fix1_pode2": 1797420172.0}  # 20:22:52 물체에 닿기 앞까지만 판정
SLACK = 0.3  # cm · 도
JUMP_M, JUMP_DEG = 0.05, 5.0
WORSE_CM, WORSE_DEG = 1.0, 1.0
NO_ANSWER = 0.05


def segments(d):
    """odom이 서 있음 문턱 안에 이어서 있는 구간 가운데 SEG_S 이상인 것: [(시작, 끝)]."""
    o = d.odom
    still = (np.abs(o[:, 4]) <= STILL_V) & (np.abs(o[:, 5]) <= STILL_W)
    out, s, last = [], None, None
    for t, k in zip(o[:, 0], still, strict=True):
        if k and s is None:
            s = t
        elif not k and s is not None:
            out.append((s, last))
            s = None
        last = t
    if s is not None:
        out.append((s, last))
    return [(a, b) for a, b in out if b - a >= SEG_S]


def seg_id(t, segs):
    """시각마다 들어 있는 서 있는 구간 번호, 없으면 -1."""
    k = np.full(len(t), -1)
    for i, (a, b) in enumerate(segs):
        k[(t >= a) & (t <= b)] = i
    return k


def est_pose(d, m2o):
    return bd.compose(m2o[:, 1:4], bd.interp_pose(m2o[:, 0], d.odom[:, 0], d.odom[:, 1:4]))


def run_facts(d, z, segs, t1):
    """정답 없이 셀 수 있는 것: 튐 1(서 있는 구간 안 이어진 두 답 사이 AMCL 자세 변화), 부름, CPU, 답 없음."""
    m2o = z["m2o"]
    m2o = m2o[m2o[:, 0] <= t1]
    P, km = est_pose(d, m2o), seg_id(m2o[:, 0], segs)
    same = (km[1:] >= 0) & (km[1:] == km[:-1])
    dp = np.hypot(*(P[1:, :2] - P[:-1, :2]).T)[same]
    dy = np.degrees(np.abs(bd.wrap(P[1:, 2] - P[:-1, 2])))[same]
    ref = np.asarray(z["refresh"]) if "refresh" in z else np.array([])
    return dict(jump_n=int(((dp > JUMP_M) | (dy > JUMP_DEG)).sum()), jump_max_cm=float(100 * dp.max(initial=0)),
                jump_max_deg=float(dy.max(initial=0)), calls=int((ref <= t1).sum()),
                calls_all=len(ref),  # CPU는 재생 전체에서 읽으므로 부름도 전체로 나눈다
                cpu_s=float(z["amcl_cpu_s"]) if "amcl_cpu_s" in z else math.nan,
                no_answer=int(z["lost"]) / max(int(z["lost"]) + len(z["m2o"]), 1), scans=len(z["m2o"]))


def one(d, T, z, segs, t1):
    m2o = z["m2o"]
    m2o = m2o[m2o[:, 0] <= t1]
    E = sc.errors(d, T, m2o)
    pos, yaw = 100 * np.hypot(E[:, 1], E[:, 2]), np.degrees(np.abs(E[:, 3]))
    k = seg_id(E[:, 0], segs)
    st = k >= 0
    # 튐 2: 서 있는 구간 안에서 AMCL 자세가 한 번 바뀔 때(E의 새 보정 표시) 정답에서 멀어진 크기.
    # AMCL이 그대로인 스캔 사이의 변화는 정답 쪽 흔들림이라 세지 않는다
    se = (k[1:] >= 0) & (k[1:] == k[:-1]) & (E[1:, 4] > 0)
    worse_p, worse_y = (pos[1:] - pos[:-1])[se], (yaw[1:] - yaw[:-1])[se]
    M = sc.moving(d, E)
    mpos, myaw = 100 * np.hypot(M[:, 1], M[:, 2]), np.degrees(np.abs(M[:, 3]))
    stand_s = sum(min(b, t1) - a for a, b in segs if a < t1)
    return dict(
        **run_facts(d, z, segs, t1),
        n_stand=int(st.sum()), stand_pos50=float(np.median(pos[st])), stand_pos95=float(np.percentile(pos[st], 95)),
        stand_yaw50=float(np.median(yaw[st])), stand_yaw95=float(np.percentile(yaw[st], 95)),
        worse_n=int(((worse_p > WORSE_CM) | (worse_y > WORSE_DEG)).sum()),
        worse_max_cm=float(worse_p.max(initial=0)), worse_max_deg=float(worse_y.max(initial=0)),
        lost=sc.lost(E), n_move=len(M),
        move_pos95=float(np.percentile(mpos, 95)) if len(M) else math.nan,
        move_yaw90=float(np.percentile(myaw, 90)) if len(M) else math.nan,
        stand_updates=int(E[st, 4].sum()), stand_s=float(stand_s),
        all_pos50=float(np.median(pos)), all_pos95=float(np.percentile(pos, 95)),
        _stand_pos=pos[st], _stand_yaw=yaw[st])


def after_hit(d, T, z, t1):
    """fix1_pode2: 물체에 닿은 뒤 구간의 오차(기록만)."""
    E = sc.errors(d, T, z["m2o"])
    E = E[E[:, 0] > t1]
    pos = 100 * np.hypot(E[:, 1], E[:, 2])
    return dict(n=len(E), pos50=float(np.median(pos)), pos_max=float(pos.max()),
                yaw_max=float(np.degrees(np.abs(E[:, 3])).max()))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("data", type=Path)
    ap.add_argument("runs", type=Path)
    ap.add_argument("out")
    a = ap.parse_args()
    res, pooled, bad = {}, {"off": [[], []], "on": [[], []]}, []
    for b in rn.BAGS:
        d = tr.load(a.data / "bags" / b, b[-5:])
        T = np.load(a.data / "truth" / f"{b}.npz")["truth"]
        no_truth = not (T[:, 6] > 0).any()  # plan.md 8절: 정답을 믿는 스캔이 없으면 오차는 셀 수 없다
        segs, t1 = segments(d), T1.get(b, math.inf)
        res[b] = {"segments": len(segs), "stand_s": sum(y - x for x, y in segs)}
        if no_truth:  # 정답이 필요 없는 튐 1 · 실패한 판 · 부름 확인은 한다
            res[b].update(no_truth=True, truth_hit50=float(np.median(T[:, 4])))
        for name in ("off", "on"):
            rows = []
            for s in rn.SKIPS:
                f = a.runs / f"{name}_{b}_{s}.npz"
                if not f.exists():
                    bad.append(f"{f.name} 없음")
                    continue
                z = np.load(f)
                r = run_facts(d, z, segs, t1) if no_truth else one(d, T, z, segs, t1)
                if r["no_answer"] > NO_ANSWER:
                    bad.append(f"{f.name} 답 없음 {r['no_answer']:.1%}")
                    continue
                if no_truth:
                    rows.append(r)
                    continue
                pooled[name][0].extend(r.pop("_stand_pos"))
                pooled[name][1].extend(r.pop("_stand_yaw"))
                if b in T1:
                    r["after_hit"] = after_hit(d, T, z, t1)
                rows.append(r)
            res[b][name] = rows
    verdict = judge(res, bad)
    verdict["pooled"] = {n: dict(pos50=float(np.median(p)), pos95=float(np.percentile(p, 95)),
                                 yaw50=float(np.median(y)), yaw95=float(np.percentile(y, 95)), n=len(p))
                         for n, (p, y) in pooled.items() if p}
    Path(a.out).write_text(json.dumps(dict(res=res, verdict=verdict), ensure_ascii=False, indent=1, default=float))
    table(res, verdict)


def mean(rows, k):
    return float(np.mean([r[k] for r in rows]))


def judge(res, bad):
    c1, c2, c3, tool = [], [], [], []
    for b, r in res.items():
        off, on = r.get("off", []), r.get("on", [])
        if len(off) != len(rn.SKIPS) or len(on) != len(rn.SKIPS):
            continue  # 판정 못 함(bad에 적힘)
        if r.get("no_truth"):  # 오차 기준은 셀 수 없고 튐 1 · 부름 확인만
            c2 += [f"{b} 튐 {x['jump_n']}" for x in on if x["jump_n"]]
            if r["segments"] and not all(x["calls"] for x in on):
                tool.append(f"{b} 서 있는 구간 {r['segments']}개인데 부른 횟수 0인 판이 있음")
            continue
        for k in ("stand_pos50", "stand_pos95", "stand_yaw50", "stand_yaw95"):
            if mean(on, k) > mean(off, k) + SLACK:
                c1.append(f"{b} {k} 켬 {mean(on, k):.3f} > 끔 {mean(off, k):.3f} + {SLACK}")
        for x in on:
            if x["jump_n"] or x["worse_n"]:
                c2.append(f"{b} 튐 {x['jump_n']} · 멀어짐 {x['worse_n']}")
        if sum(x["lost"] for x in on) > sum(x["lost"] for x in off):
            c2.append(f"{b} 위치 잃음 켬 {sum(x['lost'] for x in on)} > 끔 {sum(x['lost'] for x in off)}")
        if mean(off, "n_move") > 100:
            for k, unit in (("move_pos95", "cm"), ("move_yaw90", "도")):
                lim = max(mean(off, k) * 1.10, mean(off, k) + SLACK)
                if mean(on, k) > lim:
                    c3.append(f"{b} {k} 켬 {mean(on, k):.3f} > {lim:.3f} {unit}")
        if r["segments"] and not all(x["calls"] for x in on):
            tool.append(f"{b} 서 있는 구간 {r['segments']}개인데 부른 횟수 0인 판이 있음")
    ok = not (c1 or c2 or c3 or bad or tool)
    return dict(c1=c1, c2=c2, c3=c3, bad=bad, tool=tool, passed=ok,
                no_truth=[b for b, r in res.items() if r.get("no_truth")])


def table(res, v):
    print("| bag | 서 있음 (s) | 부름 · 서 있는 1분당 | 서 있는 동안 새 보정 끔 → 켬 | 서 있는 자리 50 · 95 % (cm) 끔 → 켬 |"
          " 서 있는 방향 50 · 95 % (도) 끔 → 켬 | 주행 자리 95 % · 방향 90 % 끔 → 켬 | 튐 · 멀어짐 (켬) |"
          " 잃음 끔 → 켬 | 부름 한 번당 AMCL CPU (ms) |")
    print("|---|---|---|---|---|---|---|---|---|---|")
    for b, r in res.items():
        off, on = r.get("off", []), r.get("on", [])
        if r.get("no_truth") and on:
            print(f"| {b} | 오차는 판정 못 함(정답을 믿는 스캔 0, 맞은 비율 중앙값 {r['truth_hit50']:.2f}) |"
                  f" 튐(켬) {sum(x['jump_n'] for x in on)}, 가장 큰 변화"
                  f" {max(x['jump_max_cm'] for x in on):.2f} cm · {max(x['jump_max_deg'] for x in on):.2f}도,"
                  f" 부름 {mean(on, 'calls'):.0f} |")
            continue
        if not off or not on:
            print(f"| {b} | 판정 못 함 |")
            continue
        g = lambda rows, k: mean(rows, k)  # noqa: E731
        calls, stand = g(on, "calls"), g(on, "stand_s")
        cpu = (g(on, "cpu_s") - g(off, "cpu_s")) / g(on, "calls_all") * 1e3 if g(on, "calls_all") else math.nan
        move = (f"{g(off, 'move_pos95'):.2f} · {g(off, 'move_yaw90'):.2f} → {g(on, 'move_pos95'):.2f} ·"
                f" {g(on, 'move_yaw90'):.2f}") if g(off, "n_move") > 100 else "주행 적음"
        print(f"| {b} | {stand:.0f} | {calls:.0f} · {calls / stand * 60 if stand else 0:.1f} |"
              f" {g(off, 'stand_updates'):.0f} → {g(on, 'stand_updates'):.0f} |"
              f" {g(off, 'stand_pos50'):.2f} · {g(off, 'stand_pos95'):.2f} → {g(on, 'stand_pos50'):.2f} ·"
              f" {g(on, 'stand_pos95'):.2f} | {g(off, 'stand_yaw50'):.2f} · {g(off, 'stand_yaw95'):.2f} →"
              f" {g(on, 'stand_yaw50'):.2f} · {g(on, 'stand_yaw95'):.2f} | {move} |"
              f" {sum(x['jump_n'] for x in on)} · {sum(x['worse_n'] for x in on)} |"
              f" {sum(x['lost'] for x in off)} → {sum(x['lost'] for x in on)} | {cpu:.1f} |")
    print()
    for k, name in (("c1", "1. 서 있는 오차"), ("c2", "2. 튐"), ("c3", "3. 주행"), ("bad", "실패한 판"),
                    ("tool", "도구 확인")):
        print(f"- {name}: {'통과' if not v[k] else '; '.join(v[k])}")
    print(f"- 재생 기준 1 ~ 3 합격: {v['passed']} (기준 4 기존 시험은 README에서 따로 판정)")


if __name__ == "__main__":
    main()
