#!/usr/bin/env python3
"""사람 모형 판 기록 다시 셈(12-12, 헤드리스 · 문서만, Gazebo 안 씀).
  g2_g13_recheck.py            # 저장소 맨 위에서. 판정 도구 person_judge.py의 함수를 그대로 쓴다
1) G2 "원래 길" 정의 후보마다 첫 정지 전 옆 이탈 최댓값(문턱 0.02 m는 그대로)
   C4는 "원래 길" 대신 재는 값을 바꾼 후보다: 가장 최근 길에서의 옆 거리에서 그 길을 받은 순간의 옆 거리를 뺀다
2) G13 되풀이(26칸 p_leave_rpp 판 2)의 정지 · 다시 감마다 사람과 두 줄(Nav2 길, 곧은 줄)의 거리
"""
from __future__ import annotations

import json
import math
import sys
from bisect import bisect_right
from pathlib import Path

REPO = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(REPO / "tools" / "person_model_gz"))
import person_judge as pj  # noqa: E402

TRIALS = [
    ("12-11 19:27 확인 판", "results/2026-12-11/person_model_gz_check_1927/p_leave_rpp"),
    ("12-11 20:08 확인 판", "results/2026-12-11/person_model_gz_check_2008/p_leave_rpp"),
    ("12-12 01:16 확인 판", "results/2026-12-12/person_model_gz_check_0116/p_leave_rpp"),
    ("12-12 26칸", "results/2026-12-12/person_model_gz/p_leave_rpp"),
]
AGE_S = 0.5      # 후보 C2: 받은 지 이만큼 지난 길만 쓴다
RECENT_S = 1.0   # 참고 R: 최근 이만큼 안에 받은 길 가운데 가장 가까운 길(느슨해질 수 있어 후보가 아님)


def all_plans(rec):
    return sorted((rec.get("plans_kept") or []) + (rec.get("plans") or []), key=lambda p: p[0])


def plan_aged(plans, t, age):
    """t - age까지 받은 가장 최근 길. 없으면 첫 길."""
    k = bisect_right([p[0] for p in plans], t - age) - 1
    return plans[max(k, 0)][1]


def side_without_first_point(line, p):
    """길의 첫 점을 빼고(둘째 점부터) 잰 옆 거리. 점이 둘뿐이면 그대로."""
    return pj.project(line[1:] if len(line) >= 3 else line, p)[1]


def plan_received(plans, t):
    """t까지 받은 가장 최근 길과 받은 시각(plan_at과 같은 고름). 없으면 (None, None)."""
    k = bisect_right([p[0] for p in plans], t) - 1
    return (plans[k][0], plans[k][1]) if k >= 0 else (None, None)


C4 = "C4 가장 최근 길, 받은 순간 어긋남 뺌"


def g2_candidates(rec):
    rows = pj.truth(rec)
    t_first = pj.first_stop(pj.speeds(rows))
    if t_first is None:
        return None
    plans = all_plans(rec)
    first_plan = plans[0][1]
    out = {"C0 지금(가장 최근 길)": (0.0, None), "C1 다리 첫 길": (0.0, None),
           f"C2 받은 지 {AGE_S} s 지난 길": (0.0, None), "C3 가장 최근 길, 첫 점 뺌": (0.0, None),
           f"R 최근 {RECENT_S} s 길 중 가장 가까운 것": (0.0, None), C4: (0.0, None)}

    def keep(key, v, t):
        if v > out[key][0]:
            out[key] = (v, t)

    for t, x, y, _ in rows:
        if t > t_first:
            break
        line = pj.plan_at(rec, t)
        if line is None:
            continue
        p = (x, y)
        keep("C0 지금(가장 최근 길)", pj.project(line, p)[1], t)
        keep("C1 다리 첫 길", pj.project(first_plan, p)[1], t)
        keep(f"C2 받은 지 {AGE_S} s 지난 길", pj.project(plan_aged(plans, t, AGE_S), p)[1], t)
        keep("C3 가장 최근 길, 첫 점 뺌", side_without_first_point(line, p), t)
        recent = [q[1] for q in plans if t - RECENT_S <= q[0] <= t] or [line]
        keep(f"R 최근 {RECENT_S} s 길 중 가장 가까운 것", min(pj.project(q, p)[1] for q in recent), t)
        t_got, got = plan_received(plans, t)
        base = pj.project(got, pj.pose_at(rows, t_got)[1:3])[1]
        keep(C4, pj.project(got, p)[1] - base, t)
        bases = out.setdefault("_base", (0.0, None))
        if base > bases[0]:
            out["_base"] = (base, t_got)
    return t_first, out


def g13_rows(rec):
    rows = pj.truth(rec)
    first_stop = pj.first(rec, "PERSON_STOP")
    origin = pj.pose_at(rows, first_stop[0])[1:3] if first_stop else None
    straight = [origin, tuple(rec["goal"][:2])] if origin else None
    out = []
    for t, _, head, f in pj.lines(rec, ("PERSON_STOP",) + pj.G13_GO):
        xy = pj.object_at(rec, t)
        line = pj.plan_at(rec, t)
        robot = pj.pose_at(rows, t)
        out.append({
            "t": t - rec["t0"], "line": head, "fields": " ".join(f"{k}={v}" for k, v in f.items()),
            "robot": (robot[1], robot[2]), "person": xy,
            "to_nav2": pj.project(line, xy)[1] if xy and line else None,
            "to_straight": pj.project(straight, xy)[1] if xy and straight else None,
        })
    return straight, out


def main():
    print("## G2 후보별 첫 정지 전 옆 이탈 최댓값(m, 문턱 0.02)\n")
    names = None
    table = []
    for label, folder in TRIALS:
        for path in sorted((REPO / folder).glob("trial_*.json")):
            rec = json.loads(path.read_text(encoding="utf-8"))
            res = g2_candidates(rec)
            if res is None:
                table.append((label, path.stem, None, None))
                continue
            t_first, out = res
            base = out.pop("_base", (0.0, None))[0]
            names = names or list(out) + ["C4 참고: 받은 순간 어긋남 최댓값"]
            out["C4 참고: 받은 순간 어긋남 최댓값"] = (base, None)
            g2_ok, g2_txt = pj.g2(rec)
            table.append((label, path.stem, out, f"{'통과' if g2_ok else '실패'}: {g2_txt}"))
    print("| 판 | " + " | ".join(names) + " | 판정 도구 G2 |")
    print("|---|" + "---|" * (len(names) + 1))
    for label, stem, out, g2 in table:
        if out is None:
            print(f"| {label} {stem} | " + " | ".join("서지 않음" for _ in names) + " | - |")
            continue
        cells = [f"{'**' if v > pj.G2_SIDE_M and not k.startswith('C4 참고') else ''}{v:.4f}"
                 f"{'**' if v > pj.G2_SIDE_M and not k.startswith('C4 참고') else ''}" for k, (v, _) in out.items()]
        print(f"| {label} {stem} | " + " | ".join(cells) + f" | {g2} |")
    print("\n굵은 값은 0.02 m를 넘어 그 정의로는 G2 실패다. 마지막 칸은 판정값이 아니라 C4가 뺀 값의 최댓값이다.\n")
    print("## G13 되풀이: 12-12 26칸 p_leave_rpp 판 2\n")
    rec = json.loads((REPO / TRIALS[-1][1] / "trial_2.json").read_text(encoding="utf-8"))
    straight, rows = g13_rows(rec)
    print(f"곧은 줄(첫 정지 때 참 자세 → 목표): ({straight[0][0]:.3f}, {straight[0][1]:.3f}) → {straight[1]}\n")
    print("| t(s, 다리 시작부터) | 줄 | 칸 | 로봇 참 자세 | 사람 참 자리 | 사람 ↔ 그때 Nav2 길 | 사람 ↔ 곧은 줄 |")
    print("|---|---|---|---|---|---|---|")
    for r in rows:
        person = f"({r['person'][0]:.3f}, {r['person'][1]:.3f})" if r["person"] else "-"
        nav = f"{r['to_nav2']:.3f}" if r["to_nav2"] is not None else "-"
        st = f"{r['to_straight']:.3f}" if r["to_straight"] is not None else "-"
        print(f"| {r['t']:.2f} | {r['line']} | {r['fields']} | ({r['robot'][0]:.3f}, {r['robot'][1]:.3f}) | {person} | {nav} | {st} |")


if __name__ == "__main__":
    main()
