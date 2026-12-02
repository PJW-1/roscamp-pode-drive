"""MPPI 시뮬 튜닝 12-02 후보 고르기(docs/mppi_sim_tune_criteria_2026-12-02.md 6절). 칸의 tune_legs.csv를 읽기만 한다.
  python3 pick.py S S_a_on/tune_legs.csv S_b_on/tune_legs.csv
  python3 pick.py G G_def_on/tune_legs.csv G_once_a_on/tune_legs.csv G_once_b_on/tune_legs.csv
  python3 pick.py SAME BASE_CTL CTL... -- csv...   (P · 최종: 11-27 보고서 3절 "같다")
"""
import csv
import math
import statistics
import sys

RPP = "FollowPathGoal"
L1 = "FollowPathMPPI_L1"
CONTACT_M = 0.005
# 문턱이 작은(안전망이 많은) 순서. 0.25 그대로인 셋은 매 경로 재개입을 남기는 쪽을 앞에 둔다
S_ORDER = ["FollowPathMPPI_S_dis015", "FollowPathMPPI_S_open", "FollowPathMPPI_S_once",
           "FollowPathMPPI_S_050", "FollowPathMPPI_S_0785"]
G_YAW_MAX = 0.12


def load(paths):
    rows = []
    for p in paths:
        with open(p, encoding="utf-8") as fh:
            rows += list(csv.DictReader(fh))
    for r in rows:
        r["ok"] = r["ok"] == "True"
        for k in ("time_s", "turn_s", "body_min_m", "end_err_m", "end_yaw_err_rad", "mid_reint_cmd_s",
                  "stall_far_s"):
            r[k] = float(r[k]) if r[k] not in ("", "None") else None
        r["blocked"] = int(r["blocked"] or 0)
    return rows


def welch(a, b):
    """평균 차이(a − b)와 Welch 표준오차."""
    if len(a) < 2 or len(b) < 2:
        return None, None
    d = statistics.fmean(a) - statistics.fmean(b)
    return d, math.sqrt(statistics.variance(a) / len(a) + statistics.variance(b) / len(b))


def mean(v):
    v = [x for x in v if x is not None]
    return statistics.fmean(v) if v else None


def contacts(legs):
    return sum(r["body_min_m"] is not None and r["body_min_m"] <= CONTACT_M for r in legs)


def pick_s(rows):
    rows = [r for r in rows if r["scenario"] == "oe3"]
    of = lambda c: [r for r in rows if r["controller"] == c]  # noqa: E731
    dirs = sorted({r["leg"] for r in rows})
    rpp, l1 = of(RPP), of(L1)
    rpp_turn, l1_reint, l1_contact = mean(r["turn_s"] for r in rpp), mean(r["mid_reint_cmd_s"] for r in l1), contacts(l1)
    print(f"RPP 회전 {rpp_turn:.2f} s/구간, L1 재개입 {l1_reint:.2f} s/구간, L1 접촉 구간 {l1_contact}")
    print("| 후보 | 성공 | 회전 s (≤ RPP+0.5) | 시간 차이 vs RPP s (2 SE) | 접촉 (L1 이하) | 10 s 멈춤 | 재개입 s (≤ L1/2) | 통과 |")
    print("|---|---|---|---|---|---|---|---|")
    passed = []
    for c in [L1] + S_ORDER:
        legs = of(c)
        if not legs:
            continue
        reps = len({r["repeat"] for r in legs})
        ok = sum(r["ok"] for r in legs)
        c1 = ok == len(legs) and reps >= 10 and len(legs) == reps * len(dirs)
        turn = mean(r["turn_s"] for r in legs)
        c2 = turn <= rpp_turn + 0.5
        tparts, c3 = [], True
        for d in dirs:
            a = [r["time_s"] for r in legs if r["leg"] == d and r["ok"]]
            b = [r["time_s"] for r in rpp if r["leg"] == d and r["ok"]]
            diff, se = welch(a, b)
            good = diff is not None and diff <= 2 * se
            c3 &= good
            tparts.append(f"{d} {diff:+.1f} ({2 * se:.1f})" if diff is not None else f"{d} -")
        cont = contacts(legs)
        blocked = sum(r["blocked"] > 0 for r in legs)
        c4 = cont <= l1_contact and blocked == 0
        reint = mean(r["mid_reint_cmd_s"] for r in legs)
        c5 = reint is not None and reint <= 0.5 * l1_reint
        allok = c1 and c2 and c3 and c4 and c5 and c != L1
        if allok:
            passed.append(c)
        y = lambda b: "O" if b else "X"  # noqa: E731
        print(f"| {c} | {ok}/{len(legs)} ({reps}판) {y(c1)} | {turn:.2f} {y(c2)} | {', '.join(tparts)} {y(c3)}"
              f" | {cont} {y(cont <= l1_contact)} | {blocked} {y(blocked == 0)} | {reint:.2f} {y(c5)}"
              f" | {'(기준)' if c == L1 else y(allok)} |")
    print(f"\n통과(문턱 작은 순): {passed or '없음'} → 고름: {passed[0] if passed else '없음'}")


def pick_g(rows):
    rows = [r for r in rows if r["scenario"] == "e3_side"]
    ctls = list(dict.fromkeys(r["controller"] for r in rows))
    print("| controller | 성공 | 끝 ≤ 0.05 m | 10 s 먼 멈춤 판 | 끝 yaw 오차 ° (평균, 최대) | 시간 s | 10판 채움 |")
    print("|---|---|---|---|---|---|---|")
    res = {}
    for c in ctls:
        legs = [r for r in rows if r["controller"] == c]
        reps = len({r["repeat"] for r in legs})
        ok = sum(r["ok"] for r in legs)
        near = sum(r["end_err_m"] is not None and r["end_err_m"] <= 0.05 for r in legs)
        stall = sum((r["stall_far_s"] or 0) > 10 for r in legs)
        yaw = [abs(r["end_yaw_err_rad"]) for r in legs if r["end_yaw_err_rad"] is not None]
        t = mean(r["time_s"] for r in legs if r["ok"])
        good = ok == len(legs) and near == len(legs) and stall == 0 and reps >= 10
        res[c] = (good, max(yaw) if yaw else None, mean(yaw), t)
        print(f"| {c} | {ok}/{len(legs)} | {near}/{len(legs)} | {stall} | "
              f"{math.degrees(mean(yaw)) if yaw else float('nan'):.1f}, {math.degrees(max(yaw)) if yaw else float('nan'):.1f}"
              f" | {t if t is not None else float('nan'):.1f} | {reps}판 {'O' if good else 'X'} |")
    # 기본 모드 id와 once 모드 id(…_S_once)를 짝짓는다. 기본 L1의 once는 S_once
    print()
    base = [c for c in ctls if not c.endswith("_S_once") and c != "FollowPathMPPI_S_once"]
    cands = []
    for c in base:
        once = "FollowPathMPPI_S_once" if c == L1 else c + "_S_once"
        if c not in res or once not in res:
            print(f"- {c}: once 짝 {once} 없음")
            continue
        g1, g2 = res[c][0], res[once][0]
        ymax = max(v for v in (res[c][1], res[once][1]) if v is not None)
        ymean = mean([res[c][2], res[once][2]])
        tm = mean([res[c][3], res[once][3]])
        ok = g1 and g2 and ymax <= G_YAW_MAX
        print(f"- {c}: 기본 {'O' if g1 else 'X'}, once {'O' if g2 else 'X'}, 끝 yaw 최대 {math.degrees(ymax):.1f}°"
              f"(≤ {math.degrees(G_YAW_MAX):.1f}°), 평균 {math.degrees(ymean):.1f}°, 시간 {tm:.1f} s → {'통과' if ok else '탈락'}")
        if ok:
            cands.append((ymean, tm, c))
    cands.sort()
    print(f"\n통과(끝 yaw 평균 작은 순, 그다음 시간): {[c for *_, c in cands] or '없음'} → 고름: {cands[0][2] if cands else '없음'}")


def same(rows, base, ctls):
    print("| 장면 | 구간 | controller | 성공 | 접촉 | 시간 차이 vs 기준 s (2 SE) | 같다 |")
    print("|---|---|---|---|---|---|---|")
    for scen in dict.fromkeys(r["scenario"] for r in rows):
        for leg in dict.fromkeys(r["leg"] for r in rows if r["scenario"] == scen):
            here = [r for r in rows if r["scenario"] == scen and r["leg"] == leg]
            b = [r for r in here if r["controller"] == base]
            if not b:
                continue
            for c in ctls:
                legs = [r for r in here if r["controller"] == c]
                if not legs:
                    continue
                ok, okb = sum(r["ok"] for r in legs), sum(r["ok"] for r in b)
                cont, contb = contacts(legs), contacts(b)
                # 통로 장면(f_cart)은 실제 궤적이 띠 안인 판만으로 시간 판정(12-02 결정), 옛 기준(계획 · 실제 모두 띠 안)은 참고
                band = any(r["truth_in_band"] in ("True", "False") for r in here)
                keep = (lambda r: r["ok"] and r["truth_in_band"] == "True") if band else (lambda r: r["ok"])
                diff, se = welch([r["time_s"] for r in legs if keep(r)], [r["time_s"] for r in b if keep(r)])
                tgood = diff is not None and diff <= 2 * se
                good = ok >= okb - 1 and cont <= contb and tgood
                ts = f"{diff:+.1f} ({2 * se:.1f})" if diff is not None else "-"
                if band:
                    old = lambda r: r["ok"] and r["truth_in_band"] == "True" and r["plan_in_band"] == "True"  # noqa: E731
                    od, ose = welch([r["time_s"] for r in legs if old(r)], [r["time_s"] for r in b if old(r)])
                    n1 = sum(keep(r) for r in legs), sum(keep(r) for r in b)
                    n2 = sum(old(r) for r in legs), sum(old(r) for r in b)
                    ts += (f" [실제 궤적 {n1[0]}/{n1[1]}판; 옛 기준 {n2[0]}/{n2[1]}판 "
                           + (f"{od:+.1f} ({2 * ose:.1f})]" if od is not None else "-]"))
                print(f"| {scen} | {leg or '-'} | {c} | {ok}/{len(legs)} (기준 {okb}) | {cont} (기준 {contb})"
                      f" | {ts} | {'O' if good else 'X'} |")


def main(argv):
    mode = argv[0]
    if mode == "S":
        pick_s(load(argv[1:]))
    elif mode == "G":
        pick_g(load(argv[1:]))
    elif mode == "SAME":
        i = argv.index("--")
        same(load(argv[i + 1:]), argv[1], argv[2:i])
    else:
        print(__doc__)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
