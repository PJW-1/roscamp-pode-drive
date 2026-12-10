"""MPPI 시뮬 튜닝 12-02 후보 고르기(docs/mppi_sim_tune_criteria_2026-12-02.md 6 · 10절). tune_legs.csv를 읽기만 한다.
  python3 tools/nav_bench/tune_pick.py S csv...                  (oe3 두 방향 × 10판)
  python3 tools/nav_bench/tune_pick.py SFINAL CTL... -- csv...    (최종: 이름 준 후보를 S 규칙으로, RPP 대비 시간은 참고)
  python3 tools/nav_bench/tune_pick.py G csv...                  (e3_side 세 출발점 × 10판, 기본 · once 두 모드)
  python3 tools/nav_bench/tune_pick.py SAME BASE CTL... -- csv...  (P · 최종: 11-27 보고서 3절 "같다")
  python3 tools/nav_bench/tune_pick.py PARTS CTL... -- csv...     (구간 시간을 회전 · 정지 · 주행으로 나눔)
  python3 tools/nav_bench/tune_pick.py LOOPS CTL... -- csv...     (최종: 실시간 비 0.9 이상 구간의 주기 놓침을 RPP와 비교)
- 판 = 반복 번호 하나. 접촉 판은 그 반복의 구간 가운데 하나라도 몸 여유 ≤ 0.005 m인 판이다.
- SAME의 시간 차이는 장면 규칙으로 고른 성공 판만 쓴다: f_cart는 실제 궤적이 띠 안(12-02 결정), c_moving은 계획 · 실제 모두
  띠 안(11-27 규칙), 나머지 장면은 가운데 통로를 지나지 않아 전체 판.
- 기준 10절(사용자 결정): P · 최종에서 RPP 대비 2 SE 시간 규칙만 합격 조건에서 뺀다. SAME은 기준이 RPP일 때만 시간을
  참고로 돌리고, L1 대비 시간 규칙은 그대로 본다. 시간 비교에 쓸 판이 없으면 판정 불가다.
- LOOPS는 장면마다 구간당 놓침 수(놓침 합 / 실시간 비 0.9 이상 구간 수)가 RPP보다 많지 않은지 본다. 놓침 수가 빈 줄
  (tune_report를 --missed 없이 돌린 csv), 실시간 비를 모르는 줄, RPP 줄이 없거나 어느 쪽이든 그 장면 구간을 모두 가진
  판이 10판이 안 되면 판정 불가다.
- 같은 (장면, 구간, controller, 반복) 줄이 두 번 들어오면 멈춘다.
"""
import csv
import math
import statistics
import sys

RPP = "FollowPathGoal"
L1 = "FollowPathMPPI_L1"
ONCE = "FollowPathMPPI_S_once"
CONTACT_M = 0.005
REPS = 10
S_LEGS = ("to_e3", "to_oout")
G_LEGS = ("side5", "side7", "side9")
SCENE_LEGS = {"oe3": S_LEGS, "e3_box": S_LEGS, "e3_side": G_LEGS}  # 여기 없는 장면은 구간이 하나다
# 문턱이 작은(안전망이 많은) 순서. 0.25 그대로인 셋은 매 경로 재개입을 남기는 쪽을 앞에 둔다
S_ORDER = ["FollowPathMPPI_S_dis015", "FollowPathMPPI_S_open", ONCE,
           "FollowPathMPPI_S_050", "FollowPathMPPI_S_0785"]
G_YAW_MAX = 0.12
G_END_M = 0.05
STALL_S = 10.0
RTF_MIN = 0.9
FLOATS = ("time_s", "turn_s", "stop_s", "drive_s", "drive_vx", "path_m", "body_min_m", "end_err_m",
          "end_yaw_err_rad", "mid_reint_cmd_s", "stall_far_s", "path_err_mean_m", "path_err_max_m")
BOOLS = ("ok", "plan_in_band", "truth_in_band", "in_corridor")


def load(paths):
    rows = []
    for p in paths:
        with open(p, encoding="utf-8") as fh:
            rows += list(csv.DictReader(fh))
    for r in rows:
        for k in BOOLS:
            r[k] = {"True": True, "False": False}.get(r[k])
        for k in FLOATS:
            r[k] = float(r[k]) if r[k] not in ("", "None") else None
        r["rtf"] = float(r["rtf"]) if r.get("rtf") not in (None, "", "None") else None
        r["missed_loops"] = int(r["missed_loops"]) if r.get("missed_loops") not in (None, "", "None") else None
        r["blocked"] = int(r["blocked"] or 0)
        r["repeat"] = int(r["repeat"])
    check_unique(rows)
    return rows


def check_unique(rows):
    seen = set()
    for r in rows:
        key = (r["scenario"], r["leg"], r["controller"], r["repeat"])
        if key in seen:
            raise ValueError(f"중복 줄: {key}")
        seen.add(key)


def welch(a, b):
    """평균 차이(a − b)와 Welch 표준오차."""
    if len(a) < 2 or len(b) < 2:
        return None, None
    d = statistics.fmean(a) - statistics.fmean(b)
    return d, math.sqrt(statistics.variance(a) / len(a) + statistics.variance(b) / len(b))


def mean(v):
    v = [x for x in v if x is not None]
    return statistics.fmean(v) if v else None


def contact_reps(legs):
    return len({r["repeat"] for r in legs if r["body_min_m"] is not None and r["body_min_m"] <= CONTACT_M})


def complete(legs, names, reps=REPS):
    """names의 구간을 모두 가진 반복(판)이 reps개 이상 있는가."""
    have = {}
    for r in legs:
        have.setdefault(r["repeat"], set()).add(r["leg"])
    return sum(set(names) <= v for v in have.values()) >= reps


# ---- S ----
def s_table(rows, cands=None, rpp_time=True):
    """cands: 볼 후보(기본 S 묶음). rpp_time=False면 RPP 대비 시간은 적기만 한다(기준 10절, 최종 칸)."""
    cands = S_ORDER if cands is None else cands
    rows = [r for r in rows if r["scenario"] == "oe3"]
    of = lambda c: [r for r in rows if r["controller"] == c]  # noqa: E731
    rpp, l1 = of(RPP), of(L1)
    ref = {"rpp_turn": mean(r["turn_s"] for r in rpp), "l1_reint": mean(r["mid_reint_cmd_s"] for r in l1),
           "l1_contact": contact_reps(l1), "ref_ok": complete(rpp, S_LEGS) and complete(l1, S_LEGS)}
    out = {"_ref": ref}
    for c in [L1] + list(cands):
        legs = of(c)
        if not legs:
            continue
        full = complete(legs, S_LEGS)
        ok = sum(r["ok"] for r in legs)
        turn = mean(r["turn_s"] for r in legs)
        times, t_ok = {}, True
        for d in S_LEGS:
            diff, se = welch([r["time_s"] for r in legs if r["leg"] == d and r["ok"]],
                             [r["time_s"] for r in rpp if r["leg"] == d and r["ok"]])
            times[d] = (diff, se)
            t_ok &= diff is not None and diff <= 2 * se
        cont = contact_reps(legs)
        blocked = sum(r["blocked"] > 0 for r in legs)
        reint = mean(r["mid_reint_cmd_s"] for r in legs)
        checks = {
            "success": full and ok == len(legs),
            "turn": turn is not None and ref["rpp_turn"] is not None and turn <= ref["rpp_turn"] + 0.5,
            "time": t_ok,
            "contact": cont <= ref["l1_contact"],
            "blocked": blocked == 0,
            "reint": reint is not None and ref["l1_reint"] is not None and reint <= 0.5 * ref["l1_reint"],
        }
        out[c] = {"n": len(legs), "ok": ok, "complete": full, "turn": turn, "times": times, "contact_reps": cont,
                  "blocked": blocked, "reint": reint, "checks": checks,
                  "pass": c != L1 and ref["ref_ok"] and all(v for k, v in checks.items()
                                                             if rpp_time or k != "time")}
    return out


def pick_s(rows, cands=None, rpp_time=True):
    res = s_table(rows, cands, rpp_time)
    ref = res.pop("_ref")
    y = lambda b: "O" if b else "X"  # noqa: E731
    g = lambda v, d=2: "-" if v is None else f"{v:.{d}f}"  # noqa: E731
    print(f"RPP 회전 {g(ref['rpp_turn'])} s/구간, L1 재개입 {g(ref['l1_reint'])} s/구간, L1 접촉 판 {ref['l1_contact']},"
          f" 기준 줄(RPP · L1) 두 방향 10판 {y(ref['ref_ok'])}")
    print("| 후보 | 성공(두 방향 10판) | 회전 s (≤ RPP+0.5) | 시간 차이 vs RPP s (2 SE) | 접촉 판 (L1 이하) | 10 s 멈춤 구간"
          f" | 재개입 s (≤ L1/2) | 통과{'' if rpp_time else '(시간 뺌)'} |")
    print("|---|---|---|---|---|---|---|---|")
    for c, v in res.items():
        k = v["checks"]
        ts = ", ".join(f"{d} {diff:+.1f} ({2 * se:.1f})" if diff is not None else f"{d} -"
                       for d, (diff, se) in v["times"].items())
        print(f"| {c} | {v['ok']}/{v['n']} {y(k['success'])} | {g(v['turn'])} {y(k['turn'])} | {ts} {y(k['time'])}"
              f" | {v['contact_reps']} {y(k['contact'])} | {v['blocked']} {y(k['blocked'])}"
              f" | {g(v['reint'])} {y(k['reint'])} | {'(기준)' if c == L1 else y(v['pass'])} |")
    passed = [c for c in (S_ORDER if cands is None else cands) if c in res and res[c]["pass"]]
    if cands is None:
        print(f"\n통과(문턱 작은 순): {passed or '없음'} → 고름: {passed[0] if passed else '없음'}")
    else:
        print(f"\n통과: {passed or '없음'}")


# ---- G ----
def g_mode(legs):
    yaw = [r["end_yaw_err_rad"] for r in legs]
    have = [abs(v) for v in yaw if v is not None]
    ok = sum(r["ok"] for r in legs)
    near = sum(r["end_err_m"] is not None and r["end_err_m"] <= G_END_M for r in legs)
    stall = sum((r["stall_far_s"] or 0) > STALL_S or r["blocked"] > 0 for r in legs)
    full = complete(legs, G_LEGS)
    yaw_ok = len(have) == len(yaw) and bool(have) and max(have) <= G_YAW_MAX
    return {"n": len(legs), "ok": ok, "near": near, "stall": stall, "complete": full,
            "yaw_mean": mean(have), "yaw_max": max(have) if have else None, "yaw_missing": len(yaw) - len(have),
            "time": mean(r["time_s"] for r in legs if r["ok"]),
            "pass": full and ok == len(legs) and near == len(legs) and stall == 0 and yaw_ok}


def g_table(rows):
    rows = [r for r in rows if r["scenario"] == "e3_side"]
    ctls = list(dict.fromkeys(r["controller"] for r in rows))
    modes = {c: g_mode([r for r in rows if r["controller"] == c]) for c in ctls}
    pairs = {}
    for c in ctls:
        if c == ONCE or c.endswith("_S_once"):
            continue
        once = ONCE if c == L1 else c + "_S_once"
        if once not in modes:
            continue
        a, b = modes[c], modes[once]
        pairs[c] = {"once": once, "pass": a["pass"] and b["pass"],
                    "yaw_mean": mean([a["yaw_mean"], b["yaw_mean"]]), "time": mean([a["time"], b["time"]])}
    good = sorted((v["yaw_mean"], v["time"], c) for c, v in pairs.items() if v["pass"])
    return {"modes": modes, "pairs": pairs, "pick": good[0][2] if good else None,
            "passed": [c for *_, c in good]}


def pick_g(rows):
    res = g_table(rows)
    deg = lambda v: "-" if v is None else f"{math.degrees(v):.1f}"  # noqa: E731
    g = lambda v: "-" if v is None else f"{v:.1f}"  # noqa: E731
    print("| controller | 성공 | 끝 ≤ 0.05 m | 10 s 멈춤 구간 | 끝 yaw 오차 ° (평균, 최대; ≤ 6.9) | 시간 s | 세 출발점 10판 | 통과 |")
    print("|---|---|---|---|---|---|---|---|")
    for c, m in res["modes"].items():
        miss = f", 없음 {m['yaw_missing']}" if m["yaw_missing"] else ""
        print(f"| {c} | {m['ok']}/{m['n']} | {m['near']}/{m['n']} | {m['stall']} | {deg(m['yaw_mean'])}, {deg(m['yaw_max'])}{miss}"
              f" | {g(m['time'])} | {'O' if m['complete'] else 'X'} | {'O' if m['pass'] else 'X'} |")
    print()
    for c, v in res["pairs"].items():
        print(f"- {c} (once 짝 {v['once']}): 두 모드 {'통과' if v['pass'] else '탈락'}, 끝 yaw 평균 {deg(v['yaw_mean'])}°,"
              f" 시간 {g(v['time'])} s")
    print(f"\n통과(끝 yaw 평균 작은 순, 그다음 시간): {res['passed'] or '없음'} → 고름: {res['pick'] or '없음'}")


# ---- 같다 ----
def time_runs(scenario):
    """그 장면에서 시간 비교에 쓰는 판."""
    if scenario == "f_cart":
        return lambda r: bool(r["ok"]) and r["truth_in_band"] is True
    if scenario == "c_moving":
        return lambda r: bool(r["ok"]) and r["in_corridor"] is True
    return lambda r: bool(r["ok"])


def same_table(rows, base, ctls):
    out = []
    use_time = base != RPP  # 기준 10절: RPP 대비 시간만 합격 조건에서 뺀다
    for scen in dict.fromkeys(r["scenario"] for r in rows):
        keep = time_runs(scen)
        old = lambda r: bool(r["ok"]) and r["in_corridor"] is True  # noqa: E731
        for leg in dict.fromkeys(r["leg"] for r in rows if r["scenario"] == scen):
            here = [r for r in rows if r["scenario"] == scen and r["leg"] == leg]
            b = [r for r in here if r["controller"] == base]
            for c in ctls:
                legs = [r for r in here if r["controller"] == c]
                row = {"scenario": scen, "leg": leg, "controller": c, "n": len(legs), "ok": sum(r["ok"] for r in legs),
                       "contact": contact_reps(legs), "blocked": sum(r["blocked"] > 0 for r in legs),
                       "path_mean": mean(r["path_err_mean_m"] for r in legs),
                       "path_max": max((r["path_err_max_m"] for r in legs if r["path_err_max_m"] is not None),
                                       default=None),
                       "base_n": len(b), "base_ok": sum(r["ok"] for r in b), "base_contact": contact_reps(b),
                       "time_n": (sum(keep(r) for r in legs), sum(keep(r) for r in b))}
                diff, se = welch([r["time_s"] for r in legs if keep(r)], [r["time_s"] for r in b if keep(r)])
                row["diff"], row["se"] = diff, se
                row["time_ok"] = diff is not None and diff <= 2 * se
                if scen == "f_cart":  # 옛 기준(계획 · 실제 모두 띠 안)도 함께 적는다(6절)
                    row["old_n"] = (sum(old(r) for r in legs), sum(old(r) for r in b))
                    row["old_diff"], row["old_se"] = welch([r["time_s"] for r in legs if old(r)],
                                                           [r["time_s"] for r in b if old(r)])
                row["complete"] = complete(legs, [leg]) and complete(b, [leg])
                if not b or not legs:
                    row["same"], row["why"] = None, "기준 없음" if not b else "후보 줄 없음"
                elif use_time and diff is None:
                    row["same"], row["why"] = None, "시간 판 부족"
                else:
                    row["same"] = (row["complete"] and row["ok"] >= row["base_ok"] - 1
                                   and row["contact"] <= row["base_contact"]
                                   and (row["time_ok"] or not use_time))
                out.append(row)
    return out


def same(rows, base, ctls):
    rule = "성공 · 접촉 · 시간, 10판" if base != RPP else "성공 · 접촉, 10판. 시간은 참고"
    print("| 장면 | 구간 | controller | 성공 | 접촉 판 | 10 s 멈춤 구간 | 시간 차이 vs 기준 s (2 SE) [쓴 판] | 시간 규칙"
          f" | 경로 이탈 m (평균, 최대) | 같다({rule}) |")
    print("|---|---|---|---|---|---|---|---|---|---|")
    for r in same_table(rows, base, ctls):
        ts = "-" if r["diff"] is None else f"{r['diff']:+.1f} ({2 * r['se']:.1f})"
        ts += f" [{r['time_n'][0]}/{r['time_n'][1]}]"
        if "old_n" in r:
            od = "-" if r["old_diff"] is None else f"{r['old_diff']:+.1f} ({2 * r['old_se']:.1f})"
            ts += f"; 옛 기준 {od} [{r['old_n'][0]}/{r['old_n'][1]}]"
        dev = "-" if r["path_mean"] is None else f"{r['path_mean']:.3f}, {r['path_max']:.3f}"
        word = f"판정 불가({r['why']})" if r["same"] is None else ("O" if r["same"] else "X")
        if r["same"] is not None and not r["complete"]:
            word += "(10판 안 됨)"
        print(f"| {r['scenario']} | {r['leg'] or '-'} | {r['controller']} | {r['ok']}/{r['n']} (기준 {r['base_ok']}/{r['base_n']})"
              f" | {r['contact']} (기준 {r['base_contact']}) | {r['blocked']} | {ts}"
              f" | {'O' if r['time_ok'] else 'X'} | {dev} | {word} |")


def parts(rows, ctls):
    """구간 시간을 회전 · 정지 · 주행으로 나눈다(성공 구간 평균). 보고서의 'RPP와 시간 차이가 어디서 나는가'."""
    print("| 장면 | 구간 | controller | 시간 s | 회전 s | 정지 s | 주행 s | 주행 속도 m/s | 경로 길이 m | 재개입 s"
          " | 경로 이탈 m (평균, 최대) |")
    print("|---|---|---|---|---|---|---|---|---|---|---|")
    g = lambda v, d=1: "-" if v is None else f"{v:.{d}f}"  # noqa: E731
    for scen in dict.fromkeys(r["scenario"] for r in rows):
        for leg in dict.fromkeys(r["leg"] for r in rows if r["scenario"] == scen):
            for c in ctls:
                legs = [r for r in rows if (r["scenario"], r["leg"], r["controller"]) == (scen, leg, c) and r["ok"]]
                if not legs:
                    continue
                m = lambda k: mean(r[k] for r in legs)  # noqa: E731
                px = max((r["path_err_max_m"] for r in legs if r["path_err_max_m"] is not None), default=None)
                print(f"| {scen} | {leg or '-'} | {c} | {g(m('time_s'))} | {g(m('turn_s'))} | {g(m('stop_s'))}"
                      f" | {g(m('drive_s'))} | {g(m('drive_vx'), 2)} | {g(m('path_m'), 2)} | {g(m('mid_reint_cmd_s'), 2)}"
                      f" | {g(m('path_err_mean_m'), 3)}, {g(px, 3)} |")


# ---- 주기 놓침 ----
def loops_table(rows, ctls, base=RPP):
    out = []
    for scen in dict.fromkeys(r["scenario"] for r in rows):
        names = SCENE_LEGS.get(scen) or list(dict.fromkeys(r["leg"] for r in rows if r["scenario"] == scen))

        def cell(ctl, scen=scen, names=names):
            legs = [r for r in rows if r["scenario"] == scen and r["controller"] == ctl]
            fast = [r for r in legs if r.get("rtf") is not None and r["rtf"] >= RTF_MIN]
            # 실시간 비나 놓침 수를 모르는 줄, 모자란 판이 있으면 판정하지 않는다
            known = (complete(legs, names) and all(r.get("rtf") is not None for r in legs)
                     and all(r.get("missed_loops") is not None for r in legs))
            return len(fast), sum(r["missed_loops"] for r in fast) if known else None, len(legs) - len(fast)
        bn, bm, bslow = cell(base)
        for c in ctls:
            n, m, slow = cell(c)
            row = {"scenario": scen, "controller": c, "n": n, "missed": m, "slow": slow,
                   "base_n": bn, "base_missed": bm, "base_slow": bslow}
            row["ok"] = None if not n or not bn or m is None or bm is None else m / n <= bm / bn
            out.append(row)
    return out


def loops(rows, ctls):
    print(f"| 장면 | controller | 놓침 수 / 구간 수 (실시간 비 ≥ {RTF_MIN}) | RPP 놓침 수 / 구간 수 | 느린 구간 (RPP) | RPP보다 많지 않다 |")
    print("|---|---|---|---|---|---|")
    g = lambda v: "-" if v is None else str(v)  # noqa: E731
    for r in loops_table(rows, ctls):
        word = "판정 불가(모르는 줄 또는 10판 안 됨)" if r["ok"] is None else ("O" if r["ok"] else "X")
        print(f"| {r['scenario']} | {r['controller']} | {g(r['missed'])} / {r['n']} | {g(r['base_missed'])} / {r['base_n']}"
              f" | {r['slow']} ({r['base_slow']}) | {word} |")


def main(argv):
    mode = argv[0] if argv else ""
    if mode == "S":
        pick_s(load(argv[1:]))
    elif mode == "G":
        pick_g(load(argv[1:]))
    elif mode in ("SAME", "PARTS", "SFINAL", "LOOPS") and "--" in argv:
        i = argv.index("--")
        if mode == "SFINAL":
            pick_s(load(argv[i + 1:]), argv[1:i], rpp_time=False)
        elif mode == "SAME":
            same(load(argv[i + 1:]), argv[1], argv[2:i])
        elif mode == "LOOPS":
            loops(load(argv[i + 1:]), argv[1:i])
        else:
            parts(load(argv[i + 1:]), argv[1:i])
    else:
        print(__doc__)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
