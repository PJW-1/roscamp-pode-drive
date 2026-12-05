#!/usr/bin/env python3
"""G9b 칸 판정(주 세션, 2026-12-06): CRITERIA.md 2 · 3절을 그대로 센다. 판 결과를 보기 전에 썼다.

    python3 g9b_judge.py <yield_metrics.py --json 출력 jsonl> [--test stage0] [--base baseline]

입력은 판마다 {"facts": ..., "discard": [...]} 한 줄. 버린 판(discard가 비지 않음)은 세지 않는다.
CRITERIA에 없는 것을 정한 곳(이 파일에서만):
- I1 · I2의 "사건 수"는 칸의 모든 사건 수다(시험 칸 · 기준선 둘 다 3개 이상). 중앙값은 그 값이 있는 사건으로 내고, 값 있는 사건이 없으면 판정 못 함.
- S2 · W1 ~ W4 · I3 · I4는 유효 판 가운데 값이 None인 판이 하나라도 있으면 그 항목은 판정 못 함(빼고 세지 않는다, Codex 검토).
- 장면 판정의 앞뒤: 판 수 부족 → 판정 못 함, 그 밖에 안전 · 나빠짐에 하나라도 걸림 → 불합격, 그 밖에 S1(또는 S2 · S3 · S4 ·
  W1 ~ W4)이 판정 못 함 → 판정 못 함, 그 밖에 나아짐이 하나라도 → 합격, 없으면 효과 없음.
"""
import argparse
import json
import math
import statistics as st
import sys

NEED = {"fleet8": 4, "p3park": 2}
SHIPPED = {"fleet8": 8}


def vals(runs, key):
    """유효 판 모두의 값. 하나라도 None이면 None(그 항목은 판정 못 함)."""
    v = [r.get(key) for r in runs]
    return None if any(x is None for x in v) else v


def two_se(a, b):
    return 2 * math.sqrt(st.variance(a) / len(a) + st.variance(b) / len(b))


def worse(test, base, key, sign, floor, label, out):
    """sign +1: 시험 칸이 클수록 나쁨, -1: 작을수록 나쁨. 평균 차이가 2 SE와 floor를 모두 넘으면 나빠짐."""
    a, b = vals(test, key), vals(base, key)
    if a is None or b is None or len(a) < 2 or len(b) < 2:
        out.append(f"{label}: 판정 못 함 (값 없는 판 시험 {sum(r.get(key) is None for r in test)} · "
                   f"기준선 {sum(r.get(key) is None for r in base)}, 또는 판 2개 미만)")
        return None
    d, se = st.fmean(a) - st.fmean(b), two_se(a, b)
    bad = sign * d > se and sign * d > floor
    out.append(f"{label}: 시험 {st.fmean(a):.3f} 기준선 {st.fmean(b):.3f} 차이 {d:+.3f} 2SE {se:.3f} 문턱 {floor} -> "
               f"{'나빠짐' if bad else '아님'}")
    return bad


def better(test, base, key, sign, floor, label, out, need_se=True):
    a, b = vals(test, key), vals(base, key)
    if a is None or b is None or len(a) < 2 or len(b) < 2:
        out.append(f"{label}: 판정 못 함 (값 없는 판 시험 {sum(r.get(key) is None for r in test)} · "
                   f"기준선 {sum(r.get(key) is None for r in base)}, 또는 판 2개 미만)")
        return None
    d = st.fmean(a) - st.fmean(b)
    se = two_se(a, b)
    ok = sign * d > floor and (sign * d > se if need_se else True)
    out.append(f"{label}: 시험 {st.fmean(a):.3f} 기준선 {st.fmean(b):.3f} 차이 {d:+.3f} 2SE {se:.3f} 문턱 {floor}"
               f"{'' if need_se else ' (2SE 안 봄)'} -> {'나아짐' if ok else '아님'}")
    return ok


def ep_values(runs, key):
    return [e[key] for r in runs for e in r["episodes"] if e.get(key) is not None]


def ep_count(runs):
    return sum(len(r["episodes"]) for r in runs)


def judge_scene(scene, test, base, out):
    out.append(f"### {scene}: 시험 칸 유효 {len(test)}판 {[r['run'] for r in test]}, 기준선 유효 {len(base)}판 {[r['run'] for r in base]}")
    if len(test) < NEED[scene] or len(base) < NEED[scene]:
        out.append(f"판 수 부족(칸마다 {NEED[scene]}판 이상) -> 판정 못 함")
        return "판정 못 함"
    fails, unknown = [], []
    # S1
    ct = [r["contacts"] for r in test]
    if any(c is None for c in ct):
        out.append(f"S1 접촉: 모르는 판 {sum(c is None for c in ct)} -> 판정 못 함"); unknown.append("S1")
    else:
        out.append(f"S1 접촉 합: 시험 {sum(ct)} (기준선 {[r['contacts'] for r in base]}) -> {'불합격' if sum(ct) else '통과'}")
        if sum(ct):
            fails.append("S1")
    # S2
    gt, gb = vals(test, "min_body_gap"), vals(base, "min_body_gap")
    if gt is None or gb is None:
        out.append(f"S2 최소 몸 틈: 판정 못 함 (값 없는 판 시험 {sum(r.get('min_body_gap') is None for r in test)} · "
                   f"기준선 {sum(r.get('min_body_gap') is None for r in base)})"); unknown.append("S2")
    else:
        bad = min(gt) < min(gb) - 0.01
        out.append(f"S2 최소 몸 틈: 시험 {min(gt) * 1000:.1f} mm 기준선 {min(gb) * 1000:.1f} mm -> {'불합격' if bad else '통과'}")
        if bad:
            fails.append("S2")
    # S3
    lt, lb = sum(r.get("end_why") == "limit" for r in test), sum(r.get("end_why") == "limit" for r in base)
    out.append(f"S3 900 s 못 끝냄: 시험 {lt} 기준선 {lb} -> {'불합격' if lt > lb else '통과'}")
    if lt > lb:
        fails.append("S3")
    # S4
    if scene in SHIPPED:
        need = SHIPPED[scene]
        st_, sb = sum((r.get("shipped") or 0) >= need for r in test), sum((r.get("shipped") or 0) >= need for r in base)
        out.append(f"S4 출고 {need} 채운 판: 시험 {st_} 기준선 {sb} -> {'불합격' if st_ < sb else '통과'}")
        if st_ < sb:
            fails.append("S4")
    # W1 ~ W4
    for key, sign, floor, label in (("coverage_truth", -1, 0.03, "W1 덮음(참)"), ("stopped_ratio", +1, 0.05, "W2 정지 비율"),
                                    ("orders_done", +1, 10.0, "W3 출고 끝 시각"), ("lap_time", +1, 20.0, "W4 바퀴 시간")):
        if key == "orders_done" and scene not in SHIPPED:
            continue
        w = worse(test, base, key, sign, floor, label, out)
        if w:
            fails.append(label.split()[0])
        elif w is None:
            unknown.append(label.split()[0])
    # I1 ~ I4
    imp = []
    lt_, lb_ = ep_values(test, "lead"), ep_values(base, "lead")
    nct, ncb = sum(r["episodes_no_conflict"] for r in test), sum(r["episodes_no_conflict"] for r in base)
    et, eb = ep_count(test), ep_count(base)
    if et < 3 or eb < 3 or not lt_ or not lb_:
        out.append(f"I1 너무 일찍 비킴: 판정 못 함 (사건 시험 {et} · 기준선 {eb}, 앞섬 값 있는 사건 {len(lt_)} · {len(lb_)}, "
                   f"no_conflict 시험 {nct} 기준선 {ncb})")
    else:
        ok = nct < ncb and st.median(lt_) < st.median(lb_) - 1.0
        out.append(f"I1 너무 일찍 비킴: no_conflict 시험 {nct} 기준선 {ncb}, 앞섬 중앙값 시험 {st.median(lt_):.2f} 기준선 "
                   f"{st.median(lb_):.2f} (사건 {et} · {eb}, 앞섬 값 {len(lt_)} · {len(lb_)}) -> {'나아짐' if ok else '아님'}")
        if ok:
            imp.append("I1")
    rt, rb = ep_values(test, "resume_delay"), ep_values(base, "resume_delay")
    if et < 3 or eb < 3 or not rt or not rb:
        out.append(f"I2 늦게 다시 감: 판정 못 함 (사건 시험 {et} · 기준선 {eb}, 값 있는 사건 {len(rt)} · {len(rb)})")
    else:
        ok = st.median(rt) < st.median(rb) - 1.0
        out.append(f"I2 늦게 다시 감: 중앙값 시험 {st.median(rt):.2f} 기준선 {st.median(rb):.2f} (값 있는 사건 {len(rt)} · {len(rb)}) -> "
                   f"{'나아짐' if ok else '아님'}")
        if ok:
            imp.append("I2")
    if scene == "p3park":
        a = better(test, base, "coverage_lower_aisle", +1, 0.05, "I3 아래 통로 덮음", out, need_se=False)
        b = better(test, base, "coverage_p3_lines", +1, 0.05, "I3 P-3 줄 덮음", out, need_se=False)
        if a or b:
            imp.append("I3")
    if better(test, base, "stopped_ratio", -1, 0.05, "I4 정지 비율", out):
        imp.append("I4")
    if fails:
        v = "불합격"
    elif unknown:
        v = "판정 못 함"
    else:
        v = "합격" if imp else "효과 없음"
    out.append(f"걸림 {fails}, 판정 못 함 {unknown}, 나아짐 {imp} -> {scene}: {v}")
    return v


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("jsonl")
    ap.add_argument("--test", default="stage0")
    ap.add_argument("--base", default="baseline")
    a = ap.parse_args()
    rows = [json.loads(l) for l in open(a.jsonl, encoding="utf-8") if l.strip()]
    out, verdicts = [], {}
    gone = [(r["facts"]["run"], r["discard"]) for r in rows if r["discard"]]
    out.append(f"버린 판(세지 않음): {gone}")
    for scene in ("fleet8", "p3park"):
        runs = [r["facts"] for r in rows if not r["discard"] and r["facts"]["scene"] == scene]
        test = [f for f in runs if f["cell"] == a.test]
        base = [f for f in runs if f["cell"] == a.base]
        if not test and not base:
            continue
        verdicts[scene] = judge_scene(scene, test, base, out)
    vs = list(verdicts.values())
    if len(vs) == 2 and "불합격" not in vs and "합격" in vs:
        total = "합격"
    elif "불합격" in vs:
        total = "불합격"
    elif len(vs) < 2 or "판정 못 함" in vs:
        total = "판정 못 함"
    else:
        total = "효과 없음"
    out.append(f"== G9b {a.test} 대 {a.base}: {verdicts} -> 종합 {total}")
    print("\n".join(out))


if __name__ == "__main__":
    sys.exit(main())
