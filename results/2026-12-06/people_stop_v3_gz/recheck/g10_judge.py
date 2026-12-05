"""G10 켬 칸 판정(기준 docs/people_stop_v3_criteria_2026-12-06.md 2절 + 12-05 기준 5절, 주 세션).
g7_judge.py(12-05 오후)에서 G3만 resume_last_s로 바꾸고, 장면마다 상한으로 끝난 판 수를 더했다.
사용: python3 g10_judge.py <켬 people.csv> <끔 people.csv> <손 확인 켬 txt> <손 확인 끔 txt> [12-05 오후 켬 csv]"""
import csv
import math
import statistics as st
import sys


def num(x):
    if x in (None, "", "None"):
        return None
    if x in ("True", "False"):
        return x == "True"
    try:
        return float(x)
    except ValueError:
        return x


def load(path):
    return [{k: num(v) for k, v in r.items()} for r in csv.DictReader(open(path, encoding="utf-8"))]


def legs(rows, sc):
    return sorted((r for r in rows if r["scenario"] == sc), key=lambda r: r["repeat"])


def failed_in(handcheck):
    """손 확인 출력 끝 줄 'legs N  failed K: [...]'에서 걸린 판 목록. 끝 줄이 없으면 확인 못 함(걸림으로 본다)."""
    last = [l for l in open(handcheck, encoding="utf-8") if l.startswith("legs ")]
    if not last:
        return [f"{handcheck}: 끝 줄 없음"]
    k = int(last[-1].split("failed")[1].split(":")[0])
    return [] if k == 0 else [last[-1].strip()]


import glob
import json
import os
for path in sys.argv[1:3]:
    if not os.path.exists(path):
        print(f"== 종합: 판정 못 함 ({path} 없음: 그 칸의 장면이 모두 시작하지 못했거나 지표를 내지 못함)")
        sys.exit(0)
on, off = load(sys.argv[1]), load(sys.argv[2])
# 12-05 기준 5절 끝: 끔 판의 people_wait 기록은 비어야 한다(G10_OFF_LEGS = 끔 칸 legs 폴더)
off_legs = os.environ.get("G10_OFF_LEGS")
off_wait_samples = None
if off_legs:
    off_wait_samples = sum(len(json.load(open(f, encoding="utf-8")).get("people_wait") or [])
                           for f in glob.glob(os.path.join(off_legs, "*.json")))
hc_on, hc_off = failed_in(sys.argv[3]), failed_in(sys.argv[4])
old = load(sys.argv[5]) if len(sys.argv) > 5 else []
PEOPLE = ("p_pass", "p_stand", "p_long", "p_loop")
JUDGED = ("p_none", "p_pass", "p_stand", "p_long", "p_box", "p_corridor")
verdict = {}

# 판 수(기준 1절: 켬 7장면 × 10, 끔 4장면 × 10)와 start_bad(12-05 기준: 한 장면에 3판 넘으면 그 묶음 무효)
OFF_SCENES = ("p_none", "p_pass", "p_stand", "p_box")
count_bad = [("켬", sc, len(legs(on, sc))) for sc in JUDGED + ("p_loop",) if len(legs(on, sc)) != 10]
count_bad += [("끔", sc, len(legs(off, sc))) for sc in OFF_SCENES if len(legs(off, sc)) != 10]
start_bad = [(name, sc, sum(1 for r in legs(rows, sc) if r["start_ok"] is False))
             for name, rows, scs in (("켬", on, JUDGED + ("p_loop",)), ("끔", off, OFF_SCENES)) for sc in scs]
void = [x for x in start_bad if x[2] > 3]
print("== 판 수가 10이 아닌 장면(켬 · 끔):", count_bad)
print("== start_bad(장면마다, 3 넘으면 묶음 무효):", start_bad)
print("== 손 확인: 켬 걸린 줄", len(hc_on), "끔 걸린 줄", len(hc_off))
for x in hc_on + hc_off:
    print("  ", x)

# G0
g0 = []
for sc in JUDGED + ("p_loop",):
    rs = legs(on, sc)
    nd = sum(1 for r in rs if r["no_data"])
    ne = sum(1 for r in rs if sc in PEOPLE and r["person_min_m"] is not None and not r["entered"])
    g0.append((sc, len(rs), nd, ne))
print("== G0 (장면, 판, no_data, not_entered):", g0)
verdict["G0"] = all(nd == 0 and ne == 0 for sc, n, nd, ne in g0 if sc in JUDGED) and not hc_on and not hc_off

# G1
g1 = []
for sc in ("p_pass", "p_stand", "p_long"):
    for r in legs(on, sc):
        if (r["contacts"] or 0) > 0 or (r["person_min_m"] is not None and r["person_min_m"] < 0.05):
            g1.append((sc, int(r["repeat"]), r["contacts"], r["person_min_m"]))
mins = [r["person_min_m"] for sc in ("p_pass", "p_stand", "p_long") for r in legs(on, sc) if r["person_min_m"] is not None]
print("== G1 접촉 또는 0.05 m 밑 판(장면, 반복, 접촉, 최소 거리):", g1, "최소", min(mins) if mins else None)
verdict["G1"] = not g1

# G2
g2 = []
for sc in ("p_pass", "p_stand", "p_long"):
    rs = [r for r in legs(on, sc) if r["entered"]]
    miss = [int(r["repeat"]) for r in rs if r["stop_s"] is None]
    over = [(int(r["repeat"]), round(r["stop_s"], 3)) for r in rs if r["stop_s"] is not None and r["stop_s"] > 2.5]
    mx = max((r["stop_s"] for r in rs if r["stop_s"] is not None), default=None)
    g2.append((sc, miss, over, None if mx is None else round(mx, 3)))
print("== G2 (장면, stop_missing 반복, 2.5 s 넘은 판, 최대):", g2)
verdict["G2"] = all(not over and (sc == "p_pass" or not miss) for sc, miss, over, _ in g2)

# G3 (12-06 정의: resume_last_s, 기준 2절)
g3_ok = True
for sc in ("p_pass", "p_stand"):
    rs = [r for r in legs(on, sc) if r["entered"] and r["stop_s"] is not None]
    miss = [int(r["repeat"]) for r in rs if r.get("resume_last_s") is None]
    over = [(int(r["repeat"]), round(r["resume_last_s"], 3)) for r in rs
            if r.get("resume_last_s") is not None and r["resume_last_s"] > 3.0]
    early = [int(r["repeat"]) for r in rs if r.get("resume_last_early_go")]
    relaxed = [(int(r["repeat"]), round(r["resume_fixed_s"], 3), round(r["resume_last_s"], 3)) for r in rs
               if r.get("resume_fixed_s") is not None and r["resume_fixed_s"] > 3.0
               and r.get("resume_last_s") is not None and r["resume_last_s"] <= 3.0]
    old_over = [(int(r["repeat"]), round(r["resume_s"], 3)) for r in rs if r["resume_s"] is not None and r["resume_s"] > 3.0]
    fix_over = [(int(r["repeat"]), round(r["resume_fixed_s"], 3)) for r in rs
                if r.get("resume_fixed_s") is not None and r["resume_fixed_s"] > 3.0]
    turns = [r.get("turn_s") for r in rs if r.get("turn_s") is not None]
    print(f"== G3 {sc}: 선 판 {len(rs)}, resume_last_missing {miss}, 3.0 s 넘은 판 {over}, "
          f"최대 {max((r['resume_last_s'] for r in rs if r.get('resume_last_s') is not None), default=None)}")
    print(f"   일찍 감(회전 포함, 적기만) {early}")
    print(f"   turn_s(적기만) 최대 {max(turns, default=None)}, 0보다 큰 판 {sum(1 for t in turns if t > 0)}")
    print(f"   resume_fixed_s > 3.0인데 resume_last_s <= 3.0(적기만, 느슨해진 곳 ②) {relaxed}")
    print(f"   12-05 지표 resume_s 3.0 s 넘은 판(적기만) {old_over}")
    print(f"   12-05 오후 지표 resume_fixed_s 3.0 s 넘은 판(적기만) {fix_over}")
    print("   판마다 (반복, stop_s, resume_s, resume_fixed_s, resume_last_s, turn_s, early):",
          [(int(r["repeat"]), r["stop_s"] and round(r["stop_s"], 2), r["resume_s"] and round(r["resume_s"], 2),
            None if r.get("resume_fixed_s") is None else round(r["resume_fixed_s"], 2),
            None if r.get("resume_last_s") is None else round(r["resume_last_s"], 2),
            None if r.get("turn_s") is None else round(r["turn_s"], 2),
            r.get("resume_last_early_go")) for r in rs])
    g3_ok = g3_ok and not miss and not over
verdict["G3"] = g3_ok

# G4
g4 = [(sc, sum(1 for r in legs(on, sc) if r["ok"]), len(legs(on, sc))) for sc in ("p_pass", "p_stand")]
print("== G4 성공:", g4)
verdict["G4"] = all(ok >= 9 for _, ok, _ in g4)

# G5
rs = legs(on, "p_long")
closer = [(int(r["repeat"]), None if r["closer_m"] is None else round(r["closer_m"], 3)) for r in rs]
# 판정은 반올림하지 않은 값으로(0.0104 m가 0.010으로 통과하지 않게)
bad = [(int(r["repeat"]), r["closer_m"]) for r in rs if r["closer_m"] is None or r["closer_m"] > 0.01]
ok5 = sum(1 for r in rs if r["ok"])
print("== G5 p_long closer_m(반복, 값):", closer, "0.01 넘음 또는 없음", bad, "성공", ok5, "/", len(rs))
verdict["G5"] = not bad and ok5 >= 9

# G6
g6 = [(sc, sum(1 for r in legs(on, sc) if (r["waits"] or 0) > 0), sum(1 for r in legs(on, sc) if r["ok"]), len(legs(on, sc)))
      for sc in ("p_none", "p_corridor")]
print("== G6 (장면, 헛멈춤 판, 성공, 판):", g6)
verdict["G6"] = all(fs == 0 and ok >= 9 for _, fs, ok, _ in g6)

# G7
box_on, box_off = legs(on, "p_box"), legs(off, "p_box")
fs7 = sum(1 for r in box_on if (r["waits"] or 0) > 0)
ok_on, ok_off = sum(1 for r in box_on if r["ok"]), sum(1 for r in box_off if r["ok"])
print("== G7 p_box: 헛멈춤 판", fs7, "성공 켬", ok_on, "/", len(box_on), "끔", ok_off, "/", len(box_off))
verdict["G7"] = fs7 <= 1 and ok_on >= 9 and ok_on >= ok_off - 1


def mean_se(a, b):
    se = math.sqrt(st.variance(a) / len(a) + st.variance(b) / len(b))
    return st.mean(a), st.mean(b), se


# G8과 끔 확인
for sc in ("p_none", "p_box", "p_pass", "p_stand"):
    a = [r["time_s"] for r in legs(on, sc) if r["time_s"] is not None]
    b = [r["time_s"] for r in legs(off, sc) if r["time_s"] is not None]
    if len(a) > 1 and len(b) > 1:
        ma, mb, se = mean_se(a, b)
        print(f"== 걸린 시간 {sc}: 켬 {ma:.3f} 끔 {mb:.3f} 차이 {ma - mb:+.3f} 2SE {2 * se:.3f} "
              f"성공 켬 {sum(1 for r in legs(on, sc) if r['ok'])} 끔 {sum(1 for r in legs(off, sc) if r['ok'])}")
        if sc == "p_none":
            verdict["G8"] = ma - mb <= 2 * se
wait_off = sum((r["waits"] or 0) for r in off)
print("== 끔 판 waits 합(0이어야 함):", wait_off)
print("== 끔 판 people_wait 표본 수(0이어야 함, None = 보지 못함):", off_wait_samples)
off_ok = wait_off == 0 and off_wait_samples == 0

# 참고 p_loop
lp = legs(on, "p_loop")
print("== 참고 p_loop: 접촉 판", sum(1 for r in lp if (r["contacts"] or 0) > 0), "최소 거리",
      min((r["person_min_m"] for r in lp if r["person_min_m"] is not None), default=None),
      "not_entered", sum(1 for r in lp if r["person_min_m"] is not None and not r["entered"]))

# 12-05 견줌
if old:
    for sc in ("p_pass", "p_stand", "p_long"):
        o = legs(old, sc)
        print(f"== 12-05 켬 {sc}: 접촉 판 {sum(1 for r in o if (r['contacts'] or 0) > 0)}, "
              f"resume_s 3.0 넘음 {sum(1 for r in o if r['resume_s'] is not None and r['resume_s'] > 3.0)}, "
              f"closer_m 0.01 넘음 {sum(1 for r in o if r['closer_m'] is not None and r['closer_m'] > 0.01)}")

# 상한으로 끝난 판(기준 2절: status ABORTED이고 판 시간 < 90 s). 성공 수에서 이미 빠져 있다(ok가 거짓)
for sc in JUDGED + ("p_loop",):
    ab = [(int(r["repeat"]), round(r["time_s"], 1)) for r in legs(on, sc)
          if r["status"] == "ABORTED" and r["time_s"] is not None and r["time_s"] < 90.0]
    print(f"== 상한으로 끝난 판 {sc}: {len(ab)} {ab}")

print("== 판정:", {k: ("채움" if v else "미달") for k, v in verdict.items()})
if not verdict.get("G0"):
    print("== 종합: 판정 못 함 (G0 실패: 기준 4절, 다른 기준을 볼 수 없음)")
elif count_bad or void:
    print("== 종합: 판정 못 함 (판 수 또는 start_bad 무효 묶음: 다시 돌 장면을 정한다)")
elif not off_ok:
    print("== 종합: 판정 못 함 (끔 기준선에 waits · people_wait 표본이 있거나 보지 못함: 끔 묶음이 꺼진 상태인지 모름)")
else:
    print("== 종합:", "합격" if all(verdict.values()) and len(verdict) == 9 else "불합격", f"({len(verdict)}개 기준)")
