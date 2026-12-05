"""G7 판정(기준 docs/people_stop_hold_criteria_2026-12-05.md 3절 + 12-05 기준 5절, 주 세션).
people_report.py가 쓴 people.csv(켬 · 끔)와 손 확인 출력에서 G0 ~ G8을 다시 센다. 12-05 켬 csv와 견줄 값도 찍는다.
사용: python3 g7_judge.py <켬 people.csv> <끔 people.csv> <손 확인 켬 txt> <손 확인 끔 txt> [12-05 켬 csv]"""
import ast
import csv
import math
import re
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


ALL = "*"  # 손 확인 출력을 읽지 못하면 모든 장면을 걸린 것으로 본다


def failed_in(handcheck):
    """손 확인 출력 끝 줄 'legs N  failed K: [파일...]'에서 걸린 판의 장면 이름 집합.
    파일을 못 읽거나, 끝 줄이 없거나, 목록을 읽지 못하거나, 걸린 수와 목록 길이가 다르거나,
    파일 이름이 '<장면>_FollowPathGoal_<반복>.json' 꼴이 아니면 {ALL}(확인 못 함 = 모든 장면 걸림)."""
    try:
        last = [l for l in open(handcheck, encoding="utf-8") if l.startswith("legs ")]
        head, tail = last[-1].split(":", 1)
        k = int(head.split("failed")[1])
        files = ast.literal_eval(tail.strip())
    except (OSError, UnicodeDecodeError, IndexError, ValueError, SyntaxError):
        return {ALL}
    if not isinstance(files, list) or len(files) != k:
        return {ALL}
    scenes = set()
    for f in files:
        m = re.fullmatch(r"(.+)_FollowPathGoal_\d+\.json", str(f))
        if not m:
            return {ALL}
        scenes.add(m.group(1))
    return scenes


on, off = load(sys.argv[1]), load(sys.argv[2])
hc_on, hc_off = failed_in(sys.argv[3]), failed_in(sys.argv[4])
old = load(sys.argv[5]) if len(sys.argv) > 5 else []
PEOPLE = ("p_pass", "p_stand", "p_long", "p_loop")
JUDGED = ("p_none", "p_pass", "p_stand", "p_long", "p_box", "p_corridor")
verdict = {}

print("== 손 확인 걸린 장면: 켬", sorted(hc_on), "끔", sorted(hc_off))

# G0
g0 = []
for sc in JUDGED + ("p_loop",):
    rs = legs(on, sc)
    nd = sum(1 for r in rs if r["no_data"])
    ne = sum(1 for r in rs if sc in PEOPLE and r["person_min_m"] is not None and not r["entered"])
    g0.append((sc, len(rs), nd, ne))
print("== G0 (장면, 판, no_data, not_entered):", g0)
# 12-05 기준 5절 G0: 장면 모두. 걸린 장면(no_data · not_entered · 손 확인)의 G1~G8은 모두 실패로 본다.
bad_on = {sc for sc, n, nd, ne in g0 if nd or ne} | hc_on
bad_off = {sc for sc in {r["scenario"] for r in off}
           if any(r["no_data"] or (sc in PEOPLE and r["person_min_m"] is not None and not r["entered"])
                  for r in legs(off, sc))} | hc_off


def clean(scenes, off_scenes=()):
    """그 기준의 장면이 G0에 걸리지 않았는가(켬 · 끔)."""
    return (ALL not in bad_on and ALL not in bad_off and not (set(scenes) & bad_on)
            and not (set(off_scenes) & bad_off))


print("== G0 걸린 장면: 켬", sorted(bad_on), "끔", sorted(bad_off))
verdict["G0"] = not bad_on and not bad_off

# G1
g1 = []
for sc in ("p_pass", "p_stand", "p_long"):
    for r in legs(on, sc):
        if (r["contacts"] or 0) > 0 or (r["person_min_m"] is not None and r["person_min_m"] < 0.05):
            g1.append((sc, int(r["repeat"]), r["contacts"], r["person_min_m"]))
mins = [r["person_min_m"] for sc in ("p_pass", "p_stand", "p_long") for r in legs(on, sc) if r["person_min_m"] is not None]
print("== G1 접촉 또는 0.05 m 밑 판(장면, 반복, 접촉, 최소 거리):", g1, "최소", min(mins) if mins else None)
verdict["G1"] = not g1 and clean(("p_pass", "p_stand", "p_long"))

# G2
g2 = []
for sc in ("p_pass", "p_stand", "p_long"):
    rs = [r for r in legs(on, sc) if r["entered"]]
    miss = [int(r["repeat"]) for r in rs if r["stop_s"] is None]
    over = [(int(r["repeat"]), round(r["stop_s"], 3)) for r in rs if r["stop_s"] is not None and r["stop_s"] > 2.5]
    mx = max((r["stop_s"] for r in rs if r["stop_s"] is not None), default=None)
    g2.append((sc, miss, over, None if mx is None else round(mx, 3)))
print("== G2 (장면, stop_missing 반복, 2.5 s 넘은 판, 최대):", g2)
# 12-05 기준 5절 G2의 장면은 p_stand · p_long이다. p_pass 줄은 적기만 한다.
verdict["G2"] = all(not over and not miss for sc, miss, over, _ in g2 if sc != "p_pass") and clean(("p_stand", "p_long"))

# G3 (새 정의)
g3_ok = True
for sc in ("p_pass", "p_stand"):
    rs = [r for r in legs(on, sc) if r["entered"] and r["stop_s"] is not None]
    miss = [int(r["repeat"]) for r in rs if r.get("resume_fixed_s") is None]
    over = [(int(r["repeat"]), round(r.get("resume_fixed_s"), 3)) for r in rs
            if r.get("resume_fixed_s") is not None and r.get("resume_fixed_s") > 3.0]
    early = [int(r["repeat"]) for r in rs if r.get("resume_fixed_early_go")]
    relaxed = [(int(r["repeat"]), round(r["resume_s"], 3), round(r.get("resume_fixed_s"), 3)) for r in rs
               if r["resume_s"] is not None and r["resume_s"] > 3.0
               and r.get("resume_fixed_s") is not None and r.get("resume_fixed_s") <= 3.0]
    old_over = [(int(r["repeat"]), round(r["resume_s"], 3)) for r in rs if r["resume_s"] is not None and r["resume_s"] > 3.0]
    old_miss = [int(r["repeat"]) for r in rs if r["resume_s"] is None]
    print(f"== G3 {sc}: 선 판 {len(rs)}, resume_fixed_missing {miss}, 3.0 s 넘은 판 {over}, "
          f"최대 {max((r.get("resume_fixed_s") for r in rs if r.get("resume_fixed_s") is not None), default=None)}")
    print(f"   일찍 감(적기만) {early}")
    print(f"   resume_s > 3.0인데 resume_fixed_s <= 3.0(적기만, 3절) {relaxed}")
    print(f"   12-05 지표 resume_s(적기만): 3.0 s 넘은 판 {old_over}, resume_missing {old_miss}")
    print("   판마다 (반복, stop_s, resume_s, resume_fixed_s, early):",
          [(int(r["repeat"]), r["stop_s"] and round(r["stop_s"], 2), r["resume_s"] and round(r["resume_s"], 2),
            r.get("resume_fixed_s") if r.get("resume_fixed_s") is None else round(r.get("resume_fixed_s"), 2),
            r.get("resume_fixed_early_go")) for r in rs])
    g3_ok = g3_ok and not miss and not over
verdict["G3"] = g3_ok and clean(("p_pass", "p_stand"))

# G4
g4 = [(sc, sum(1 for r in legs(on, sc) if r["ok"]), len(legs(on, sc))) for sc in ("p_pass", "p_stand")]
print("== G4 성공:", g4)
verdict["G4"] = all(ok >= 9 for _, ok, _ in g4) and clean(("p_pass", "p_stand"))

# G5
rs = legs(on, "p_long")
closer = [(int(r["repeat"]), r["closer_m"]) for r in rs]  # 문턱과 견줄 때는 반올림하지 않는다
bad = [(k, c) for k, c in closer if c is None or c > 0.01]
ok5 = sum(1 for r in rs if r["ok"])
print("== G5 p_long closer_m(반복, 값):", [(k, c if c is None else round(c, 4)) for k, c in closer], "0.01 넘음 또는 없음", bad, "성공", ok5, "/", len(rs))
verdict["G5"] = not bad and ok5 >= 9 and clean(("p_long",))

# G6
g6 = [(sc, sum(1 for r in legs(on, sc) if (r["waits"] or 0) > 0), sum(1 for r in legs(on, sc) if r["ok"]), len(legs(on, sc)))
      for sc in ("p_none", "p_corridor")]
print("== G6 (장면, 헛멈춤 판, 성공, 판):", g6)
verdict["G6"] = all(fs == 0 and ok >= 9 for _, fs, ok, _ in g6) and clean(("p_none", "p_corridor"))

# G7
box_on, box_off = legs(on, "p_box"), legs(off, "p_box")
fs7 = sum(1 for r in box_on if (r["waits"] or 0) > 0)
ok_on, ok_off = sum(1 for r in box_on if r["ok"]), sum(1 for r in box_off if r["ok"])
print("== G7 p_box: 헛멈춤 판", fs7, "성공 켬", ok_on, "/", len(box_on), "끔", ok_off, "/", len(box_off))
verdict["G7"] = fs7 <= 1 and ok_on >= 9 and ok_on >= ok_off - 1 and clean(("p_box",), ("p_box",))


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
            verdict["G8"] = ma - mb <= 2 * se and clean(("p_none",), ("p_none",))
wait_off = sum((r["waits"] or 0) for r in off)
print("== 끔 판 waits 합(0이어야 함):", wait_off)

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

print("== 판정:", {k: ("채움" if v else "미달") for k, v in verdict.items()})
print("== 종합:", "합격" if all(verdict.values()) and len(verdict) == 9 else "불합격", f"({len(verdict)}개 기준)")
