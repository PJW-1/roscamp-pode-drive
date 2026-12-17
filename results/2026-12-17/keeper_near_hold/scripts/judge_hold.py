# ---- 두 후보 세기:  judge_hold.py <runs 폴더> <푼 bag 폴더> > tables.md  (못 쓰는 판 이름만: judge_hold.py bad <runs> <bags>) ----
# 기준은 ../README.md. 세는 법은 ../../keeper_near/scripts/judge.py 그대로이고 0.10 m 안에서 처음 보인 막힘만 따로 센다
import sys
from pathlib import Path

sys.path.insert(1, str(Path(__file__).resolve().parents[2] / "keeper_near/scripts"))
from judge import ENDS, LIMIT_S, MORE, look, spread  # noqa: E402
from drives import DRIVES  # noqa: E402

SKIP_M = 0.10
CELLS = (("off", "끔(오전 기록)"), ("h05", "near_hold_s 0.5"), ("h10", "near_hold_s 1.0"))


def top(events):
    return max((e[1] for e in events), default=0.0)


def main():
    rows, bad = look(*sys.argv[-2:], cells=CELLS, skip_m=SKIP_M)
    if sys.argv[1] == "bad":
        print("\n".join(sorted({n for n, _ in bad})))
        return
    print(f"못 쓰는 판 {len({n for n, _ in bad})} {bad}\n")
    total = {}
    for cell, _ in CELLS:
        mine = [r for (c, *_), r in rows.items() if c == cell]
        total[cell] = dict(near=[e for r in mine for e in r["near"]], body=[e for r in mine for e in r["body"]],
                           change=sum(len(r["found"]) for r in mine), side=sum(c[4] for r in mine for c in r["found"]),
                           fail=sum(r["fail"] for r in mine), asks=sum(r["asks"] for r in mine),
                           back=sum(r["back"] for r in mine), early=sum(r["early"] for r in mine),
                           follow=[x for r in mine for x in r["follow"]])
    off = total["off"]
    print("## 판정\n\n| 기준 | " + " | ".join(label for _, label in CELLS) + " |\n|---|---|---|---|")
    good = {c: [] for c, _ in CELLS[1:]}

    def row(name, tell, ok):
        cells = [tell(off)]
        for c in good:
            good[c].append(ok(total[c]))
            cells.append(f"{tell(total[c])} {'합격' if good[c][-1] else '**미달**'}")
        print(f"| {name} | " + " | ".join(cells) + " |")

    row(f"1. 가까운 막힘 → 새 길, 최대 {LIMIT_S} s 이하", lambda n: f"{top(n['near']):.2f} s", lambda n: top(n["near"]) <= LIMIT_S)
    for k, name in (("change", "2. 길 바꾼 횟수"), ("side", "2. 옆 통로 갈아탐"), ("fail", "3. 길 못 만듦")):
        row(f"{name}, 끔 × {MORE} = {MORE * off[k]:.1f}번 이하", lambda n, k=k: f"{n[k]}번", lambda n, k=k: n[k] <= MORE * off[k] + 1e-9)
    print("| 모두 | | " + " | ".join("**합격**" if all(v) else "**미달**" for v in good.values()) + " |")
    if bad or not off["near"]:
        print("\n**판정 못 함**: " + ("못 쓰는 판이 있다" if bad else "끔에서 가까운 막힘이 한 번도 없다"))

    print("\n## 기록만\n\n| | " + " | ".join(label for _, label in CELLS) + " |\n|---|---|---|---|")
    stay = lambda n: [e for e in n["near"] if e[4] is None]  # noqa: E731
    for name, tell in (
            ("가까운 막힘(0.10 ~ 0.5 m) s", lambda n: spread([e[1] for e in n["near"]])),
            (f"그 가운데 {LIMIT_S} s 넘은 수", lambda n: sum(e[1] > LIMIT_S for e in n["near"])),
            ("그 가운데 새 길을 받기 전에 0.10 m 안으로 들어온 것 s", lambda n: spread([e[1] for e in n["near"] if e[4] is not None])),
            ("0.10 m 안으로 들어오지 않은 것 s", lambda n: spread([e[1] for e in stay(n)])),
            ("0.10 m 안 막힘 s(들어온 때부터)", lambda n: spread([e[1] for e in n["body"]])),
            ("막힌 길을 따라간 시간 s(D24의 세는 법)", lambda n: spread(n["follow"])),
            ("10 s 안에 되돌아감", lambda n: n["back"]), ("새 규칙으로 바꿈", lambda n: n["early"]), ("요청", lambda n: n["asks"])):
        print(f"| {name} | " + " | ".join(str(tell(total[c])) for c, _ in CELLS) + " |")
    print("\n## 가까운 막힘이 끝난 까닭 s\n\n| 칸 | " + " | ".join(ENDS.values()) + " |\n|---|" + "---|" * len(ENDS))
    for cell, label in CELLS:
        print(f"| {label} | " + " | ".join(spread([e[1] for e in total[cell]["near"] if e[2] == k]) for k in ENDS) + " |")

    print("\n## 달림마다(늦춤 다섯의 합, 끔 → 0.5 → 1.0)\n\n| 달림 | 가까운 막힘 | 그 최대 s | 길 바뀜 | 옆 통로 | 길 못 만듦 |\n|---|---|---|---|---|---|")
    for d in DRIVES:
        sets = [[r for (c, e, _), r in rows.items() if (c, e) == (cell, d)] for cell, _ in CELLS]
        tell = lambda f: " → ".join(str(f(s)) for s in sets)  # noqa: E731
        print(f"| {d} | {tell(lambda x: sum(len(r['near']) for r in x))} | "
              f"{tell(lambda x: format(top([e for r in x for e in r['near']]), '.2f'))} | {tell(lambda x: sum(len(r['found']) for r in x))} | "
              f"{tell(lambda x: sum(c[4] for r in x for c in r['found']))} | {tell(lambda x: sum(r['fail'] for r in x))} |")
    for cell, label in CELLS[1:]:
        print(f"\n## {label}: 오래 걸린 가까운 막힘 10개\n")
        long = sorted(((e, d, p) for (c, d, p), r in rows.items() if c == cell for e in r["near"]), key=lambda x: -x[0][1])
        for (t, took, why, ahead, inside), d, p in long[:10]:
            print(f"- {d} 늦춤 {p}: 첫 요청 뒤 {t - DRIVES[d][1]:.1f} s, {ahead:.2f} m 앞, {took:.2f} s, {ENDS[why]}"
                  + ("" if inside is None else f"({inside - t:.2f} s 뒤 0.10 m 안으로 들어옴)"))
    print(f"\n전역 지도 간격 p50 {min(r['gap'] for r in rows.values()):.2f} ~ {max(r['gap'] for r in rows.values()):.2f} s, "
          f"입력 늦음 최대 {max(r['late'] for r in rows.values()):.3f} s")


if __name__ == "__main__":
    main()
