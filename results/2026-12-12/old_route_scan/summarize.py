#!/usr/bin/env python3
"""events.csv(scan_kept.py 출력)와 run_counts.csv를 README용 표로 묶는다(읽기만).

쓰는 법: python3 summarize.py events.csv run_counts.csv

로그만으로 본 나이의 세 갈래(README 2절):
  A 바로 앞 changed: 사슬 첫 줄 앞 1.6 s 안에 changed 줄 -> 나이 ≤ age_changed_s (코드로 확인)
  B 다리 중간: A가 아니고 사슬 첫 줄 앞 2 s 안에 다리 경계가 없음
     -> 나이 ≤ chain_s + 1.6 s (BT가 1 Hz로 계속 다시 계획했다는 가정)
  C 다리 첫 요청일 수 있음: A도 B도 아님 -> 로그로는 나이를 모른다
"""

import collections
import csv
import sys

FLAG_AGE_S = 10.0  # 15:00 지시의 예: 나이 10 s 넘음
FLAG_FIRST_M = 0.2  # 첫 점 0.2 m 넘음
CHAIN_GAP_S = 1.6  # scan_kept.CHAIN_GAP_S
CIRCLE_MARGIN_M = 0.08  # robots.csv 위치와 bag 참 자세의 최대 차이(README 2.4절)


def num(x):
    try:
        return float(x)
    except (TypeError, ValueError):
        return None


def line(*cells):
    print("| " + " | ".join("-" if c in (None, "") else str(c) for c in cells) + " |")


def short(run):
    return run.split("gz_runs/", 1)[-1].replace("/launch.log", "")


def log_class(r):
    """-> (갈래, 로그로 본 나이 위 한계 s 또는 None)."""
    a = num(r["age_changed_s"])
    if a is not None:
        return "A", a
    if r["log_kind"] == "mid_leg":
        return "B", (num(r["chain_s"]) or 0.0) + CHAIN_GAP_S
    return "C", None


def contact(r):
    """-> 진열대 접촉 판정 글."""
    s = num(r["shelf_min_m"])
    if s is not None:
        return f"{'닿음' if s <= 0 else '안 닿음'}(참 자세 {s:+.3f})"
    c = num(r["shelf_circle_min_m"])
    if c is not None:
        word = "안 닿음" if c > CIRCLE_MARGIN_M else "판단 못 함"
        return f"{word}(외접원 {c:+.3f})"
    return "자료 없음"


def main(events_csv, counts_csv):
    rows = list(csv.DictReader(open(events_csv, encoding="utf-8")))
    counts = list(csv.DictReader(open(counts_csv, encoding="utf-8")))
    sets = {c["run_dir"]: c["set"] for c in counts}

    def set_of(r):
        return sets.get(short(r["run"]).rsplit("/launch_", 1)[0], "그 밖")

    print("## 1. 묶음별 판 수")
    agg = collections.OrderedDict()
    for c in counts:
        a = agg.setdefault(c["set"], [0, 0, 0, 0])
        a[0] += 1
        a[1] += int(c["keep_on_lines"]) > 0
        a[2] += int(c["kept"])
        a[3] += int(c["changed"])
    line("묶음", "launch 로그", "길 유지 켬 줄 있음", "kept", "changed")
    line(*["---"] * 5)
    for s, a in agg.items():
        line(s, *a)

    print("\n## 2. 사건 수(역할 · 방법)")
    for k, v in sorted(collections.Counter((r["role"], r["method"]) for r in rows).items()):
        print(k, v)

    print("\n## 3. bag으로 나이 · 첫 점을 잰 사건")
    line(
        "판",
        "로봇",
        "역할",
        "방법",
        "나이 s",
        "첫 점 m",
        "참 자세-첫 점 m",
        "로그 갈래",
        "진열대",
        "끝",
    )
    line(*["---"] * 10)
    for r in rows:
        if r["method"] in ("exact", "rebuild"):
            cls, bound = log_class(r)
            tag = cls if bound is None else f"{cls}(≤{bound:.1f})"
            line(
                short(r["run"]),
                r["robot"],
                r["role"],
                r["method"],
                r["age_s"],
                r["first_m"],
                r["first_truth_m"],
                tag,
                contact(r),
                r["end"],
            )
    print("\n### 3.1 로그 갈래 검증(bag으로 잰 나이가 로그 위 한계를 넘는가)")
    bad = 0
    for r in rows:
        if r["method"] in ("exact", "rebuild"):
            cls, bound = log_class(r)
            age = num(r["age_s"])
            if bound is not None and age is not None and age > bound + 0.05:
                bad += 1
                print("넘음", short(r["run"]), r["robot"], r["t_rel_s"], cls, bound, age)
    print("A/B인데 잰 나이가 위 한계를 넘은 사건:", bad)
    old = [
        r
        for r in rows
        if r["method"] in ("exact", "rebuild") and (num(r["age_s"]) or 0) > FLAG_AGE_S
    ]
    print("10 s 넘는 사건의 로그 갈래:", dict(collections.Counter(log_class(r)[0] for r in old)))

    print("\n## 4. 로그만 있는 운반 로봇 사건의 갈래")
    logc = [r for r in rows if r["method"] == "log" and r["role"] == "carrier"]
    cls = collections.Counter(log_class(r)[0] for r in logc)
    print(f"사건 {len(logc)}: {dict(sorted(cls.items()))}")
    for k in ("A", "B"):
        b = [log_class(r)[1] for r in logc if log_class(r)[0] == k]
        if b:
            print(f"{k} 위 한계 최대 {max(b):.1f} s, 10 s 넘음 {sum(x > FLAG_AGE_S for x in b)}")
    cs = [r for r in logc if log_class(r)[0] == "C"]
    if cs:
        bounds = []
        for r in cs:
            b = [num(r["age_upper_s"]), num(r["age_last_changed_s"])]
            b = [x for x in b if x is not None]
            bounds.append(min(b) if b else None)
        known = [b for b in bounds if b is not None]
        other = sum(r["other_nav_between"] == "yes" for r in cs)
        span = f"{min(known):.1f}~{max(known):.1f}" if known else "-"
        print(f"C {len(cs)}건: 사이 다른 다리 있음 {other}, ", end="")
        print(f"두 위 한계 중 작은 값 범위 {span} s, 모름 {len(cs) - len(known)}")
    print("\n### 4.1 갈래 C(로그로 나이를 모름) 운반 로봇 사건")
    head = ["판", "로봇", "시각 s", "새 길 m", "지킨 길 m", "사슬 s", "경계-사슬 s"]
    head += [
        "같은 목표 앞 다리 s",
        "사이 다른 다리",
        "다른 목표 위 한계 s",
        "마지막 changed 위 한계 s",
    ]
    head += ["진열대", "막힘", "끝"]
    line(*head)
    line(*["---"] * len(head))
    for r in logc:
        if log_class(r)[0] == "C":
            line(
                short(r["run"]),
                r["robot"],
                r["t_rel_s"],
                r["new_m"],
                r["kept_m"],
                r["chain_s"],
                r["leg_gap_s"],
                r["same_target_prev_s"],
                r["other_nav_between"],
                r["age_upper_s"],
                r["age_last_changed_s"],
                contact(r),
                r["blocked"],
                r["end"],
            )

    print("\n## 5. 따로 적을 것: 운반 로봇, 나이 > 10 s, 첫 점 > 0.2 m (bag으로 잰 것)")
    flag = [
        r
        for r in rows
        if r["role"] == "carrier"
        and (num(r["age_s"]) or 0) > FLAG_AGE_S
        and (num(r["first_m"]) or 0) > FLAG_FIRST_M
    ]
    print(len(flag), [short(r["run"]) for r in flag])

    print("\n## 6. 사건 뒤 접촉 · 막힘(역할별)")
    for role in ("carrier", "cleaner"):
        rs = [r for r in rows if r["role"] == role]
        words = collections.Counter(contact(r).split("(")[0] for r in rs)
        blk = sum(1 for r in rs if r["blocked"])
        print(f"{role}: 사건 {len(rs)}, 진열대 {dict(words)}, 막힘 있음 {blk}")
    for col, name in (("shelf_min_m", "참 자세"), ("shelf_circle_min_m", "외접원")):
        g = [num(r[col]) for r in rows if r["role"] == "carrier"]
        g = [x for x in g if x is not None]
        if g:
            print(f"운반 로봇 {name} 진열대 틈 최소 {min(g):.4f} ({len(g)}건)")
    rob = [num(r["robot_min_m"]) for r in rows if num(r["robot_min_m"]) is not None]
    print("다른 로봇과 중심 0.25 m 안에 든 사건", len(rob), "몸 틈 최소", min(rob) if rob else None)
    kinds = collections.Counter(
        b.split(":")[0]
        for r in rows
        if r["role"] == "carrier"
        for b in r["blocked"].split("; ")
        if b
    )
    print("운반 로봇 막힘 종류", dict(kinds))
    ends = collections.Counter(r["end"] for r in rows if r["role"] == "carrier")
    print("운반 로봇 끝", dict(ends))

    print("\n## 7. 요청 묶음의 사건")
    for r in rows:
        if set_of(r) != "그 밖":
            print(set_of(r), short(r["run"]), r["robot"], r["role"], r["method"], r["age_s"])


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
