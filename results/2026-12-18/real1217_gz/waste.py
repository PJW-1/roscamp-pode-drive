#!/usr/bin/env python3
"""헛시간 · 헛걸음 정리(판정 안 함). waste.py <판 폴더> → waste.json과 요약 글.
관제가 보낸 다리(명령 ~ 결과)와 그 사이 빈 시간을 시간 순서로 나누고, 이동이 청소나 도착으로 이어졌는지 본다.
시각은 시뮬 시간, 자리는 로봇이 보고한 자세(fleet_record.jsonl, 약 5 Hz)다."""
import json
import math
import re
import statistics
import sys
from bisect import bisect_left, bisect_right
from collections import defaultdict
from pathlib import Path

CLEANER, CARRIERS = "pode3", ("pode1", "pode2")
STILL_M, STILL_RAD, STILL_S = 0.01, 0.1, 3.0  # 이만큼도 안 움직인 채 이만큼 넘게 있으면 서 있는 것
HELD = re.compile(r"(\S+) is held by (pode\d)|(pode\d) (?:is )?(?:near|on|too close|within)")
BAD = ("CLEAN_AVOID_STOP", "CLEAN_SKIPPED", "CLEAN_LINE_DEFERRED", "CLEAN_LINE_SKIPPED", "CLEAN_DETOUR_FAILED")


def load(folder):
    records = []
    for line in open(folder / "fleet_record.jsonl", encoding="utf-8"):
        try:
            records.append(json.loads(line))
        except ValueError:  # 도는 판의 마지막 줄
            continue
    return [r for r in records if "t" in r]


class Run:
    def __init__(self, records):
        self.records, self.end = records, records[-1]["t"]
        self.track = defaultdict(list)
        for r in records:
            if r.get("in") == "on_robot_state":
                self.track[r["args"][0]].append((r["t"], *r["args"][1:5]))
        self.events = [(r["t"], r["robot"], r["code"], r["detail"]) for r in records if r.get("out") == "EventOut"]

    def part(self, robot, t0, t1):
        tr = self.track[robot]
        return tr[bisect_left(tr, (t0,)):bisect_right(tr, (t1, math.inf))]

    def moved(self, robot, t0, t1):
        tr = self.part(robot, t0, t1)
        return (sum(math.dist(a[1:3], b[1:3]) for a, b in zip(tr, tr[1:], strict=False)),
                sum(abs(math.remainder(b[3] - a[3], math.tau)) for a, b in zip(tr, tr[1:], strict=False)))

    def stills(self, robot, t0, t1, least=STILL_S):
        """제자리에서 움직이지 않은 구간 [(시작, 끝, 자리)]."""
        out, start = [], None
        for p in self.part(robot, t0, t1):
            if start and math.dist(p[1:3], start[1:3]) <= STILL_M and abs(math.remainder(p[3] - start[3], math.tau)) <= STILL_RAD:
                last = p
                continue
            if start and last[0] - start[0] >= least:
                out.append((start[0], last[0], (round(start[1], 3), round(start[2], 3))))
            start = last = p
        if start and last[0] - start[0] >= least:
            out.append((start[0], last[0], (round(start[1], 3), round(start[2], 3))))
        return out

    def legs(self, robot):
        """한 로봇이 받은 이동 [(이름, 시작, 끝, 결과)]."""
        out, now = [], {}
        for r in self.records:
            if r.get("out") in ("MoveCmd", "MoveOrderCmd") and r["robot"] == robot:
                if r["out"] == "MoveOrderCmd" and r["goal_id"] in now:
                    continue  # 같은 주문의 이어 보내기
                out += [(name, t0, r["t"], "replaced") for name, t0 in now.values()]
                now = {r["goal_id"]: (r.get("target_id") or f"to {r['base'][-1]['end_node']}", r["t"])}
            elif r.get("in") == "on_move_result" and r["args"][0] == robot and r["args"][1] in now:
                name, t0 = now.pop(r["args"][1])
                out.append((name, t0, r["t"], "ok" if r["args"][2] else str(r["args"][3])))
        return out + [(name, t0, self.end, "running") for name, t0 in now.values()]

    def parked_s(self, robot, t0, t1):
        """t0 ~ t1 가운데 운반 로봇이 주차 칸에 들어간(DOCKED at P-) 뒤 다음 이동 명령을 받기 전이던 시간(s)."""
        marks = [(0.0, True)]  # 판을 시작할 때는 주차 칸에 서 있다
        marks += [(t, d.startswith("at P-")) for t, who, c, d in self.events if who == robot and c == "DOCKED"]
        marks += [(r["t"], False) for r in self.records if r.get("out") == "MoveOrderCmd" and r["robot"] == robot]
        total, marks = 0.0, sorted(marks)
        for (a, parked), (b, _) in zip(marks, [*marks[1:], (self.end, False)], strict=True):
            if parked:
                total += max(0.0, min(b, t1) - max(a, t0))
        return total


def cleaner(run):
    said = [(t, c, d) for t, who, c, d in run.events if who == CLEANER]
    t_start = next((t for t, c, _ in said if c == "CLEAN_LAP_START"), 0.0)
    t_stop = next((t for t, c, _ in said if c == "CLEAN_LAPS_END"), run.end)
    legs = [g for g in run.legs(CLEANER) if g[1] >= t_start - 0.5 and g[1] < t_stop]
    rows, at = [], t_start
    for i, (name, t0, t1, how) in enumerate(legs):
        if t0 - at > 0.5:
            rows += gaps(run, said, at, t0)
        after = [(c, d) for t, c, d in said if t1 - 0.3 <= t <= (legs[i + 1][1] if i + 1 < len(legs) else t_stop) + 0.05]
        follow = legs[i + 1][0] if i + 1 < len(legs) else ""
        bad = next((f"{c} {d}" for c, d in after if c in BAD), "")
        if name.startswith("clean_detour"):
            # 이어서 같은 줄을 조금이라도 닦았거나 닿은 곳이 줄 끝이라 줄을 마쳤으면 쓸모 있는 이동이다
            k = name.rsplit("_", 1)[1]
            nxt = next((g for g in legs[i + 1:] if g[0] != name), None)
            swept = nxt is not None and nxt[0] == f"clean_line_{k}" and (nxt[3] == "ok" or run.moved(CLEANER, nxt[1], nxt[2])[0] >= 0.05)
            swept = swept or any(c == "CLEAN_LINE_DONE" and d.startswith(f"line {k} ") for c, d in after)
            kind = "돌아가기" if swept else "헛걸음"
        elif name.startswith("clean_line"):
            kind = "줄 청소" if how == "ok" else "줄 청소(도중에 끊김)"
        elif name.startswith("clean_edge"):
            kind = "가장자리 되돌아옴" if "back" in name else "가장자리 청소"
        else:
            kind = "비킴 · 집 · 시작 자리"
        far, turned = run.moved(CLEANER, t0, t1)
        rows.append(dict(kind=kind, name=name, t0=round(t0, 1), s=round(t1 - t0, 1), m=round(far, 2), turned_deg=round(math.degrees(turned)),
                         result=how, why=(bad or cut(said, t1) or f"다음 다리 {follow}")[:170] if kind == "헛걸음" else "",
                         stood=[(round(a, 1), round(b - a, 1), p) for a, b, p in run.stills(CLEANER, t0, t1)]))
        at = t1
    if t_stop - at > 0.5:
        rows += gaps(run, said, at, t_stop)
    return rows, t_start, t_stop


def cut(said, t):
    """다리가 도중에 끊긴 때 관제가 적은 사건."""
    return next((f"{c} {d}" for at, c, d in said if abs(at - t) <= 0.6 and c in ("CLEAN_YIELD", "CLEAN_HOME", "CLEAN_STUCK")), "")


def gaps(run, said, t0, t1):
    """다리가 없는 시간을 기다리는 까닭이 바뀌는 때마다 나눈다."""
    turns = [t for t, c, _ in said if t0 + 0.5 < t < t1 - 0.5 and c in ("CLEAN_LINE_WAIT", "CLEAN_LINE_DEFERRED", "CLEAN_LINE_SKIPPED", "CLEAN_AT_HOME")]
    marks = [t0, *sorted(set(turns)), t1]
    return [gap(run, said, a, b) for a, b in zip(marks, marks[1:], strict=False)]


def gap(run, said, t0, t1):
    """다리가 없는 시간: 그 사이(없으면 바로 앞)에 관제가 적은 까닭."""
    inside = [(c, d) for t, c, d in said if t0 - 0.3 <= t < t1 - 0.05]
    useless = 0.0
    code, detail = next(((c, d) for c, d in inside if c == "CLEAN_LINE_WAIT"), inside[-1] if inside else ("", "까닭을 적은 사건 없음"))
    hit = HELD.search(detail)
    who = (hit[2] or hit[3]) if hit else next(iter(re.findall(r"pode[12]", detail)), "")
    if code == "CLEAN_LINE_WAIT" and who:
        useless = run.parked_s(who, t0, t1)
        kind = "서 있음: 주차한 로봇 기다림" if useless > (t1 - t0) / 2 else "서 있음: 움직이는 로봇 기다림"
    elif code in ("CLEAN_LINE_DEFERRED", "CLEAN_AVOID_STOP"):
        kind = "서 있음: 미룬 뒤 다시 볼 때까지"
    elif not inside:
        kind = "서 있음: 까닭 없음"
    else:
        kind = "서 있음: 그 밖"
    return dict(kind=kind, name=code, t0=round(t0, 1), s=round(t1 - t0, 1), m=round(run.moved(CLEANER, t0, t1)[0], 2), parked_s=round(useless, 1), why=detail[:170])


def carriers(run):
    rows = []
    for robot in CARRIERS:
        busy, now = [], None  # 도킹 · 물건 싣기처럼 원래 서서 하는 일
        for r in run.records:
            if r.get("out") in ("DockCmd", "FillCmd", "SwapCmd") and r.get("robot") == robot:
                now = r["t"]
            elif r.get("in") in ("on_dock_result", "on_fill_result", "on_swap_result") and r["args"][0] == robot and now is not None:
                busy.append((now, r["t"]))
                now = None
        said = [(t, c, d) for t, who, c, d in run.events if who == robot]
        for name, t0, t1, how in run.legs(robot):
            tr = run.part(robot, t0, t1)
            if len(tr) < 2:
                continue
            far, turned = run.moved(robot, t0, t1)
            straight = math.dist(tr[0][1:3], tr[-1][1:3])
            stood = []
            for a, b, p in run.stills(robot, t0, t1):
                if not any(x - 0.5 <= a and b <= y + 0.5 for x, y in busy):
                    why = [(c, d) for t, c, d in said if a - 2.0 <= t <= b]
                    stood.append((round(a, 1), round(b - a, 1), p, f"{why[-1][0]} {why[-1][1][:110]}" if why else "까닭을 적은 사건 없음"))
            rows.append(dict(robot=robot, leg=name, t0=round(t0, 1), s=round(t1 - t0, 1), m=round(far, 2), straight_m=round(straight, 2),
                             turned_deg=round(math.degrees(turned)), result=how, stood=stood))
    return rows


def main():
    folder = Path(sys.argv[1])
    run = Run(load(folder))
    rows, t0, t1 = cleaner(run)
    total = defaultdict(lambda: [0, 0.0, 0.0])
    for r in rows:
        total[r["kind"]][0] += 1
        total[r["kind"]][1] += r["s"]
        total[r["kind"]][2] += r["m"]
    print(f"청소 로봇 {t0:.0f} ~ {t1:.0f} s ({t1 - t0:.0f} s)")
    for kind, (n, s, m) in sorted(total.items(), key=lambda kv: -kv[1][1]):
        print(f"  {kind}: {n}번, {s:.0f} s({100 * s / (t1 - t0):.0f} %), {m:.1f} m")
    print("헛걸음")
    for r in rows:
        if r["kind"] == "헛걸음":
            print(f"  {r['t0']} {r['name']} {r['s']} s {r['m']} m [{r['result']}] {r['why']}")
    print(f"주차를 마친 운반 로봇을 기다린 시간 {sum(r.get('parked_s', 0.0) for r in rows):.0f} s")
    sent = defaultdict(int)
    for r in rows:
        if r["name"].startswith(("clean_line", "clean_edge_")):
            sent[r["name"]] += 1
    print("두 번 넘게 보낸 줄", {k: n for k, n in sent.items() if n > 2})
    laps = [(round(t, 1), d) for t, who, c, d in run.events if c == "CLEAN_LAP_DONE"]
    for lap in laps:
        print("바퀴", *lap)
    recover = {}
    for robot, tr in run.track.items():
        recover[robot] = [(round(b[0], 1), round(b[1], 2), round(b[2], 2)) for a, b in zip(tr, tr[1:], strict=False)
                          if b[4] == "RECOVERING" and a[4] != "RECOVERING"]
        print(f"자가 복구 {robot} {len(recover[robot])}번 {recover[robot]}")
    print("서 있음(3 s 넘게)")
    for r in rows:
        if r["kind"].startswith("서 있음") and r["s"] >= STILL_S:
            print(f"  {r['t0']} {r['s']} s {r['kind'][6:]}: {r['name']} {r['why']}")
        for a, s, p in r.get("stood", []):
            print(f"  {a} {s} s {r['name']} 도중 {p}")
    trips = carriers(run)
    print("운반 로봇: 직선의 2배 넘게 돌거나(0.3 m 넘는 이동), 540도 넘게 돌거나, 5 s 넘게 선 이동")
    for r in trips:
        wide = r["straight_m"] > 0.3 and r["m"] > 2.0 * r["straight_m"]
        slow = [s for s in r["stood"] if s[1] >= 5.0]
        if wide or r["turned_deg"] > 540 or slow:
            print(f"  {r['t0']} {r['robot']} {r['leg']}: {r['s']} s, {r['m']} m(직선 {r['straight_m']}), 회전 {r['turned_deg']}도, 선 곳 {slow}")
    print("운반 로봇: 같은 목적지 이동의 가운데 값보다 90도 넘게 더 돈 이동")
    by = defaultdict(list)
    for r in trips:
        by[r["leg"]].append(r["turned_deg"])
    for r in trips:
        usual = statistics.median(by[r["leg"]])
        if len(by[r["leg"]]) >= 3 and r["turned_deg"] - usual > 90:
            print(f"  {r['t0']} {r['robot']} {r['leg']}: {r['turned_deg']}도(보통 {usual:.0f}도), {r['s']} s, {r['m']} m")
    out = dict(recover=recover, laps=laps, sent=sent, span=(round(t0, 1), round(t1, 1)), total={k: dict(n=n, s=round(s, 1), m=round(m, 2)) for k, (n, s, m) in total.items()},
               cleaner=rows, carriers=trips)
    (folder / "waste.json").write_text(json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")


if __name__ == "__main__":
    main()
