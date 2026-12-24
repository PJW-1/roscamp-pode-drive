#!/usr/bin/env python3
"""판 하나를 README의 기준으로 센다. 닿은 수는 사람이 눈으로 본 값을 받는다(기록만으로는 모형과의 거리를 알 수 없다).

    python3 judge.py <기록 폴더> <TAG> --touch 0 [--why "불합격 까닭"]
    python3 judge.py <기록 폴더> <TAG> --cpu        로봇 CPU와 새 기능의 기록만
"""
import argparse
import csv
import datetime
import json
import re
from collections import Counter
from pathlib import Path

ORDERS = 4
BAD = ("ROBOT_ISOLATED", "COMM_LOST", "GOAL_FAILED", "ROBOT_FAULT", "CLEAN_STUCK", "POSE_SUSPECT", "POSE_RECOVERED")
AFTER = ("ZONE_MARKED_BLOCKED", "REROUTE", "CLEAN_LINE_DEFERRED", "CLEAN_LINE_SKIPPED")
THREAD = re.compile(r"pose watch thread (\d+)")
LINE = re.compile(r"\[(\d+\.\d+)\] \[(pode\d)\.pode_fsm\]: PERSON_DODGE (.*)")
# 회피를 끈 12-23 실물 판(1223_c3)의 pode_fsm CPU 평균(한 코어 %). 견줄 값
CPU_1223 = {"pode1": 28.6, "pode2": 35.0, "pode3": 29.8}


def hm(t):
    return datetime.datetime.fromtimestamp(t).strftime("%H:%M:%S")


def fleet(path):
    shipped, events, laps, broken = set(), [], 0, 0
    lines = open(path, encoding="utf-8", errors="replace").read().splitlines() if path.exists() else []
    if not lines:
        return shipped, events, laps, "관제 기록 없음"
    for k, line in enumerate(lines):
        try:
            r = json.loads(line)
        except json.JSONDecodeError:
            broken += k < len(lines) - 1  # 마지막 줄은 Ctrl+C로 끊길 수 있다
            continue
        if r.get("out") == "ReportOrderCmd" and r["status"] == "SHIPPED":
            shipped.add(r["order_id"])
        elif r.get("out") == "EventOut":
            laps += r["code"] == "CLEAN_LAP_DONE"
            if r["code"] in BAD + AFTER:
                events.append((r["t"], r["robot"], r["code"], str(r["detail"])[:90]))
    return shipped, events, laps, f"관제 기록에서 깨진 {broken}줄" if broken else ""


def dodges(lines):
    """끼어든 구간마다 [(시각, 로봇, 대응들, 넘김, 길이 s, 끝난 까닭)]."""
    out, now = [], {}
    for line in lines:
        m = LINE.search(line)
        if not m:
            continue
        t, robot, rest = float(m[1]), m[2], m[3]
        if rest.startswith("off "):
            if robot in now:
                t0, modes, handed = now.pop(robot)
                w = re.search(r"why=(\w+) after=([\d.]+)s", rest)
                out.append((t0, robot, modes, handed, float(w[2]), w[1]))
            continue
        mode = re.search(r"mode=(\w+)", rest)[1]
        if rest.startswith("on "):
            if robot in now:  # 목표가 끝나거나 취소되면 off 줄 없이 끝난다
                t0, modes, handed = now.pop(robot)
                out.append((t0, robot, modes, handed, None, "off 줄 없음(목표 끝 · 취소)"))
            now[robot] = (t, [mode], False)
        elif robot in now:
            t0, modes, handed = now[robot]
            now[robot] = (t0, modes if modes[-1] == mode else [*modes, mode], handed or rest.startswith("handover "))
    return sorted(out + [(t0, r, m, h, None, "기록 끝") for r, (t0, m, h) in now.items()])


def cpu(path, tids=()):
    """tids: 위치 잃음 확인(LOC_WATCH)이 도는 스레드 번호들(로봇 기록의 "pose watch thread"). 다시 뜬 pode_fsm은 번호가 바뀐다."""
    rows = list(csv.DictReader(open(path, encoding="utf-8")))
    out = {}
    for key, pick in (("pode_fsm", lambda r: r["kind"] == "proc" and r["name"].startswith("pode_fsm")),
                      ("위치", lambda r: r["kind"] == "thread" and r["tid"] in tids),
                      ("보드", lambda r: r["kind"] == "board")):
        v = sorted(float(r["cpu_pct"]) for r in rows if pick(r))
        if v:
            out[key] = (sum(v) / len(v), v[int(len(v) * 0.95)], v[-1])
    return out


NOTES = ["| 로봇 | 라이다만으로 사람이라고 본 수 | 위치를 잃었다고 선 수 | 다시 찾은 수 |", "|---|---|---|---|"]


def cpu_table(load, on):
    show = lambda v: " · ".join(f"{x:.1f}" for x in v) if v else "-"  # noqa: E731
    out = ["| 로봇 | pode_fsm 평균 · 95 % · 최대(한 코어 %) | 그중 위치 잃음 확인(LOC_WATCH) | 회피를 끈 12-23 판의 평균 | 보드 평균 · 95 % · 최대 |", "|---|---|---|---|---|"]
    out += [f"| {r} | {show(c.get('pode_fsm'))} | {show(c.get('위치'))} | {CPU_1223.get(r, 0):.0f} | {show(c.get('보드'))} |" for r, c in load.items()]
    if "LOC_WATCH" in on and not all(c.get("위치") for c in load.values()):
        out += ["", "LOC_WATCH를 켰는데 그 스레드의 CPU 줄이 없는 로봇이 있다: 로봇 기록에 `pose watch thread`가 있는지 본다"]
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("data", type=Path)
    ap.add_argument("tag")
    ap.add_argument("--touch", type=int, help="사람 모형 · 벽 · 상자 · 로봇끼리 닿은 수(눈으로 본 값)")
    ap.add_argument("--why", default="")
    ap.add_argument("--cpu", action="store_true", help="CPU와 새 기능의 기록만 찍는다")
    a = ap.parse_args()
    up = [x.split() for x in open(a.data / "fleet" / f"up_{a.tag}.txt", encoding="utf-8")]
    robots, off = [x[0] for x in up], up[0][2:] and " ".join(up[0][2:]).removeprefix("비전뺌=")
    given = a.data / "fleet" / f"on_{a.tag}.txt"
    on = given.read_text(encoding="utf-8").strip() if given.exists() else "기록 없음"
    shipped, events, laps, broken = fleet(a.data / "fleet" / f"fleet_{a.tag}.jsonl")
    runs, missing, load, notes = [], [broken] if broken else [], {}, []
    if not any((a.data / f"pc_bag_{a.tag}").glob("*.mcap*")):
        missing.append("PC bag")
    for r in robots:
        log, table = a.data / "robot" / r / f"launch_{a.tag}.log", a.data / "robot" / r / f"cpu_{a.tag}.csv"
        lines = open(log, encoding="utf-8", errors="replace").read().splitlines() if log.exists() else []
        if lines:
            runs += dodges(lines)
            count = lambda word: sum(word in x for x in lines)  # noqa: E731, B023
            notes.append(f"| {r} | {count('PERSON_MOVER at=')} | {count(': POSE_SUSPECT ')} | {count(': POSE_RECOVERED ')} |")
        else:
            missing.append(f"{r} launch")
        if not any((a.data / "robot" / r / a.tag).glob("*.mcap*")):
            missing.append(f"{r} bag")
        load[r] = cpu(table, set(THREAD.findall("\n".join(lines)))) if table.exists() else {}
        if not {"pode_fsm", "보드"} <= set(load[r]):
            missing.append(f"{r} cpu")
    if a.cpu:
        print("\n".join([f"# {a.tag}: 로봇 CPU (켠 새 기능: {on})", "", *cpu_table(load, on), "", *NOTES, *notes]))
        return 0
    runs.sort()
    isolated = [e for e in events if e[2] == "ROBOT_ISOLATED"]
    full = len(robots) == 3
    rows = [("닿음 0(사람 모형 · 벽 · 상자 · 로봇끼리, 눈으로 봄)", "안 적음" if a.touch is None else a.touch, None if a.touch is None else a.touch == 0)]
    # 기록이 빠져서 모자라게 센 값은 불합격이 아니라 보류로 적는다
    lost = any("launch" in m for m in missing)
    if full:
        rows += [("격리 0", len(isolated), False if isolated else None if broken else True), (f"주문 {ORDERS}건 모두 출고", len(shipped), len(shipped) >= ORDERS or (None if broken else False)),
                 ("회피 작동 1번 이상", len(runs), bool(runs) or (None if lost else False))]
    if any(ok is False for _, _, ok in rows):
        final = "불합격"
    elif missing or any(ok is None for _, _, ok in rows):
        final = "보류(빠진 값이 있다)"
    else:
        final = "합격" if full else "기록만(한 대 단계에는 합격 기준이 없다)"
    out = [f"# {a.tag}: {final}", "", f"로봇 {' '.join(robots)}, 회피를 뺀 로봇 {off or '없음'}, 켠 새 기능 {on}", "", "| 기준 | 값 | 판정 |", "|---|---|---|"]
    out += [f"| {k} | {v} | {'보류' if ok is None else '합격' if ok else '**불합격**'} |" for k, v, ok in rows]
    if final == "불합격":
        out += ["", f"불합격 까닭: {a.why or '(아직 안 적음. --why로 적는다)'}"]
    out += ["", f"빠진 기록: {', '.join(missing) or '없음'}", "", "## 회피가 끼어든 구간", ""]
    out += [f"- {hm(t)} {r}: {' → '.join(m)}{', 관제에 넘김' if h else ''}, {'-' if s is None else f'{s:.1f} s'}, 끝 {w}" for t, r, m, h, s, w in runs] or ["- 없음"]
    count = Counter(x for _, _, m, _, _, _ in runs for x in m)
    out += ["", f"대응 수: {dict(count) or '없음'}, 관제에 넘김 {sum(h for *_, h, _, _ in runs)}번", "", "## 새 기능의 기록", "",
            *NOTES, *notes, "", "## CPU", "", *cpu_table(load, on)]
    out += ["", f"출고 {sorted(shipped)}, 청소 바퀴 {laps}", "", "## 관제 사건", ""]
    out += [f"- {hm(t)} {r} {c} {d}" for t, r, c, d in events] or ["- 없음"]
    text = "\n".join(out)
    (a.data / f"judge_{a.tag}.md").write_text(text + "\n", encoding="utf-8")
    print(text)
    return 1 if final == "불합격" else 2 if final.startswith("보류") else 0


if __name__ == "__main__":
    raise SystemExit(main())
