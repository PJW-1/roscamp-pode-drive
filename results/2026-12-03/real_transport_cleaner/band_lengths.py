"""관제 기록(fleet_record.jsonl)을 재생해 청소 로봇의 CLEAN_HOME · CLEAN_STUCK 때 운반 로봇 띠 길이를 잰다.

    python3 results/2026-12-03/gz_cleaner_baseline/band_lengths.py <기록.jsonl>... [--json 출력.json]

Gazebo 기록과 실물 관제 기록 모두 쓴다(ROS 없음, 레포 뿌리의 pc/fleet_core). 재생은 tools/replay.py와 같고,
기록에 남은 줄이 재생 출력과 한 줄이라도 다르거나 재생이 기록보다 짧으면 "재생 다름"으로 적고 길이를 내지 않는다.
기록에 남은 출력 줄의 사건만 센다(기록이 끝난 뒤 재생이 더 낸 줄은 쓰지 않고, 그 수만 extra_lines로 적는다).
사건마다 운반 로봇 둘의 띠를 실제 경로(clean_band_from_plan 켬) · 곧은 선(끔)으로 그려 길이를 적는다.
관제 상태는 바꾸지 않는다(플래그만 잠깐 뒤집고 되돌리며, 순수 함수 _clean_band · _nav_plan만 부른다).
"""
import argparse
import importlib.util
import json
import math
import re
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
spec = importlib.util.spec_from_file_location("replay", REPO / "tools" / "replay.py")
rp = importlib.util.module_from_spec(spec)
sys.modules["replay"] = rp
spec.loader.exec_module(rp)

NAMED = re.compile(r"cannot yield to (\w+)")


def length(pts) -> float:
    return sum(math.dist(a, b) for a, b in zip(pts, pts[1:])) if pts else 0.0


def bands(tr, other):
    p = tr.params
    was = p.clean_band_from_plan
    out = {}
    try:
        for name, flag in (("straight", False), ("plan", True)):
            object.__setattr__(p, "clean_band_from_plan", flag)
            band = tr._clean_band(other, full=True)
            out[name] = round(length(band), 3)
            if flag:
                out["plan_used"] = tr._nav_plan(other) is not None
    finally:
        object.__setattr__(p, "clean_band_from_plan", was)
    plan = other.plan
    out["received_len"] = round(length(plan.points), 3) if plan is not None and plan.points else None
    return out


def measure(path):
    lines, entries, _ = rp._read(path)
    head, *rest = entries
    now = [0.0]
    core = rp.start_core(head, lambda: now[0])
    produced = []
    core.record_to(produced.append)
    tr = core.traffic
    cleaners = list(head.get("cleaners") or ())
    rows, seen = [], 1
    for entry in rest:
        if "in" not in entry:
            continue
        now[0] = entry["t"]
        getattr(core, entry["in"])(*rp._arguments(entry))
        for raw in produced[seen:len(lines)]:
            e = json.loads(raw)
            if e.get("out") != "EventOut" or e.get("robot") not in cleaners:
                continue
            if e["code"] not in ("CLEAN_HOME", "CLEAN_STUCK"):
                continue
            job = tr._cleaners[e["robot"]]
            named = NAMED.search(e["detail"])
            row = {"t": e["t"], "code": e["code"], "detail": e["detail"],
                   "named": named[1] if named else job.escape_from, "transports": {}}
            for name, other in tr._robots.items():
                if name not in cleaners and other.placed:
                    row["transports"][name] = bands(tr, other)
            rows.append(row)
        seen = len(produced)
    same = len(produced) >= len(lines) and lines[1:] == produced[1:len(lines)]
    return {"record": str(path), "same_as_recorded": same, "extra_lines": len(produced) - len(lines),
            "events": rows if same else []}


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("records", nargs="+", type=Path)
    ap.add_argument("--json", type=Path)
    a = ap.parse_args()
    out = []
    for path in a.records:
        r = measure(path)
        out.append(r)
        print(f"== {path}: 재생 {'같음' if r['same_as_recorded'] else '다름(길이 안 냄)'}, "
              f"CLEAN_HOME {sum(e['code'] == 'CLEAN_HOME' for e in r['events'])} · "
              f"CLEAN_STUCK {sum(e['code'] == 'CLEAN_STUCK' for e in r['events'])}")
        for e in r["events"]:
            for n, b in e["transports"].items():
                mark = "*" if n == e["named"] else " "
                print(f"  {e['t']:9.1f} {e['code']:11s} {mark}{n}: 실제 경로 띠 {b.get('plan')} m "
                      f"(경로 씀 {b.get('plan_used')}) · 곧은 선 띠 {b.get('straight')} m · 받은 경로 {b.get('received_len')} m")
    if a.json:
        a.json.write_text(json.dumps(out, ensure_ascii=False, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
