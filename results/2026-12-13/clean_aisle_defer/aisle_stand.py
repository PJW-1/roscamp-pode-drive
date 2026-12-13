#!/usr/bin/env python3
"""기록(fleet_record.jsonl)을 그 판의 코드로 재생해, 청소 로봇이 집 가는 다리를 거절당한 채 서 있던
가장 긴 시간을 잰다. 이벤트 이름에 기대지 않고 _clean_admit 거절을 직접 본다.

    python3 aisle_stand.py <run_dir> --tree <소스 루트> [--cleaner pode3]
        [--box x0 y0 x1 y1] [--json out.json]
종료 코드: 재생이 같으면 0, 다르면 2(측정 무효), 사용법·입출력 오류 1.
"""
from __future__ import annotations

import argparse
import bisect
import importlib.util
import json
import re
import sys
from pathlib import Path

DEFAULT_BOX = (0.30, 0.05, 1.95, 0.33)
MOTION_OUTS = ("MoveCmd", "RetreatCmd")  # 청소 로봇이 움직이게 하는 명령


def in_box(x, y, box) -> bool:
    return box[0] <= x <= box[2] and box[1] <= y <= box[3]


def group_episodes(admits, cmd_times, box, record_end=None) -> list[dict]:
    """집 가는 다리의 admit 기록으로 '서 있던 구간'을 묶는다.

    admits: (t, kind, target, why, x, y) 시간순, 집 다리만. why가 ""면 통과.
    cmd_times: 청소 로봇에게 간 움직임 명령 시각. 같은 시각의 admit 뒤에 온 것으로 본다
    (명령은 admit이 통과 · 거절을 낸 같은 호출 안에서 나간다).
    record_end: 기록 마지막 시각.

    구간은 거절된 집 다리에서 시작해, 집 다리가 통과하거나 청소 로봇에게 움직임 명령이 갈 때 끝난다.
    거절 사이 틈은 구간을 끊지 않는다: 청소 로봇은 goal이 없을 때만 다리를 고르므로, 명령 없이는
    거절 사이에도 그 자리에 서 있다. 기록 끝까지 안 끝나면 record_end에서 닫고 open으로 둔다.
    """
    cmds = sorted(cmd_times)
    episodes: list[dict] = []
    cur = None

    def command_in(lo, hi):
        """lo 이상 hi 미만인 첫 명령 시각, 없으면 None."""
        i = bisect.bisect_left(cmds, lo)
        return cmds[i] if i < len(cmds) and cmds[i] < hi else None

    def close(end_t, why_end, open_=False):
        nonlocal cur
        cur["end"], cur["ended_by"], cur["open"] = end_t, why_end, open_
        cur["duration"] = round(end_t - cur["start"], 3)
        episodes.append(cur)
        cur = None

    for t, kind, target, why, x, y in admits:
        if cur is not None:
            c = command_in(cur["last"], t)
            if c is not None:
                close(c, "command")
            elif not why:
                close(t, "admitted")
                continue
        if not why:
            continue
        if cur is None:
            cur = {"start": t, "last": t, "x": x, "y": y, "in_region": in_box(x, y, box),
                   "reasons": [{"why": why, "first": t, "last": t}]}
            continue
        cur["last"] = t
        r = cur["reasons"][-1]
        if r["why"] == why:
            r["last"] = t
        else:
            cur["reasons"].append({"why": why, "first": t, "last": t})
    if cur is not None:
        c = command_in(cur["last"], float("inf"))
        if c is not None:
            close(c, "command")
        else:
            end = record_end if record_end is not None and record_end > cur["last"] else cur["last"]
            close(end, "end_of_record", open_=True)
    for e in episodes:
        del e["last"]
    return episodes


def parse_events(entries, cleaner) -> dict:
    """기록의 out 줄에서 이벤트와 주문 끝을 뽑는다."""
    ev = [e for e in entries if e.get("out") == "EventOut"]
    mine = [e for e in ev if e.get("robot") == cleaner]
    stuck = [{"t": e["t"], "detail": e.get("detail", "")} for e in mine if e["code"] == "CLEAN_STUCK"]
    deferred = [e for e in mine if e["code"] == "CLEAN_LINE_DEFERRED"]
    starts = [e["t"] for e in mine if e["code"] == "CLEAN_LAP_START"]
    done = next((e for e in mine if e["code"] == "CLEAN_LAP_DONE"), None)
    lap = None
    if done:
        d = done.get("detail", "")
        m = re.search(r"lap (\d+) in ([\d.]+) s", d)
        n = re.search(r"(\d+)/(\d+) lines", d)
        s = re.search(r"skipped \[(.*?)\]", d)
        lap = {"t": done["t"], "detail": d,
               "lap": int(m.group(1)) if m else None, "lap_s": float(m.group(2)) if m else None,
               "lines_done": int(n.group(1)) if n else None,
               "lines_total": int(n.group(2)) if n else None,
               "skipped": [v.strip() for v in s.group(1).split(",") if v.strip()] if s else None}
    shipped = [e["t"] for e in entries if e.get("out") == "ReportOrderCmd"
               and e.get("status") == "SHIPPED"]
    return {"clean_stuck": stuck, "first_lap_done": lap,
            "first_lap_start_t": starts[0] if starts else None,
            "line_skipped_count": sum(e["code"] == "CLEAN_LINE_SKIPPED" for e in mine),
            "line_deferred_count": len(deferred),
            "line_deferred_aisle_count": sum("(aisle)" in e.get("detail", "") for e in deferred),
            "shipped_count": len(shipped), "last_shipped_t": max(shipped) if shipped else None}


def measure(run_dir, tree, cleaner="pode3", box=DEFAULT_BOX) -> dict:
    tree = Path(tree)
    # 앞서 다른 트리에서 읽은 fleet_core가 남아 있으면 그 코드로 재생하게 되므로 비운다
    for name in [n for n in sys.modules if n in ("fleet_core", "replay") or n.startswith("fleet_core.")]:
        del sys.modules[name]
    sys.path.insert(0, str(tree / "pc" / "fleet_core"))
    spec = importlib.util.spec_from_file_location("replay", tree / "tools" / "replay.py")
    rp = importlib.util.module_from_spec(spec)
    sys.modules["replay"] = rp  # dataclass가 모듈을 찾는다
    spec.loader.exec_module(rp)
    from fleet_core.traffic.zone import cleaning as cl

    home_kinds = {cl.BACK, cl.BAY_IN, cl.BACK_NAV}
    rec = Path(run_dir) / "fleet_record.jsonl"
    lines, entries, _cut = rp._read(rec)
    head, *rest = entries
    now = [0.0]
    admits = []
    original = cl.Cleaning._clean_admit

    def admit(self, m, leg, leaving=""):
        out = original(self, m, leg, leaving)
        if m.name == cleaner and leg.kind in home_kinds:
            admits.append((now[0], leg.kind, leg.target, out[1] or "", m.x, m.y))
        return out

    cl.Cleaning._clean_admit = admit
    try:
        core = rp.start_core(head, lambda: now[0])
        produced: list[str] = []
        core.record_to(produced.append)
        for e in rest:
            if "in" in e:
                now[0] = e["t"]
                getattr(core, e["in"])(*rp._arguments(e))
    finally:
        cl.Cleaning._clean_admit = original

    first_diff = next((i for i, (a, b) in enumerate(zip(lines[1:], produced[1:]), start=2)
                       if a != b), None)
    if first_diff is None and len(lines) != len(produced):
        first_diff = min(len(lines), len(produced)) + 1
    same = first_diff is None
    cmd_times = []
    for line in produced[1:]:
        o = json.loads(line)
        if o.get("out") in MOTION_OUTS and o.get("robot") == cleaner:
            cmd_times.append(o["t"])
    record_end = max((e["t"] for e in rest if "t" in e), default=None)
    eps = group_episodes(admits, cmd_times, box, record_end)
    result = {"run_dir": str(run_dir), "tree": str(tree), "cleaner": cleaner, "box": list(box),
              "replay_same": same, "record_lines": len(lines), "produced_lines": len(produced),
              "first_diff_line": first_diff, "record_end_t": record_end,
              "episodes": eps,
              "max_stand_in_region_s": max((e["duration"] for e in eps if e["in_region"]), default=0.0),
              "max_stand_any_s": max((e["duration"] for e in eps), default=0.0),
              # 짧은 명령으로 끊긴 구간이 되풀이되는지 보려고 합도 남긴다(기록용)
              "sum_stand_in_region_s": round(sum(e["duration"] for e in eps if e["in_region"]), 3)}
    result.update(parse_events(entries[1:], cleaner))
    return result


def summary(r) -> str:
    out = [f"replay_same={r['replay_same']} record_lines={r['record_lines']} "
           f"produced_lines={r['produced_lines']} first_diff_line={r['first_diff_line']}"]
    if not r["replay_same"]:
        out.append("MEASUREMENT INVALID: the replay differs from the record")
    for e in r["episodes"]:
        rs = e["reasons"]
        out.append(f"  stand {e['start']:.2f} -> {e['end']:.2f} = {e['duration']:.2f} s "
                   f"in_region={e['in_region']} open={e['open']} ended_by={e['ended_by']} "
                   f"at ({e['x']:.3f}, {e['y']:.3f}) reasons: {rs[0]['why']!r} .. {rs[-1]['why']!r}")
    lap = r["first_lap_done"]
    out.append(f"max_stand_in_region_s={r['max_stand_in_region_s']:.2f} "
               f"sum_stand_in_region_s={r['sum_stand_in_region_s']:.2f} "
               f"max_stand_any_s={r['max_stand_any_s']:.2f} CLEAN_STUCK={len(r['clean_stuck'])}")
    out.append(f"first lap done t={lap['t'] if lap else None} "
               f"skipped={r['line_skipped_count']} deferred={r['line_deferred_count']} "
               f"(aisle {r['line_deferred_aisle_count']}) shipped={r['shipped_count']} "
               f"last_shipped_t={r['last_shipped_t']}")
    return "\n".join(out)


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__.split("\n", 1)[0])
    p.add_argument("run_dir")
    p.add_argument("--tree", required=True)
    p.add_argument("--cleaner", default="pode3")
    p.add_argument("--box", nargs=4, type=float, default=list(DEFAULT_BOX),
                   metavar=("X0", "Y0", "X1", "Y1"))
    p.add_argument("--json")
    a = p.parse_args(argv)
    try:
        r = measure(a.run_dir, a.tree, a.cleaner, tuple(a.box))
        if a.json:
            Path(a.json).write_text(json.dumps(r, indent=1), encoding="utf-8")
    except (OSError, ValueError, ImportError, KeyError) as error:
        print(f"error: {error}", file=sys.stderr)
        return 1
    print(summary(r))
    return 0 if r["replay_same"] else 2


if __name__ == "__main__":
    sys.exit(main())
