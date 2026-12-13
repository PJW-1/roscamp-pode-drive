#!/usr/bin/env python3
"""기록(fleet_record.jsonl)을 그 판의 코드로 재생해, 청소 로봇이 집 가는 다리를 거절당한 채 서 있던
가장 긴 시간을 잰다. 이벤트 이름에 기대지 않고 _clean_admit 거절과 청소 로봇이 보고한 위치를 직접 본다.

    python3 aisle_stand.py <run_dir> --tree <소스 루트> [--cleaner pode3]
        [--box x0 y0 x1 y1] [--json out.json]
선 구간: 집 다리(BACK · BAY_IN · BACK_NAV)가 거절된 때 시작해, 집 다리가 통과하거나, 청소 로봇에게 움직임
명령(MoveCmd · RetreatCmd)이 간 뒤 그 명령 때 자리에서 MOVE_M(0.05 m)보다 멀리 움직였다고 보고한 때 끝난다.
명령 없이 밀린 것(앞 다리 관성 · 위치 잡음)과 움직이지 못한 명령(거절 · 실패)은 끝으로 치지 않는다.
기록 끝까지 안 끝나면 기록 끝 시각에서 닫는다(open). 시작 자리가 --box 안이면 in_region.
재생이 같음: 잘린 줄이 없고, 첫 줄(파라미터 헤더)부터 모든 줄과 줄 수가 같다. 아니면 측정 무효.
기록이 판 끝까지 있음(record_complete): 기록 끝 시각이 summary.json의 시나리오 끝(duration_s) - 1 s 이상이다. 아니면 측정 무효
(줄 경계에서 잘린 기록은 재생 비교로 알 수 없다).
종료 코드: 재생이 같고 기록이 판 끝까지 있으면 0, 아니면 2(측정 무효), 사용법·입출력 오류 1.
"""
from __future__ import annotations

import argparse
import importlib.util
import json
import math
import re
import sys
from pathlib import Path

DEFAULT_BOX = (0.30, 0.05, 1.95, 0.33)
MOVE_M = 0.05  # 명령 때 자리에서 이보다 멀리 가면 움직인 것
MOTION_OUTS = ("MoveCmd", "RetreatCmd")  # 청소 로봇을 움직이게 하는 명령
RECORD_SLACK_S = 1.0  # 기록 끝이 시나리오 끝보다 이만큼까지 앞서도 판 끝까지 있는 것으로 본다


def scenario_end(run_dir: Path):
    """scenario_monitor가 시나리오 끝에 쓴 summary.json의 duration_s(기록과 같은 시간축). 없거나 수가 아니면 None."""
    try:
        v = json.loads((Path(run_dir) / "summary.json").read_text(encoding="utf-8")).get("duration_s")
    except (OSError, ValueError, AttributeError):
        return None
    if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
        return None
    return float(v)


def in_box(x, y, box) -> bool:
    return box[0] <= x <= box[2] and box[1] <= y <= box[3]


def group_episodes(events, box, record_end=None, move_m=MOVE_M) -> list[dict]:
    """재생 차례대로 쌓은 사건으로 '서 있던 구간'을 묶는다.

    events: 재생 차례의 ("admit", t, kind, target, why, x, y)(집 다리만, why ""면 통과),
            ("pose", t, x, y)(청소 로봇이 보고한 위치), ("cmd", t)(청소 로봇에게 간 움직임 명령).
    구간은 거절된 집 다리에서 시작해, 집 다리가 통과하거나, 구간 안에서 명령이 간 뒤 그 명령 때 위치에서
    move_m보다 멀리 간 위치 보고에서 끝난다. 거절 사이 틈은 구간을 끊지 않는다.
    기록 끝까지 안 끝나면 record_end(없으면 마지막 거절)에서 open으로 닫는다.
    """
    episodes: list[dict] = []
    cur = None
    here = None  # 마지막으로 보고한 위치

    def close(end_t, why_end, open_=False):
        nonlocal cur
        cur["end"], cur["ended_by"], cur["open"] = end_t, why_end, open_
        cur["duration"] = end_t - cur["start"]
        for k in ("anchor", "last"):
            cur.pop(k, None)
        episodes.append(cur)
        cur = None

    for ev in events:
        if ev[0] == "pose":
            _, t, x, y = ev
            here = (x, y)
            if cur is not None and cur["anchor"] is not None and math.dist(here, cur["anchor"]) > move_m:
                close(t, "moved")
            continue
        if ev[0] == "cmd":
            if cur is not None:
                cur["commands"] += 1
                cur["anchor"] = here if here is not None else (cur["x"], cur["y"])
            continue
        _, t, kind, target, why, x, y = ev
        if not why:
            if cur is not None:
                close(t, "admitted")
            continue
        if cur is None:
            cur = {"start": t, "last": t, "x": x, "y": y, "in_region": in_box(x, y, box), "anchor": None,
                   "commands": 0, "reasons": [{"why": why, "first": t, "last": t}]}
            continue
        cur["last"] = t
        r = cur["reasons"][-1]
        if r["why"] == why:
            r["last"] = t
        else:
            cur["reasons"].append({"why": why, "first": t, "last": t})
    if cur is not None:
        end = record_end if record_end is not None and record_end > cur["last"] else cur["last"]
        close(end, "end_of_record", open_=True)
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
    lines, entries, cut = rp._read(rec)
    head, *rest = entries
    now = [0.0]
    events = []  # 재생 차례 그대로
    original = cl.Cleaning._clean_admit

    def admit(self, m, leg, leaving=""):
        out = original(self, m, leg, leaving)
        if m.name == cleaner and leg.kind in home_kinds:
            events.append(("admit", now[0], leg.kind, leg.target, out[1] or "", m.x, m.y))
        return out

    cl.Cleaning._clean_admit = admit
    try:
        core = rp.start_core(head, lambda: now[0])
        produced: list[str] = []

        def keep(line: str) -> None:
            produced.append(line)
            if '"out"' in line:
                o = json.loads(line)
                if o.get("out") in MOTION_OUTS and o.get("robot") == cleaner:
                    events.append(("cmd", now[0]))

        core.record_to(keep)
        for e in rest:
            if "in" in e:
                now[0] = e["t"]
                args = rp._arguments(e)
                if e["in"] == "on_robot_state" and args and args[0] == cleaner:
                    events.append(("pose", e["t"], float(args[1]), float(args[2])))
                getattr(core, e["in"])(*args)
    finally:
        cl.Cleaning._clean_admit = original

    first_diff = next((i for i, (a, b) in enumerate(zip(lines, produced), start=1) if a != b), None)
    if first_diff is None and len(lines) != len(produced):
        first_diff = min(len(lines), len(produced)) + 1
    same = first_diff is None and not cut
    record_end = max((e["t"] for e in rest if "t" in e), default=None)
    end = scenario_end(run_dir)
    # 줄 경계에서 잘린 기록은 재생이 같아도 모른다: scenario_monitor가 따로 쓴 시나리오 끝(summary.json)까지 기록이 있어야 한다
    complete = record_end is not None and end is not None and record_end >= end - RECORD_SLACK_S
    eps = group_episodes(events, box, record_end)
    result = {"run_dir": str(run_dir), "tree": str(tree), "cleaner": cleaner, "box": list(box),
              "replay_same": same, "record_lines": len(lines), "produced_lines": len(produced),
              "first_diff_line": first_diff, "record_cut": bool(cut), "record_end_t": record_end,
              "scenario_end_t": end, "record_complete": complete,
              "episodes": eps,
              "max_stand_in_region_s": max((e["duration"] for e in eps if e["in_region"]), default=0.0),
              "max_stand_any_s": max((e["duration"] for e in eps), default=0.0),
              # 짧은 명령으로 끊긴 구간이 되풀이되는지 보려고 합도 남긴다(기록용)
              "sum_stand_in_region_s": sum(e["duration"] for e in eps if e["in_region"])}
    result.update(parse_events(entries[1:], cleaner))
    return result


def summary(r) -> str:
    out = [f"replay_same={r['replay_same']} record_lines={r['record_lines']} "
           f"produced_lines={r['produced_lines']} first_diff_line={r['first_diff_line']} "
           f"record_cut={r['record_cut']} record_end_t={r['record_end_t']} scenario_end_t={r['scenario_end_t']} "
           f"record_complete={r['record_complete']}"]
    if not r["replay_same"]:
        out.append("MEASUREMENT INVALID: the replay differs from the record")
    if not r["record_complete"]:
        out.append("MEASUREMENT INVALID: the record stops before the scenario end (or no summary.json)")
    for e in r["episodes"]:
        rs = e["reasons"]
        out.append(f"  stand {e['start']:.2f} -> {e['end']:.2f} = {e['duration']:.3f} s "
                   f"in_region={e['in_region']} open={e['open']} ended_by={e['ended_by']} "
                   f"at ({e['x']:.3f}, {e['y']:.3f}) reasons: {rs[0]['why']!r} .. {rs[-1]['why']!r}")
    lap = r["first_lap_done"]
    out.append(f"max_stand_in_region_s={r['max_stand_in_region_s']:.3f} "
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
    return 0 if r["replay_same"] and r["record_complete"] else 2


if __name__ == "__main__":
    sys.exit(main())
