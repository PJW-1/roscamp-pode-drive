"""관제 기록을 재생하며 청소 로봇이 '남이 쥔 지점 · 옆에 선 로봇' 때문에 선 구간마다 막은 로봇의 상태를 그 순간에 본다.

    python3 parked_waits.py RECORD.jsonl [CLEANER]

구간: 청소 로봇의 CLEAN_LINE_WAIT 또는 CLEAN_LINE_DEFERRED(까닭에 로봇 이름이 있는 것)에서 시작해,
그 청소 로봇의 다음 CLEAN_SENT · CLEAN_LINE_SKIPPED · CLEAN_LINE_WAIT · CLEAN_LINE_DEFERRED · CLEAN_LAP_DONE에서 끝난다(미룸 뒤 다시 보기까지의 시간도 넣는다).
"""
from __future__ import annotations

import json
import math
import re
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "tools"))
import replay as R  # noqa: E402

WHO = re.compile(r"(?:is held by (?P<a>\S+?)(?:\s|$|\))|(?P<b>\S+) stands near|(?P<c>\S+)'s base passes near|(?P<d>\S+) waits for|meets (?P<e>\S+?)'s way)")
ENDS = {"CLEAN_SENT", "CLEAN_LINE_SKIPPED", "CLEAN_LINE_WAIT", "CLEAN_LINE_DEFERRED", "CLEAN_LAP_DONE"}


def main(path: str, cleaner: str = "pode2") -> None:
    _, entries, _ = R._read(path)
    head, *rest = entries
    now = [0.0]
    core = R.start_core(head, lambda: now[0])
    t = core.traffic
    spans: list[dict] = []

    def write(line: str) -> None:
        d = json.loads(line)
        if d.get("out") != "EventOut" or d.get("robot") != cleaner:
            return
        code = d["code"]
        if code in ENDS and spans and spans[-1]["end"] is None:
            spans[-1]["end"] = d["t"]
        if code not in ("CLEAN_LINE_WAIT", "CLEAN_LINE_DEFERRED"):
            return
        m = WHO.search(d["detail"])
        if not m:
            return
        who = next(g for g in m.groups() if g)
        o = t._robots.get(who)
        if o is None:
            return
        spot = getattr(o, "node", None)
        on_spot = (spot in t.site.parking and math.dist((o.x, o.y), t.site.node_pose(spot)) <= t.params.arrival_tolerance_m)
        busy = [k for k in ("route", "goal", "dispatch") if getattr(o, k, None) is not None]
        if getattr(o, "called", False):
            busy.append("called")
        spans.append({"start": d["t"], "end": None, "code": code, "detail": d["detail"], "who": who,
                      "phase": getattr(o.phase, "name", str(o.phase)), "node": spot, "on_spot": on_spot,
                      "busy": busy})

    core.record_to(write)
    last = 0.0
    for e in rest:
        if "in" in e:
            now[0] = last = e["t"]
            getattr(core, e["in"])(*R._arguments(e))
    total = {"all": 0.0, "parked": 0.0, "parked_on_spot_idle": 0.0}
    for s in spans:
        dur = (s["end"] or last) - s["start"]
        total["all"] += dur
        if s["phase"] == "PARKED":
            total["parked"] += dur
            if s["on_spot"] and not s["busy"]:
                total["parked_on_spot_idle"] += dur
        print(f"{time.strftime('%H:%M:%S', time.localtime(s['start']))} {dur:5.1f} s {s['code']:<19} {s['who']} {s['phase']} "
              f"node {s['node']} 칸 위 {s['on_spot']} 일 {s['busy'] or '없음'} | {s['detail'][:90]}")
    print(f"합계: 남 때문에 선 시간 {total['all']:.1f} s, 막은 로봇이 PARKED {total['parked']:.1f} s, "
          f"그중 주차 칸 위 · 일 없음 {total['parked_on_spot_idle']:.1f} s")


if __name__ == "__main__":
    main(*sys.argv[1:])
