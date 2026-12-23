#!/usr/bin/env python3
"""실물 4단계 관제 기록을 끔 · 켬으로 다시 넣어, 도킹 중인 로봇 때문에 선 사건을 센다(열린 고리: 처음 달라진 뒤는 참고만).

    python3 replay_dock.py fleet_1223_c2c.jsonl          # 도킹 스위치만
    python3 replay_dock.py fleet_1223_c2c.jsonl settle   # start_settle_s 5초도 켬(처음부터 달라져 출발 때만 본다)
"""
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(ROOT / "tools"), str(ROOT / "pc/fleet_core")]
import replay as rp  # noqa: E402

lines = [json.loads(x) for x in Path(sys.argv[1]).read_text(encoding="utf-8").splitlines()]
t0 = min(e["t"] for e in lines if e.get("t"))
for on in (False, True):
    head = json.loads(json.dumps(lines[0]))
    head["params"].update(clean_close_skip_dock=on, start_settle_s=5.0 if on and len(sys.argv) > 2 else 0.0)
    now, got = [0.0], []
    core = rp.start_core(head, lambda now=now: now[0])
    core.record_to(got.append)
    for e in lines[1:]:
        if "in" in e:
            now[0] = e["t"]
            getattr(core, e["in"])(*rp._arguments(e))
    ev = [json.loads(x) for x in got]
    ev = [(round(e["t"] - t0, 1), e["code"], e["detail"]) for e in ev if e.get("out") == "EventOut" and e.get("robot") == "pode2"
          and (e["code"] == "CLEAN_HOME" or "closes in" in e["detail"] or "docking" in e["detail"] or e["code"].startswith("START_"))]
    first = {}
    for e in map(json.loads, got):
        if e.get("out") in ("MoveCmd", "MoveOrderCmd"):
            first.setdefault(e["robot"], round(e["t"] - t0, 1))
    print("켬" if on else "끔", len(ev), "첫 이동 명령(s)", first)
    for e in ev:
        print("  ", *e)
