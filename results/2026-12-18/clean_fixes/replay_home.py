"""판정 뒤에 더한 분석(README 4절): 집 만남(D)만 켠 다시 넣기에서 청소 로봇이 집으로 가는 경로 다리를 0.2 s마다
보냈다(ORDER_SENT) 거두기를 되풀이했다. replay_check.flaps()는 CLEAN_SENT만 보내기로 세어 이것을 세지 못한다.
여기서는 집 가는 경로 다리 보내기(ORDER_SENT)도 보내기로 세고, 켤 설정(넷을 함께 켬)도 다시 넣는다.

    python results/2026-12-18/clean_fixes/replay_home.py --out after
"""
from __future__ import annotations

import argparse
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path[:0] = [str(HERE), str(HERE.parent / "yield_stall"), str(ROOT / "tools"), str(ROOT / "pc/fleet_core")]

from replay_check import FLAP_S, RUNS, record  # noqa: E402
from replay_fixes import BASE, CELLS, _stop_s  # noqa: E402

ON = {"clean_home_meet": True, "clean_close_on_pose": True, "clean_close_margin_m": 0.03,
      "clean_conflict_skip_start": True, "clean_rejoin_check": True}
MORE = {"바탕": CELLS["바탕"], "집 만남 켬": CELLS["집 만남 켬"], "되풀이 켬": CELLS["되풀이 켬"],
        "켤 설정": {**BASE, **ON}}


def all_flaps(evs) -> list:
    """[(보낸 시각, 까닭)]: 세운 뒤 FLAP_S 안에 다시 보내고(CLEAN_SENT 또는 ORDER_SENT), 다시 FLAP_S 안에 세움."""
    seq = [(t, "stop", d) if c == "CLEAN_YIELD" and d.startswith("stops for") else (t, "send", d)
           for t, c, d in evs if (c == "CLEAN_YIELD" and d.startswith("stops for")) or c in ("CLEAN_SENT", "ORDER_SENT")]
    return [(b[0], a[2]) for a, b, c in zip(seq, seq[1:], seq[2:], strict=False)
            if (a[1], b[1], c[1]) == ("stop", "send", "stop") and b[0] - a[0] <= FLAP_S + 1e-9
            and c[0] - b[0] <= FLAP_S + 1e-9]


def play(name: str, cell: str) -> dict:
    import replay as rp

    lines, (head, *rest), _ = rp._read(record(name))
    head = dict(head, params={**head["params"], **MORE[cell]})
    now = [0.0]
    core = rp.start_core(head, lambda: now[0])
    produced = []
    core.record_to(produced.append)
    cleaners = tuple(head.get("cleaners", ()))
    last, held, tail = 0.0, 0.0, []
    for entry in rest:
        if "in" in entry:
            if any(getattr(core.traffic._cleaners.get(c), "home_met", "") for c in cleaners):
                held += entry["t"] - last
            now[0] = last = entry["t"]
            getattr(core, entry["in"])(*rp._arguments(entry))
    for c in cleaners:
        job = core.traffic._cleaners[c]
        tail.append([c, job.stage, job.homing, job.home_met, None if job.leg is None else job.leg.kind])
    evs = [(e["t"], e["code"], e["detail"]) for e in map(json.loads, produced)
           if e.get("out") == "EventOut" and e.get("robot") in cleaners]
    mine = [(t, None, c, d) for t, c, d in evs]
    home = [(round(t, 2), d) for t, c, d in evs if c == "CLEAN_YIELD" and " on the way home: " in d and d.startswith("stops for")]
    return {"run": name, "cell": cell, "flaps_all": [round(a, 2) for a, _ in all_flaps(evs)],
            "stops": sum(c == "CLEAN_YIELD" and d.startswith("stops for") for _, c, d in evs),
            "stop_s": round(_stop_s(mine, last), 1), "home_stops": home,
            "goes_on": sum(c == "CLEAN_YIELD" and d.startswith("goes on home") for _, c, d in evs),
            "order_sent": sum(c == "ORDER_SENT" for _, c, _ in evs), "home_held_s": round(held, 1),
            "end": tail, "after": [(round(t, 2), c, d[:90]) for t, c, d in evs if c != "ZONE_GRANTED"][-6:]}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="dev")
    ap.add_argument("--jobs", type=int, default=4)
    args = ap.parse_args()
    todo = [(run, c) for run in RUNS for c in MORE]
    with ProcessPoolExecutor(args.jobs) as pool:
        rows = list(pool.map(play, *zip(*todo, strict=True)))
    (HERE / f"home_{args.out}.jsonl").write_text(
        "".join(json.dumps(r, ensure_ascii=False) + "\n" for r in rows), encoding="utf-8")
    out = ["| 판 | 칸 | 되풀이(경로 다리 보내기 포함) | 세운 수 | 세워 둔 시간(s, CLEAN_SENT까지) | 집 가다 섬 "
           "| 집 가다 만남이 이어진 시간(s) | 오래 서서 다시 감 | ORDER_SENT |", "|---|---|---|---|---|---|---|---|---|"]
    for r in rows:
        out.append(f"| {r['run']} | {r['cell']} | {len(r['flaps_all'])} | {r['stops']} | {r['stop_s']} | "
                   f"{len(r['home_stops'])} | {r['home_held_s']} | {r['goes_on']} | {r['order_sent']} |")
    for r in rows:
        if r["flaps_all"]:
            out.append(f"- {r['run']} {r['cell']} 되풀이 보낸 시각: {r['flaps_all']}")
        if r["home_stops"] and r["cell"] == "켤 설정":
            out.append(f"- {r['run']} {r['cell']} 집 가다 섬: " + ", ".join(f"{a} s {d}" for a, d in r["home_stops"]))
            out.append(f"  끝 상태 {r['end']}, 마지막 사건 {r['after']}")
    text = "\n".join(out)
    (HERE / f"home_{args.out}.md").write_text(text + "\n", encoding="utf-8", newline="\n")
    print(text)


if __name__ == "__main__":
    main()
