"""실물 관제 기록을 스위치를 바꿔 다시 돌려, 처음 달라진 판단과 그 뒤 청소 로봇 사건을 찍는다.

    python3 replay_switch.py <기록 jsonl> [KEY=VALUE ...]

기록의 로봇 입력은 그대로 넣으므로, 처음 달라진 판단 하나만 믿을 수 있다(그 뒤 입력은 원래 판단을 따른 로봇의 것).
"""
from __future__ import annotations

import json
import sys
import time
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tools"))
import replay as R  # noqa: E402


def main(path: str, sets: list[str]) -> int:
    lines, entries, _ = R._read(path)
    head, *rest = entries
    more = {k: yaml.safe_load(v) for k, v in (s.split("=", 1) for s in sets)}
    head = {**head, "params": {**head["params"], **more}}
    now = [0.0]
    core = R.start_core(head, lambda: now[0])
    produced: list[str] = []
    core.record_to(produced.append)
    for entry in rest:
        if "in" in entry:
            now[0] = entry["t"]
            getattr(core, entry["in"])(*R._arguments(entry))
    print(f"바꾼 값 {more or '없음'}")
    for number, (old, new) in enumerate(zip(lines[1:], produced[1:], strict=False), start=2):
        if old != new:
            break
    else:
        print("기록과 같다" if len(lines) == len(produced) else f"앞 {min(len(lines), len(produced))}줄 같다")
        return 0
    when = json.loads(new).get("t") or json.loads(old).get("t")
    stamp = time.strftime("%H:%M:%S", time.localtime(when)) if when else "?"
    print(f"{number}번째 줄에서 처음 달라짐({stamp})\n  기록: {old[:220]}\n  새로: {new[:220]}")
    shown = 0
    for line in produced[number - 1:]:
        d = json.loads(line)
        if d.get("out") == "EventOut" and d.get("robot") == "pode2" and d.get("t", 0) <= (when or 0) + 30:
            print(f"  {time.strftime('%H:%M:%S', time.localtime(d['t']))} {d['code']} {str(d.get('detail'))[:150]}")
            shown += 1
            if shown >= 8:
                break
    return 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1], sys.argv[2:]))
