#!/usr/bin/env python3
"""회차 표: table.py <회차 폴더>. 실시간 비는 goal을 보낸 때부터 끝나고 5 s 뒤까지(후진 거절처럼 0초에 끝난 판도 잴 수 있게)."""
import csv
import json
import sys
from pathlib import Path

print("| 장면 | 판 | 유효 | 실시간 비 | 접촉 | 최소 간격 cm | 멈춘 뒤 간격 cm | 간 거리 cm | 결과 | 기준 |\n|---|---|---|---|---|---|---|---|---|---|")
for d in sorted(Path(sys.argv[1]).glob("*_t*"), key=lambda p: (p.name.rsplit("_", 2)[0], p.name)):
    r = json.loads((d / "judge.json").read_text()) if (d / "judge.json").exists() else {}
    name = d.name.rsplit("_", 2)
    if "took_s" not in r:
        print(f"| {name[0]} | {name[1]}{name[2]} | 무효 | | | | | | {r.get('error', 'judge 없음')[:80]} | |")
        continue
    rows = list(csv.reader((d / "truth.csv").open()))[1:]
    end = float(rows[-1][0])
    win = [(float(a[0]), float(a[1])) for a in rows if float(a[0]) >= end - r["took_s"] - 5.0]
    rtf = (win[-1][0] - win[0][0]) / (win[-1][1] - win[0][1])
    valid = r["live_ok"] and r["placed"] and rtf >= 0.9
    cm = [f"{r[k] * 100:.1f}" if r[k] is not None else "-" for k in ("min_gap_m", "end_gap_m", "moved_m")]
    hit = "-" if r["min_gap_m"] is None else "0" if r["min_gap_m"] > 0 else "닿음"
    print(f"| {name[0]} | {name[1]}{name[2]} | {'유효' if valid else '무효'} | {rtf:.3f} | {hit} | {' | '.join(cm)} | "
          f"{'성공' if r['result'][0] else r['result'][1]} | {'지킴' if r['pass'] else '못 지킴'} |")
