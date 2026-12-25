#!/usr/bin/env python3
"""녹화를 판마다 자른다. clips.py <판 묶음 폴더>   film.mp4, film.mp4.csv, legs/*.json → film_<번호>.mp4 (출발 1초 전 ~ 도착 1초 뒤, 화면의 시간은 출발부터 센 시뮬 시간)"""
import json
import sys
from pathlib import Path

import cv2

d = Path(sys.argv[1])
legs = sorted((json.loads(f.read_text(encoding="utf-8")) for f in d.glob("legs/*.json")), key=lambda r: r["t_start"])
stamps = [float(v) for v in (d / "film.mp4.csv").read_text().split()]
film, out, k = cv2.VideoCapture(str(d / "film.mp4")), None, 0
size = int(film.get(3)), int(film.get(4))
for t in stamps:
    ok, img = film.read()
    if not ok or k == len(legs):
        break
    t0, t1 = legs[k]["t_start"], legs[k]["t_end"]
    if t < t0 - 1.0:
        continue
    if out is None:
        out = cv2.VideoWriter(str(d / f"film_{legs[k]['repeat'] + 1}.mp4"), cv2.VideoWriter_fourcc(*"mp4v"), 10, size)
    cv2.putText(img, f"{min(max(t - t0, 0.0), t1 - t0):5.1f} s", (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 0), 2)
    out.write(img)
    if t >= t1 + 1.0:
        out.release()
        out, k = None, k + 1
if out is not None:
    out.release()
    k += 1
print(f"{k} clips of {len(legs)} legs")
