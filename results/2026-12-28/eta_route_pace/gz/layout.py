#!/usr/bin/env python3
"""주문 판 상자 자리. layout.py <판 번호 1 ~ 3>  그 판의 상자 yaml을 찍는다(끔 · 켬이 같은 자리)"""
import sys
from pathlib import Path

import yaml

DATA = yaml.safe_load((Path(__file__).resolve().parent / "obstacles.yaml").read_text(encoding="utf-8"))


def pick(run):
    moved = DATA["shift_m"][int(run)]
    boxes = {n: [round(c + d, 3) for c, d in zip(at, moved[n], strict=True)] for n, at in DATA["boxes"].items()}
    return {"size_m": DATA["size_m"], "boxes": boxes}


if __name__ == "__main__":
    print(yaml.safe_dump(pick(sys.argv[1]), default_flow_style=None, sort_keys=False), end="")
