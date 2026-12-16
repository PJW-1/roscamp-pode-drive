#!/usr/bin/env python3
"""관제 기록을 정한 시각에서 자른다(접촉 · 정지 뒤 조각을 빼려고). 입력 줄의 시각이 자를 때를 넘는 첫 줄부터 버린다.

    python3 cut_record.py <기록.jsonl> <자를 시각, epoch s> <나갈 파일.jsonl.gz>
"""
import gzip
import json
import sys


def cut(lines, at: float):
    out = []
    for n, line in enumerate(lines):
        e = json.loads(line)
        if n and "in" in e and e["t"] > at:
            break
        out.append(line)
    return out


if __name__ == "__main__":
    src, at, dst = sys.argv[1], float(sys.argv[2]), sys.argv[3]
    with open(src, encoding="utf-8") as f:
        lines = [x for x in f.read().splitlines() if x]
    kept = cut(lines, at)
    with open(dst, "wb") as raw, gzip.GzipFile(fileobj=raw, mode="wb", mtime=0) as g:
        g.write(("\n".join(kept) + "\n").encode("utf-8"))
    print(f"{src}: {len(lines)} -> {len(kept)} lines, cut at {at}")
