#!/usr/bin/env python3
"""두 h1_runs.py 출력을 판마다 견준다. python3 h1_compare.py <main.jsonl> <branch.jsonl>"""
import json
import sys


def load(path):
    with open(path, encoding="utf-8") as f:
        return {(r["cond"], r["seed"]): r["run"] for r in map(json.loads, f)}


a, b = load(sys.argv[1]), load(sys.argv[2])
assert a.keys() == b.keys(), "different run sets"
differ = sorted(k for k in a if a[k] != b[k])
for cond in sorted({c for c, _ in a}):
    keys = [k for k in a if k[0] == cond]
    print(f"{cond}: compared {len(keys)}, differ {sum(k in differ for k in keys)}")
print(f"total compared {len(a)}, differ {len(differ)}", differ[:10])
sys.exit(1 if differ else 0)
