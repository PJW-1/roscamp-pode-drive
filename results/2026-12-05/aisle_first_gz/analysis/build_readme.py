#!/usr/bin/env python3
"""README_template.md 의 {{CELLS}} {{LEGS}} {{BLOCKED}} {{MODES}} 를 analyze.py 출력으로 채워 README_draft.md 를 만든다."""
import csv
import os

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "out")
CELL_NO = {("aisle_off", "FollowPathGoal", "f_cart"): 1, ("aisle_off", "FollowPathGoal", "h_block"): 2,
           ("aisle_off", "FollowPathMPPI_L1", "f_cart"): 3, ("aisle_off", "FollowPathMPPI_L1", "h_block"): 4,
           ("aisle_on", "FollowPathGoal", "f_cart"): 5, ("aisle_on", "FollowPathGoal", "h_block"): 6,
           ("aisle_on", "FollowPathMPPI_L1", "f_cart"): 7, ("aisle_on", "FollowPathMPPI_L1", "h_block"): 8}


def read(name):
    with open(os.path.join(OUT, name), encoding="utf-8") as fh:
        return fh.read().rstrip("\n")


rows = list(csv.DictReader(open(os.path.join(OUT, "legs_judged.csv"), encoding="utf-8")))
blk = ["| 칸 | 판 | 10 s 멈춤 사건 수 | 사건 (구간 시작부터 sim 초 @ 실제 위치, 창 시작 모드 -> 창 끝 모드) | DETOUR 전환 | 상태 | 시간 s |",
       "|---|---|---|---|---|---|---|"]
for r in sorted(rows, key=lambda r: (CELL_NO[(r["set"], r["controller"], r["scenario"])], int(r["repeat"]))):
    if int(r["blocked"]) == 0:
        continue
    no = CELL_NO[(r["set"], r["controller"], r["scenario"])]
    where = r["blocked_where"].replace(" | ", "; ")
    if r["set"] == "aisle_off":  # 끈 묶음에는 aisle_first 노드가 없어 모드가 없다
        where = where.replace(" mode=aisle->aisle", "")
    blk.append(f"| {no} | {r['repeat']} | {r['blocked']} | {where} | "
               f"{r['detour_on'] if r['set'] == 'aisle_on' else '- (노드 없음)'} | {r['status']} | "
               f"{float(r['time_s']):.2f} |")
modes = read("modes.txt").split("\n")
on = []
keep = False
for line in modes:
    if line.startswith("== "):
        keep = line.startswith("== aisle_on")
    if keep:
        on.append(line)

tpl = open(os.path.join(HERE, "README_template.md"), encoding="utf-8").read()
tpl = (tpl.replace("{{CELLS}}", read("cells.md")).replace("{{LEGS}}", read("legs.md"))
       .replace("{{BLOCKED}}", "\n".join(blk)).replace("{{MODES}}", "\n".join(on)))
with open(os.path.join(HERE, "README_draft.md"), "w", encoding="utf-8") as fh:
    fh.write(tpl)
print("README_draft.md written,", len(tpl), "chars,", len(blk) - 2, "blocked rows,", len(on), "mode lines")
