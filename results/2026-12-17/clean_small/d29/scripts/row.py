#!/usr/bin/env python3
"""판 폴더 하나를 한 줄로: 첫 낱말은 ok · contact · 무효 까닭(invalid_rtf · invalid_end · invalid_amcl · invalid_truth · tool_error)."""
import json
import math
import sys
from pathlib import Path

ALPHA = 0.05


def kind_of(j: dict, amcl: dict) -> str:
    f = j.get("facts")
    if not f:
        return "tool_error"
    if f["rtf"] is None or f["rtf"] < 0.9:
        return "invalid_rtf"
    if f["memstop"] or f["end_why"] not in ("laps_end", "limit"):
        return "invalid_end"
    read = amcl.get("read") or {}
    if any(not isinstance(read.get(f"alpha{i}"), (int, float)) or not math.isclose(read[f"alpha{i}"], ALPHA, abs_tol=1e-9)
           for i in (1, 2, 3, 4)) or amcl.get("match") is not True:
        return "invalid_amcl"
    contact = (j.get("items") or {}).get("a_contact_0")
    return "invalid_truth" if contact is None else "ok" if contact else "contact"


def read(p: Path) -> dict:
    try:
        return json.loads(p.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {}


if __name__ == "__main__":
    d = Path(sys.argv[1])
    j, amcl = read(d / "judge.json"), read(d / "amcl_params.json")
    f = j.get("facts") or {}
    print(kind_of(j, amcl), json.dumps({"verdict": j.get("verdict"), "why": j.get("why"), "items": j.get("items"), **{
        k: f.get(k) for k in ("rtf", "lap_time", "covered", "solid_min_gap", "solid_min_at", "edge_solid_min_gap",
                              "edge_min_at", "clean_stuck", "edge_done", "lines_done")}}, ensure_ascii=False))
