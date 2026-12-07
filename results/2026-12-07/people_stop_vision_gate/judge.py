"""비전 종류 게이트 Gazebo 판 판정(기준 criteria.md). 칸 off · person · box의 판 기록을 읽어 V0 ~ V5를 센다.
사용: python3 judge.py --config vision_gate_bench.yaml --root <원자료 폴더(off/ person/ box/ 아래 legs/)> [--cap 10]"""
import argparse
import dataclasses
import glob
import json
import math
import os
import statistics
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "..", "tools", "nav_bench"))
sys.path.insert(0, os.path.join(HERE, "..", "..", "2026-12-06", "people_stop_v3_gz"))
import people_report as pr  # noqa: E402
from cap_check import STILL_M, stop_index  # noqa: E402

NEED = 4  # 칸마다 장면마다 유효 판(5판 중)
CAP_LOW, CAP_HIGH = 1.0, 1.5  # 끔 · 사람 칸: 상한 - 1.0 <= 끝 - 기다림 시작 <= 상한 + 1.5
BOX_MAX_S = 1.0  # 상자 칸: 끝 - 기다림 시작
GAIN_S = 5.0  # 상자 칸 중앙값이 끔 칸 상자 중앙값보다 이만큼 넘게 짧아야 한다
BLOCK_REASONS = ("object_in_band", "robot_in_band")


def alias(rec, cfg):
    """people_report는 p_ 이름만 사람으로 센다: b_ 상자도 같은 잣대로 재게 이름을 바꾼 사본"""
    names = rec.get("movers_names", [])
    new = ["p_as_" + n if n.startswith("b_") else n for n in names]
    movers = dict(cfg["movers"])
    for n in names:
        if n.startswith("b_"):
            # people_report는 size[0]을 반지름으로 읽는다: 상자는 외접 원기둥(반지름 = 반대각선)으로 잰다(안전 쪽)
            m = movers[n]
            r = math.hypot(m.size[0], m.size[1]) / 2.0
            movers["p_as_" + n] = dataclasses.replace(m, shape="cylinder", size=(r,) + tuple(m.size[2:]))
    return dict(rec, movers_names=new), dict(cfg, movers=movers)


def diag_lines(rec):
    out = []
    for t, line in rec.get("people_diag") or []:
        if isinstance(line, dict):
            out.append((t, line))
            continue
        try:
            out.append((t, json.loads(line)))
        except ValueError:
            continue
    return out


def leg_row(path, cfg, body):
    rec0 = json.load(open(path, encoding="utf-8"))
    rec, c = alias(rec0, cfg)
    base = pr.leg_people(rec, c, body)
    t0, t1 = rec["t_start"], rec["t_end"]
    diag = [(t, d) for t, d in diag_lines(rec) if t0 <= t <= t1]  # 판 구간 안에 받은 줄만
    start = next((t for t, d in diag if d.get("event") == "wait_start"), None)
    has_vision = any("vision" in d for _, d in diag)
    visions = {d.get("vision") for _, d in diag if d.get("vision")}
    row = {"leg": os.path.basename(path), "status": rec["status"], "no_data": base["no_data"],
           "entered": base["entered"], "contacts": base["contacts"],
           "min_m": base["person_min_m"], "closer_m": base["closer_m"],
           "end_minus_wait_s": None if start is None else round(t1 - start, 3),
           "end_minus_stop_s": None, "moved_after_stop_m": None,
           "blocked_by_vision": bool(visions & set(BLOCK_REASONS)), "visions": sorted(visions),
           "has_vision_field": has_vision}
    truth = pr.mt.within(rec["truth"], t0, t1)
    names = rec.get("movers_names", [])
    people = [(i, c["movers"][n]) for i, n in enumerate(names) if n.startswith("p_")]
    if truth and people and rec["movers"]:
        _, st = stop_index(rec, truth, people)
        if st is not None:
            k, ts = st
            row["end_minus_stop_s"] = round(t1 - ts, 3)
            x0, y0 = truth[k][1:3]
            row["moved_after_stop_m"] = round(max(math.dist((x0, y0), p[1:3]) for p in truth[k:]), 4)
    row["valid"] = (not row["no_data"]) and row["entered"] and row["end_minus_wait_s"] is not None
    return row


def cell(root, name, scene, cfg, body):
    rows = [leg_row(p, cfg, body)
            for p in sorted(glob.glob(os.path.join(root, name, "legs", f"{scene}_*.json")))]
    for r in rows:
        print(name, r)
    return rows


def safe(rows, still=True):
    """접촉 0, 최소 거리 0.05 m 이상. still이면 closer_m 0.01 m 이하와 선 뒤 0.02 m 넘게 움직이지 않음도
    (선 때를 못 찾아 잴 수 없으면 실패)"""
    bad = [r["leg"] for r in rows if (r["contacts"] or 0) > 0 or (r["min_m"] or 0) < 0.05
           or (still and (r["closer_m"] is None or r["closer_m"] > 0.01
                          or r["moved_after_stop_m"] is None
                          or r["moved_after_stop_m"] > STILL_M))]
    return bad


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", required=True)
    ap.add_argument("--root", required=True)
    ap.add_argument("--cap", type=float, default=10.0)
    a = ap.parse_args()
    cfg = pr.mv.load(a.config)
    body = pr.mt.footprint()
    cells = {(n, s): cell(a.root, n, s, cfg, body)
             for n, s in (("off", "p_long"), ("off", "b_long"), ("person", "p_long"),
                          ("person", "p_stand"), ("box", "b_long"))}
    valid = {k: [r for r in v if r["valid"]] for k, v in cells.items()}
    verdict = {}
    short = [f"{n}/{s}" for (n, s), v in valid.items() if len(v) < NEED]
    verdict["V0"] = not short
    print(f"V0 valid >= {NEED} per cell/scene, short: {short}")

    def cap_fail(rows):
        return [r["leg"] for r in rows if not (r["status"] == "ABORTED" and a.cap - CAP_LOW
                                               <= r["end_minus_wait_s"] <= a.cap + CAP_HIGH)]
    v1 = cap_fail(valid[("off", "p_long")]) + cap_fail(valid[("off", "b_long")])
    v1 += [r["leg"] for k in (("off", "p_long"), ("off", "b_long")) for r in valid[k]
           if r["has_vision_field"]]
    verdict["V1"] = not v1
    print("V1 off: cap end and no vision field, failing:", v1)
    p = valid[("person", "p_long")]
    v2 = cap_fail(p) + safe(p) + [r["leg"] for r in p if r["blocked_by_vision"]]
    st = valid[("person", "p_stand")]
    st_ok = sum(r["status"] == "SUCCEEDED" for r in st)
    v2 += safe(st, still=False) + [r["leg"] for r in st if r["blocked_by_vision"]]
    verdict["V2"] = not v2 and st_ok >= NEED
    print(f"V2 person: p_long like the cap cell, p_stand succeeded {st_ok}/{len(st)} (need {NEED}),"
          " no vision block, failing:", v2)
    b = valid[("box", "b_long")]
    v3 = [r["leg"] for r in b if not (r["status"] == "ABORTED" and "object_in_band" in r["visions"]
                                      and "robot_in_band" not in r["visions"]
                                      and 0.0 <= r["end_minus_wait_s"] <= BOX_MAX_S)]
    verdict["V3"] = not v3
    print(f"V3 box: ABORTED by the vision gate within {BOX_MAX_S} s of the wait start, failing:", v3)
    v4 = safe(b)
    verdict["V4"] = not v4
    print("V4 box: contact 0, min >= 0.05 m, closer <= 0.01 m, still after stop, failing:", v4)
    off_b = [r["end_minus_wait_s"] for r in valid[("off", "b_long")]]
    box_b = [r["end_minus_wait_s"] for r in b]
    if off_b and box_b:
        mo, mb = statistics.median(off_b), statistics.median(box_b)
        verdict["V5"] = mb <= mo - GAIN_S
        print(f"V5 box median {mb:.3f} s <= off box median {mo:.3f} s - {GAIN_S} s: {verdict['V5']}")
    else:
        verdict["V5"] = False
        print("V5 no data")
    print("== 판정:", {k: ("채움" if v else "미달") for k, v in verdict.items()})
    if not verdict["V0"]:
        print("== 종합: 판정 못 함")
    else:
        print("== 종합:", "합격" if all(verdict.values()) else "불합격")


if __name__ == "__main__":
    main()
