#!/usr/bin/env python3
"""좁은 틈 costmap 회귀 판정(criteria.md 1 · 2절을 그대로 계산한다).

    python3 regress.py R [--scene g4|h4|lap|cart ...] [--base R_BASE] [--json out.json]

R은 run_all.sh의 판 폴더(R/g4/judge.jsonl, R/h4/judge.jsonl, R/lap/analysis_lap_main.jsonl, R/cart/judge.jsonl).
장면마다 결과는 아래 넷 가운데 하나다.
  pass          원래 기준(1절) 합격이고 기존 값 대비 허용 범위(2절) 안
  fail_original 원래 기준을 어김(옛 main 판으로 구제하지 않음)
  fail_bound    원래 기준은 합격이나 시간 · 덮음이 기존 값 허용 범위를 넘음(옛 main 3판과 견줘야 함)
  undetermined  판이 모자라거나 판정 불가
--base를 주면 fail_bound 장면을 옛 main 판(같은 구조의 폴더)과 같은 허용 범위로 다시 본다.
끝 코드: 0 모두 pass, 4 fail_original 있음, 5 fail_bound만 있음(--base 없이), 3 undetermined 있음(4가 우선).
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

N = 3
SLACK = 1.05  # 시간 허용 5 %
COVER_SLACK = 0.005  # 덮음 평균 허용
# criteria.md 2절 표의 기존 값
BOUND = {"g4_time_s": 224.6 * SLACK, "lap_done_s": 132.1 * SLACK, "lap_cover_mean": 0.8960 - COVER_SLACK,
         "h4_o_in_s": 91.2 * SLACK, "cart_time_mean_s": 12.9 * SLACK}


def lines(path: Path) -> list[dict]:
    if not path.exists():
        return []
    return [json.loads(t) for t in path.read_text(encoding="utf-8").splitlines() if t.strip()]


def mean(vals):
    vals = [v for v in vals if v is not None]
    return sum(vals) / len(vals) if vals else None


def g4(r: Path) -> dict:
    runs = [x for x in lines(r / "g4" / "judge.jsonl")]
    valid = [x for x in runs if x.get("verdict") in ("PASS", "FAIL")]
    times = [((x.get("record") or {}).get("orders") or {}).get("duration_s") for x in valid]
    return {"original": None if len(valid) < N else all(x["verdict"] == "PASS" for x in valid),
            "failed_original": any(x["verdict"] == "FAIL" for x in valid),
            "values": {"time_s": times}, "worst": {"time_s": max((t for t in times if t is not None), default=None)},
            "valid": len(valid)}


def lap(r: Path) -> dict:
    runs = lines(r / "lap" / "analysis_lap_main.jsonl")
    valid = [x for x in runs if x.get("verdict") in ("pass", "fail")]
    done = [x["facts"].get("lap_done") for x in valid]
    cover = [x["facts"].get("coverage_truth") for x in valid]
    return {"original": None if len(valid) < N else all(x["verdict"] == "pass" for x in valid),
            "failed_original": any(x["verdict"] == "fail" for x in valid),
            "values": {"lap_done_s": done, "cover": cover},
            "worst": {"lap_done_s": max((t for t in done if t is not None), default=None),
                      "cover_mean": mean(cover)},
            "valid": len(valid)}


def h4(r: Path) -> dict:
    found = lines(r / "h4" / "judge.jsonl")
    total = next((x for x in found if x.get("summary")), None)
    runs = [x for x in found if not x.get("summary")]
    o_in = [x.get("cleaner_o_in_s") for x in runs]
    verdict = total and total.get("verdict")
    return {"original": None if verdict not in ("pass", "fail") or len(runs) < N else verdict == "pass",
            "failed_original": verdict == "fail",
            "values": {"o_in_s": o_in}, "worst": {"o_in_s": max((v for v in o_in if v is not None), default=None)},
            "valid": len(runs)}


def cart(r: Path) -> dict:
    found = lines(r / "cart" / "judge.jsonl")
    total = next((x for x in found if x.get("summary")), None)
    runs = [x for x in found if not x.get("summary") and x.get("valid")]
    times = [x.get("time_s") for x in runs]
    verdict = total and total.get("verdict")
    return {"original": {"통과": True, "실패": False}.get(verdict), "failed_original": verdict == "실패",
            "values": {"time_s": times}, "worst": {"time_mean_s": mean(times)}, "valid": len(runs)}


READ = {"g4": g4, "lap": lap, "h4": h4, "cart": cart}


def bounds_against(scene: str, new: dict, base: dict | None) -> dict:
    """장면의 2절 비교. base가 없으면 기존 값, 있으면 옛 main 값(가장 나쁜 판 · 평균)에 같은 허용 범위."""
    w, out = new["worst"], {}
    bw = base["worst"] if base else None

    def le(name, value, ref):
        out[name] = {"value": value, "bound": ref, "ok": None if value is None or ref is None else value <= ref}

    if scene == "g4":
        le("time_s", w["time_s"], (bw["time_s"] * SLACK if bw and bw["time_s"] else None) if base
           else BOUND["g4_time_s"])
    elif scene == "lap":
        le("lap_done_s", w["lap_done_s"], (bw["lap_done_s"] * SLACK if bw and bw["lap_done_s"] else None) if base
           else BOUND["lap_done_s"])
        ref = ((bw["cover_mean"] - COVER_SLACK) if bw and bw["cover_mean"] is not None else None) if base \
            else BOUND["lap_cover_mean"]
        v = w["cover_mean"]
        out["cover_mean"] = {"value": v, "bound": ref, "ok": None if v is None or ref is None else v >= ref}
    elif scene == "h4":
        le("o_in_s", w["o_in_s"], (bw["o_in_s"] * SLACK if bw and bw["o_in_s"] else None) if base
           else BOUND["h4_o_in_s"])
    elif scene == "cart":
        le("time_mean_s", w["time_mean_s"], (bw["time_mean_s"] * SLACK if bw and bw["time_mean_s"] else None)
           if base else BOUND["cart_time_mean_s"])
    return out


def judge(scene: str, r: Path, base_r: Path | None) -> dict:
    new = READ[scene](r)
    res = {"scene": scene, "valid_runs": new["valid"], "values": new["values"], "original": new["original"]}
    if new["failed_original"] or new["original"] is False:
        res["result"] = "fail_original"
        return res
    if new["original"] is None:
        res["result"] = "undetermined"
        return res
    res["bounds"] = bounds_against(scene, new, None)
    oks = [b["ok"] for b in res["bounds"].values()]
    if all(o is True for o in oks):
        res["result"] = "pass"
        return res
    if None in oks:
        res["result"] = "undetermined"
        return res
    res["result"] = "fail_bound"
    if base_r is not None:
        base = READ[scene](base_r)
        res["base_values"] = base["values"]
        if base["original"] is None and base["valid"] < N:
            res["base_result"] = "base runs missing"
            return res
        res["bounds_vs_base"] = bounds_against(scene, new, base)
        oks = [b["ok"] for b in res["bounds_vs_base"].values()]
        if all(o is True for o in oks):
            res["result"] = "pass"
            res["rescued_by_base"] = True
        elif None in oks:
            res["result"] = "undetermined"
    return res


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", type=Path)
    ap.add_argument("--scene", nargs="*", default=["cart", "lap", "g4", "h4"])
    ap.add_argument("--base", type=Path)
    ap.add_argument("--json", type=Path)
    a = ap.parse_args(argv)
    found = [judge(s, a.runs, a.base) for s in a.scene]
    for f in found:
        print(json.dumps(f, ensure_ascii=False))
    if a.json:
        a.json.write_text(json.dumps(found, ensure_ascii=False, indent=1), encoding="utf-8")
    kinds = {f["result"] for f in found}
    return 4 if "fail_original" in kinds else 3 if "undetermined" in kinds else 5 if "fail_bound" in kinds else 0


if __name__ == "__main__":
    sys.exit(main())
