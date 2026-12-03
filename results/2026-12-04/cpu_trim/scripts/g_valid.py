"""(가) 칸이 유효한지 본다(기준 문서 5.3절): odom 간격, DelayCompShim 요약 줄. 판정 밖 기록(계산 시간)도 함께 낸다.
  source /opt/ros/jazzy/setup.bash
  python3 g_valid.py --run <칸 폴더>/<장면> [--name FollowPathMPPI_G] [--ns /pode1] [--others FollowPathMPPI_L1]
- 유효 조건: bag의 odom 머리 시각 간격 가운데값이 0.03~0.04 s, 요약 줄의 predicted가 calls의 90 % 이상,
  unknown_cmd가 calls의 5 % 이하. 요약 줄이 없거나 calls가 0이면 "모름"이고 유효로 치지 않는다.
- 요약 줄은 <장면>/launch_*.out의 마지막 `delay_comp <이름>:` 줄이다(controller_server가 내려갈 때 남긴다).
- 함께 적는 것: bag의 예측 토픽 수와 compute_ms 수(요약 줄과 맞는지), controller별 PC compute_ms p50 · p95 · 최대.
"""
from __future__ import annotations

import argparse
import json
import re
import statistics
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ANALYSIS = HERE  # 12-04 사본: bagio.py를 옆에 두었다(원본 exp/mppi-0b6-2026-12-03 642a6ac2)
sys.path.insert(0, str(ANALYSIS))

ODOM_LO, ODOM_HI = 0.03, 0.04
PRED_MIN, UNKNOWN_MAX = 0.90, 0.05
INT_KEYS = ("calls", "predicted", "unknown_cmd", "stamp_bad", "predict_over_500us")


def parse_summary(text: str, name: str):
    """로그에서 마지막 요약 줄을 읽는다. 없으면 None."""
    found = None
    for line in text.splitlines():
        m = re.search(r"delay_comp " + re.escape(name) + r": (.*)$", line)
        if m:
            found = m.group(1)
    if found is None:
        return None
    out = {}
    for k, v in re.findall(r"(\w+)=(-?[\d.]+)", found):
        out[k] = int(v) if k in INT_KEYS else float(v)
    return out


def valid(summary, odom_p50):
    """유효 조건 세 가지. 값이 없으면 그 항목은 None. ok는 셋 모두 참일 때만 참."""
    odom = None if odom_p50 is None else ODOM_LO <= odom_p50 <= ODOM_HI
    pred = unk = None
    if summary and summary.get("calls", 0) > 0 and "predicted" in summary and "unknown_cmd" in summary:
        pred = summary["predicted"] >= PRED_MIN * summary["calls"]
        unk = summary["unknown_cmd"] <= UNKNOWN_MAX * summary["calls"]
    items = {"odom_interval": odom, "predicted": pred, "unknown_cmd": unk}
    bad = [k for k, v in items.items() if v is False]
    return {**items, "ok": all(v is True for v in items.values()),
            "verdict": "유효하지 않음" if bad else ("유효" if all(v is True for v in items.values()) else "모름")}


def quant(v, p):
    s = sorted(v)
    return s[min(len(s) - 1, int(p * len(s)))] if s else None


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--run", required=True, type=Path)
    ap.add_argument("--name", default="FollowPathMPPI_G")
    ap.add_argument("--ns", default="/pode1")
    ap.add_argument("--others", nargs="*", default=["FollowPathMPPI_L1"])
    a = ap.parse_args(argv)
    from bagio import read_path

    ns = a.ns.rstrip("/")
    text = "\n".join(p.read_text(encoding="utf-8", errors="replace") for p in sorted(a.run.glob("launch_*.out")))
    summary = parse_summary(text, a.name)
    names = [a.name, *a.others]
    topics = {f"{ns}/odom", f"{ns}/{a.name}/delay_comp_pred", *(f"{ns}/{n}/compute_ms" for n in names)}
    bag = read_path(a.run / "bag", topics)
    st = [m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 for _, m in bag.get(f"{ns}/odom", [])]
    gaps = [b - c for c, b in zip(st, st[1:])]
    p50 = statistics.median(gaps) if gaps else None
    comp = {}
    for n in names:
        v = [m.data for _, m in bag.get(f"{ns}/{n}/compute_ms", [])]
        comp[n] = {"n": len(v), "p50": quant(v, 0.5), "p95": quant(v, 0.95), "max": max(v) if v else None,
                   "over_50ms": sum(x > 50.0 for x in v)}
    out = {"summary": summary, "odom_interval": {"n": len(st), "p05": quant(gaps, 0.05), "p50": p50,
                                                 "p95": quant(gaps, 0.95)},
           "bag_counts": {"delay_comp_pred": len(bag.get(f"{ns}/{a.name}/delay_comp_pred", [])),
                          "compute_ms": comp[a.name]["n"]},
           "compute_ms": comp, "valid": valid(summary, p50)}
    json.dump(out, sys.stdout, ensure_ascii=False, indent=1)
    return 0 if out["valid"]["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
