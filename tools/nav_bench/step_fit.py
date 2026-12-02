"""계단 응답 CSV(cmd_step_probe)에 지연 d + 1차 응답 tau를 맞춘다(읽기만).
  python3 tools/nav_bench/step_fit.py OUT_DIR/step_linear.csv OUT_DIR/step_angular.csv
맞춤 식과 격자는 feat/rl-tracks-2026-11-26의 docs/rl_sysid_2026-11-25/fit_response.py와 같다:
y = A (1 - exp(-(t - d) / tau)), t > d, 계단 시작 뒤 1 s 창, d 0~0.15 s, tau 0.0025~0.2 s(0.0025 간격).
응답 노드 맞추기 판정(기준 문서 3절): 주행 범위(v ≤ 0.12 m/s, w ≤ 1.0 rad/s)의 계단 v0.05 · v0.10 · w0.50 · w1.00
모두에서 판마다 맞춘 d, tau가 실물 11-24 계단 범위 ± 0.01 s 안. 넷 중 하나라도 없으면 통과가 아니다.
"""
import math
import sys
from collections import defaultdict
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "real_pode"))
import step_report as sr  # noqa: E402

FIT_WINDOW_S = 1.0
# 실물 pode2 11-24 계단 범위(기준 문서 3절): 축마다 (d 범위, tau 범위)
V_REAL = ((0.055, 0.084), (0.061, 0.077))
W_REAL = ((0.053, 0.058), (0.067, 0.080))
REAL = {"v0.05": V_REAL, "v0.10": V_REAL, "w0.50": W_REAL, "w1.00": W_REAL}
MARGIN = 0.01


def fit_delay_lag(t, y, a):
    best = (math.inf, math.nan, math.nan)
    for d in np.arange(0.0, 0.1505, 0.0025):
        for tau in np.arange(0.0025, 0.2005, 0.0025):
            m = np.where(t > d, a * (1.0 - np.exp(-(t - d) / tau)), 0.0)
            sse = float(np.sum((y - m) ** 2))
            if sse < best[0]:
                best = (sse, d, tau)
    return best[1], best[2]


def fits(paths):
    out = defaultdict(list)
    for s in sr.segments(sr.load_rows([str(p) for p in paths])):
        if s["set"] not in ("linear", "angular"):
            continue
        target, y = sr.response_of(s)
        sel = (s["t"] >= s["t0"]) & (s["t"] <= min(s["t1"], s["t0"] + FIT_WINDOW_S))
        out[s["label"]].append(fit_delay_lag(s["t"][sel] - s["t0"], y[sel], target))
    return out


def inside(values, rng):
    return all(rng[0] - MARGIN <= v <= rng[1] + MARGIN for v in values)


def main(argv=None):
    paths = sys.argv[1:] if argv is None else argv
    res = fits(paths)
    print("| label | n | d s (평균, 범위) | tau s (평균, 범위) | 실물 d | 실물 tau | ± 0.01 안 |")
    print("|---|---|---|---|---|---|---|")
    ok_all = True
    for label in sorted(res):
        ds, taus = [f[0] for f in res[label]], [f[1] for f in res[label]]
        real = REAL.get(label)
        verdict = "-"
        if real:
            good = inside(ds, real[0]) and inside(taus, real[1])
            ok_all &= good
            verdict = "예" if good else "아니오"
        rd = f"{real[0][0]:.3f}-{real[0][1]:.3f}" if real else "-"
        rt = f"{real[1][0]:.3f}-{real[1][1]:.3f}" if real else "-"
        print(f"| {label} | {len(ds)} | {np.mean(ds):.3f} ({min(ds):.3f}-{max(ds):.3f}) | "
              f"{np.mean(taus):.3f} ({min(taus):.3f}-{max(taus):.3f}) | {rd} | {rt} | {verdict} |")
    missing = sorted(set(REAL) - set(res))
    if missing:
        ok_all = False
        print(f"\n판정 label 없음: {', '.join(missing)}")
    print(f"\n판정 label 모두 ± 0.01 안: {'예' if ok_all else '아니오'}")
    return 0 if ok_all else 1


if __name__ == "__main__":
    sys.exit(main())
