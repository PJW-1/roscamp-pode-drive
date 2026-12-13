"""MPPI 시뮬 튜닝(12-02) 칸 표: 장면 · 구간 · controller마다 기준 문서 4 · 6절 지표를 낸다(읽기만).
  python3 tools/nav_bench/tune_report.py --config docs/mppi_sim_tune_2026-12-02/oe3.yaml \
      --legs results/2026-12-02/mppi_sim_tune/0b_oe3/legs [--out DIR] [--missed]
- 구간 표: 성공, 시간, 제자리 회전, 끝 거리, 끝 방향 오차(도착 yaw − goal yaw, 사용자 답 3), 먼 멈춤,
  중간 재개입(shim 회전 명령 시간), MPPI가 몰 때 shim 각도 > 0.25 비율, 경로 이탈(참값과 최신 /plan의 옆 거리:
  구간 평균의 평균, 구간 최대의 최대), 몸 최소 거리, 출발 자세 벗어남.
- 재현 판정(4절): A = oe3의 L1 구간당 중간 재개입 명령 시간 ≥ 1.7 s 또는 shim 각도 비율 ≥ 26 %(oe3만 센다).
  B = e3_side의 L1 once(S_once) 판(반복) 가운데, goal까지 0.05 m 넘게 떨어진 채 10 s 넘게 멈춘
  구간이 있는 판이 1판 이상(5판 기준). 멈춘 뒤 결국 도착했어도 멈춤은 센다(실물 B는 8 cm 앞 120 s 멈춤).
  다른 controller의 같은 값은 참고로 적는다.
- --missed를 주면 칸마다 그 칸의 launch 로그(<칸>/*/launch_*.out)에서만 주기 놓침 경고를 구간 벽시계 구간으로 세어
  csv의 missed_loops에 적는다(최종 칸). 두 도메인을 같이 돌리므로 옆 칸 로그와 섞지 않는다. 로그가 없는 칸은 멈춘다.
"""
import argparse
import csv
import json
import math
import statistics
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import metrics as mt  # noqa: E402
import movers as mv  # noqa: E402

A_REINT_S = 1.7
A_FRAC = 0.26
B_STALL_S = 10.0
A_CTL = "FollowPathMPPI_L1"
B_CTL = "FollowPathMPPI_S_once"


def mean(vals):
    vals = [v for v in vals if v is not None]
    return statistics.fmean(vals) if vals else None


def f(v, digits=2):
    return "-" if v is None else f"{v:.{digits}f}"


def pooled_frac(legs):
    n = sum(r["mppi_cmd_n"] or 0 for r in legs)
    gt = sum(r["shim_gt025_n"] or 0 for r in legs)
    return gt / n if n else None


def leg_table(rows):
    keys = list(dict.fromkeys((r["scenario"], r["leg"], r["controller"]) for r in rows))
    out = ["| 장면 | 구간 | controller | 성공 | 시간 s | 회전 s | 끝 거리 m (최대) | 끝 yaw 오차 ° (평균, 최대)"
           " | 먼 멈춤 판 (최장 s) | 중간 재개입 s/구간 (번) | shim > 0.25 | 경로 이탈 m (평균, 최대)"
           " | 몸 최소 m | 출발 벗어남 |",
           "|---|---|---|---|---|---|---|---|---|---|---|---|---|---|"]
    for scen, leg, ctl in keys:
        legs = [r for r in rows if (r["scenario"], r["leg"], r["controller"]) == (scen, leg, ctl)]
        ok = sum(bool(r["ok"]) for r in legs)
        yaw = [abs(math.degrees(r["end_yaw_err_rad"])) for r in legs
               if r["end_yaw_err_rad"] is not None]
        ends = [r["end_err_m"] for r in legs if r["end_err_m"] is not None]
        stalled = [r for r in legs if r["stall_far"]]
        reint = mean(r["mid_reint_cmd_s"] for r in legs)
        reint_n = sum(r["mid_reint_n"] or 0 for r in legs)
        frac = pooled_frac(legs)
        bodies = [r["body_min_m"] for r in legs if r["body_min_m"] is not None]
        path_max = [r["path_err_max_m"] for r in legs if r["path_err_max_m"] is not None]
        out.append(
            f"| {scen} | {leg or '-'} | {ctl} | {ok}/{len(legs)} | {f(mean(r['time_s'] for r in legs), 1)}"
            f" | {f(mean(r['turn_s'] for r in legs), 1)}"
            f" | {f(mean(ends), 3)} ({f(max(ends) if ends else None, 3)})"
            f" | {f(mean(yaw), 1)}, {f(max(yaw) if yaw else None, 1)}"
            f" | {len(stalled)} ({f(max((r['stall_far_s'] for r in stalled), default=None), 1)})"
            f" | {f(reint)} ({reint_n if reint is not None else '-'})"
            f" | {'-' if frac is None else f'{100 * frac:.0f} %'}"
            f" | {f(mean(r['path_err_mean_m'] for r in legs), 3)}, {f(max(path_max) if path_max else None, 3)}"
            f" | {f(min(bodies) if bodies else None, 3)}"
            f" | {sum(r['start_ok'] is False for r in legs)} |")
    return "\n".join(out)


def verdicts(rows):
    lines = []
    for ctl in dict.fromkeys(r["controller"] for r in rows if r["scenario"] == "oe3"):
        legs = [r for r in rows if r["scenario"] == "oe3" and r["controller"] == ctl]
        reint, frac = mean(r["mid_reint_cmd_s"] for r in legs), pooled_frac(legs)
        if reint is None and frac is None:
            continue
        hit = (reint or 0) >= A_REINT_S or (frac or 0) >= A_FRAC
        word = ("재현" if hit else "재현 안 됨") if ctl == A_CTL else ("넘음" if hit else "안 넘음") + "(참고)"
        lines.append(f"- A {ctl}: 중간 재개입 {f(reint)} s/구간(문턱 {A_REINT_S}), shim > 0.25 "
                     f"{'-' if frac is None else f'{100 * frac:.0f} %'}(문턱 {100 * A_FRAC:.0f} %)"
                     f" → {word}")
    for ctl in dict.fromkeys(r["controller"] for r in rows if r["scenario"] == "e3_side"):
        legs = [r for r in rows if r["scenario"] == "e3_side" and r["controller"] == ctl]
        reps = sorted({r["repeat"] for r in legs})
        bad = sorted({r["repeat"] for r in legs if (r["stall_far_s"] or 0) > B_STALL_S})
        if ctl == B_CTL:
            # 멈춘 판이 있으면 판 수와 관계없이 재현, 없으면 5판을 채워야 재현 안 됨
            word = "재현" if bad else ("재현 안 됨" if len(reps) >= 5 else f"판정 보류(판 {len(reps)} < 5)")
        else:
            word = ("멈춤 있음" if bad else "멈춤 없음") + "(참고)"
        lines.append(f"- B {ctl}: {len(bad)}/{len(reps)}판에서 goal 0.05 m 밖 {B_STALL_S:.0f} s 넘는 멈춤"
                     f" → {word}")
    return "\n".join(lines)


def cell_missed(legs_dir):
    """그 칸(legs 폴더의 위 폴더)의 launch 로그에서 읽은 주기 놓침 경고 시각."""
    logs = sorted(Path(legs_dir).resolve().parent.glob("*/launch_*.out"))
    if not logs:
        raise FileNotFoundError(f"launch 로그 없음: {legs_dir}")
    stamps = []
    for path in logs:
        with open(path, encoding="utf-8", errors="replace") as fh:
            stamps += mt.missed_loop_times(fh)
    return stamps


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", required=True)
    ap.add_argument("--legs", required=True, nargs="+")
    ap.add_argument("--out", help="tune_table.md와 tune_legs.csv를 쓸 폴더")
    ap.add_argument("--cmd-period", type=float, default=0.05)
    ap.add_argument("--missed", action="store_true", help="칸마다 그 칸 launch 로그로 주기 놓침을 센다")
    args = ap.parse_args(argv)
    cfg = {**mv.load(args.config), "cmd_period_s": args.cmd_period}
    body, statics = mt.footprint(), mt.arena_rects()
    rows = []
    for d in args.legs:
        missed = cell_missed(d) if args.missed else None
        rows += [mt.leg_metrics(json.loads(p.read_text(encoding="utf-8")), cfg, body, statics, missed=missed)
                 for p in sorted(Path(d).glob("*.json"))]
    if not rows:
        print("no leg json")
        return 2
    text = leg_table(rows) + "\n\n" + (verdicts(rows) or "- 재현 판정 대상 없음")
    print(text)
    if args.out:
        out = Path(args.out)
        out.mkdir(parents=True, exist_ok=True)
        (out / "tune_table.md").write_text(text + "\n", encoding="utf-8")
        with open(out / "tune_legs.csv", "w", newline="", encoding="utf-8") as fh:
            w = csv.DictWriter(fh, fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rows)
    return 0


if __name__ == "__main__":
    sys.exit(main())
