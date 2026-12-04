"""first_call.py가 낸 takeover_<tag>.csv를 묶어 표를 낸다.
  python3 pool.py out > out/pool.txt
묶음: 실물 G(1203_c1 · 1203_g_order* · 1203_g · 1204_*), 실물 L1(1203_g_L1), 시뮬 G(sim_G_*).
"""
import csv
import glob
import statistics
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / "2026-12-02" / "mppi_pi4_real" / "analysis"))
from handoff_classify import spearman  # noqa: E402


def group_of(tag: str) -> str:
    if tag.startswith("sim_"):
        return "sim_G"
    return "real_L1" if tag.endswith("_L1") else "real_G"


def f(x):
    return None if x in ("", None) else float(x)


def load(d: str) -> list[dict]:
    rows = []
    for p in sorted(glob.glob(f"{d}/takeover_*.csv")):
        for r in csv.DictReader(open(p)):
            r["group"] = group_of(r["tag"])
            r["calls"] = [float(x) for x in r["calls_1_10"].split()]
            rows.append(r)
    return rows


def profile(rows) -> list[tuple]:
    out = []
    for k in range(10):
        v = sorted(r["calls"][k] for r in rows if len(r["calls"]) > k)
        if v:
            out.append((k + 1, len(v), statistics.median(v), v[-1], sum(x > 25 for x in v), sum(x > 40 for x in v)))
    return out


def med(v):
    v = [x for x in v if x is not None]
    return statistics.median(v) if v else float("nan")


def rho(rows, a, b):
    p = [(a(r), b(r)) for r in rows]
    p = [(x, y) for x, y in p if x is not None and y is not None]
    return (spearman([x for x, _ in p], [y for _, y in p]) if len(p) >= 3 else float("nan")), len(p)


def main(d: str) -> None:
    rows = load(d)
    print("# 1. 넘겨받음 뒤 호출 순번별 compute_ms (묶음 · 종류별)")
    sel = [("real_G start", lambda r: r["group"] == "real_G" and r["kind"] == "start"),
           ("real_G mid", lambda r: r["group"] == "real_G" and r["kind"] == "mid"),
           ("real_L1 start", lambda r: r["group"] == "real_L1" and r["kind"] == "start"),
           ("real_L1 mid", lambda r: r["group"] == "real_L1" and r["kind"] == "mid"),
           ("sim_G all", lambda r: r["group"] == "sim_G")]
    for name, fn in sel:
        rs = [r for r in rows if fn(r)]
        print(f"## {name}: 넘겨받음 {len(rs)}개, 1 s 뒤 중앙값의 중앙값 {med([f(r['med_after_1s']) for r in rs]):.2f} ms")
        print("  순번 | n | p50 | 최대 | 25 ms 초과 | 40 ms 초과")
        for k, n, p50, mx, o25, o40 in profile(rs):
            print(f"  {k:>2} | {n:>3} | {p50:6.2f} | {mx:6.2f} | {o25:>2} | {o40:>2}")
    print("\n# 2. 넘겨받음마다: 첫 호출 / 첫 1 s 최대 / 1 s 뒤 중앙값 (1 s 뒤 호출이 있는 것만)")
    for name, fn in sel:
        rs = [r for r in rows if fn(r) and f(r["med_after_1s"])]
        if not rs:
            continue
        c1 = [f(r["c1"]) / f(r["med_after_1s"]) for r in rs]
        mx = [f(r["max_1s"]) / f(r["med_after_1s"]) for r in rs]
        print(f"  {name}: n {len(rs)} | 첫 호출/중앙값 p50 {statistics.median(c1):.2f} 최대 {max(c1):.2f}"
              f" | 첫 1 s 최대/중앙값 p50 {statistics.median(mx):.2f} 최대 {max(mx):.2f}"
              f" | 첫 1 s 최대가 나온 순번 p50 {statistics.median(int(r['max_1s_call']) for r in rs)}")
    print("\n# 3. 실물 G 넘김마다 짝지은 표 (handoff_classify 정의)")
    print("  tag | n | 종류 | 구간 | c1 ms | 첫 1 s 최대 ms(순번) | |odom w| | |명령 w| | 꼴 | 지나침 ° | 다음 재개입 s")
    pr = [r for r in rows if r["group"] == "real_G" and r["handoff"] == "1"]
    for r in pr:
        print(f"  {r['tag']} | {r['n']} | {r['kind']} | {r['leg']} | {f(r['c1']):.1f} | {f(r['max_1s']):.1f}({r['max_1s_call']})"
              f" | {abs(f(r['w_odom_h'])):.2f} | {abs(f(r['w_cmd_h'])):.2f} | {r['class']} | {f(r['overshoot_deg']):.1f}"
              f" | {'' if f(r['t_next_rot']) is None else '%.2f' % f(r['t_next_rot'])}")
    print("\n# 4. 순위 상관(Spearman), 짝지은 넘김")
    ab = lambda k: (lambda r: None if f(r[k]) is None else abs(f(r[k])))  # noqa: E731
    for name, fn in [("real_G 전체", lambda r: True), ("real_G start", lambda r: r["kind"] == "start"),
                     ("real_G mid", lambda r: r["kind"] == "mid"),
                     ("real_G |odom w| >= 0.8", lambda r: abs(f(r["w_odom_h"])) >= 0.8),
                     ("real_G |odom w| < 0.8", lambda r: abs(f(r["w_odom_h"])) < 0.8)]:
        rs = [r for r in pr if fn(r)]
        a, n = rho(rs, ab("c1"), ab("overshoot_deg"))
        b, _ = rho(rs, ab("max_1s"), ab("overshoot_deg"))
        c, _ = rho(rs, ab("w_odom_h"), ab("overshoot_deg"))
        e, _ = rho(rs, ab("w_odom_h"), ab("max_1s"))
        print(f"  {name}: n {n} | c1~지나침 {a:.2f} | 첫 1 s 최대~지나침 {b:.2f} | |odom w|~지나침 {c:.2f} | |odom w|~첫 1 s 최대 {e:.2f}"
              f" | 지나침 꼴 {sum(r['class'] == 'overshoot' for r in rs)}/{len(rs)} | 지나침 p50 {med([f(r['overshoot_deg']) for r in rs]):.1f}°")
    sim = [r for r in rows if r["group"] == "sim_G" and r["handoff"] == "1"]
    a, n = rho(sim, ab("max_1s"), ab("overshoot_deg"))
    c, _ = rho(sim, ab("w_odom_h"), ab("overshoot_deg"))
    print(f"  sim_G 전체: n {n} | 첫 1 s 최대~지나침 {a:.2f} | |odom w|~지나침 {c:.2f}"
          f" | 지나침 꼴 {sum(r['class'] == 'overshoot' for r in sim)}/{len(sim)} | 지나침 p50 {med([f(r['overshoot_deg']) for r in sim]):.1f}°"
          f" | 첫 1 s 최대 p50 {med([f(r['max_1s']) for r in sim]):.2f} ms")
    print("\n# 6. 실물 G: 종류 x 넘김 때 |odom w| 묶음별 순번 1~4 호출")
    print("  묶음 | 넘겨받음 | 순번 1~4에 25 ms 넘은 호출이 있는 넘겨받음 | 순번 1~4 호출 수 | 25 ms 초과 | 40 ms 초과 | 50 ms 초과")
    rg = [r for r in rows if r["group"] == "real_G"]
    wab = lambda r: None if f(r["w_odom_h"]) is None else abs(f(r["w_odom_h"]))  # noqa: E731
    for kind in ("start", "mid"):
        for name, fn in [("|w| >= 0.8", lambda r: wab(r) is not None and wab(r) >= 0.8),
                         ("|w| < 0.8", lambda r: wab(r) is not None and wab(r) < 0.8),
                         ("짝인 넘김 없음", lambda r: wab(r) is None)]:
            rs = [r for r in rg if r["kind"] == kind and fn(r)]
            v = [x for r in rs for x in r["calls"][:4]]
            print(f"  {kind} {name} | {len(rs)} | {sum(max(r['calls'][:4]) > 25 for r in rs)} | {len(v)} | "
                  f"{sum(x > 25 for x in v)} | {sum(x > 40 for x in v)} | {sum(x > 50 for x in v)}")
    print("\n# 5. 구간(leg)마다 재개입 (실물 G, shim_metrics.leg_shim)")
    print("  tag | 구간 | 길이 s | 호출 | 넘겨받음 | 시작 넘겨받음의 첫 1 s 최대 ms | 재개입 s | 재개입 수")
    for p in sorted(glob.glob(f"{d}/legs_*.csv")):
        for r in csv.DictReader(open(p)):
            if r["mid_reint_cmd_s"] == "" or r["tag"].endswith("_L1"):
                continue
            print(f"  {r['tag']} | {r['leg']} | {f(r['dur_s']):.1f} | {r['n_calls']} | {r['n_takeover']} | "
                  f"{'' if f(r['max_1s_start']) is None else '%.1f' % f(r['max_1s_start'])} | {f(r['mid_reint_cmd_s']):.2f} | {r['mid_reint_n']}")


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else str(HERE / "out"))
