"""segments.csv에서 출발 회전 · 순항 속도 표와 맞춤값, 날짜로 나눈 ETA 오차 어림을 만든다.

  python3 fit.py segments.csv --out <폴더>

단순 모델(실제 관제 ETA가 아님)은 fleet_core의 속도 값을 쓴다: 속도 0.12 m/s(nav_speed_mps = follow_speed_mps), 비율 1.0,
출발 회전 항 없음. ETA는 구간 길이 / 속도다. 끝 보정(nav_end_s)은 이 비교에서 뺐다(eta3 트랙의 몫).
"""
import argparse
import csv
import math
import statistics as st
from collections import defaultdict

from segments import MOVE_M  # noqa: E402  (출발 지연이 센 시작 거리)

V0 = 0.12  # nav_speed_mps = follow_speed_mps
# 출발 지연에는 처음 MOVE_M을 가는 시간이 들어 있다. ETA는 전체 길이를 모델 속도(V0 x 비율)로 따로 세므로 그만큼 뺀다
def move_s(ratio=1.0):
    return MOVE_M / (V0 * ratio)


def ols(xs, ys):
    """y = a + b x. (a, b, R2, 잔차 표준편차)"""
    n = len(xs)
    if n < 3:
        return None
    mx, my = sum(xs) / n, sum(ys) / n
    sxx = sum((x - mx) ** 2 for x in xs)
    if sxx == 0:
        return None
    b = sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / sxx
    a = my - b * mx
    res = [y - (a + b * x) for x, y in zip(xs, ys)]
    sst = sum((y - my) ** 2 for y in ys)
    r2 = 1 - sum(r * r for r in res) / sst if sst else 0.0
    return a, b, r2, math.sqrt(sum(r * r for r in res) / (n - 2))


def num(row, key):
    v = row.get(key, "")
    return float(v) if v not in ("", None) else None


def usable(rows):
    """경로가 바뀐 구간(path_changed)은 맞춤과 오차 표에서 뺀다."""
    return [r for r in rows if r.get("path_changed", "0") in ("0", "", 0)]


def read(path):
    rows = list(csv.DictReader(open(path, encoding="utf-8")))
    for r in rows:
        r["date"] = r["date"]
        r["stationary"] = r["stationary"] == "1"
    return rows


def depart_rows(rows):
    """서 있다가 출발한 구간, 돌아야 할 각이 있는 것."""
    return [r for r in rows if r["stationary"] and num(r, "depart_s") is not None
            and num(r, "turn_need") is not None]


def depart_fit(rows, ratio=1.0):
    pts = depart_rows(rows)
    fit = ols([num(r, "turn_need") for r in pts], [num(r, "depart_s") - move_s(ratio) for r in pts])
    return pts, fit


def cruise_by(rows, keys):
    groups = defaultdict(list)
    for r in rows:
        v = num(r, "cruise_mps")
        if v is not None:
            groups[tuple(r[k] for k in keys)].append(v)
    return {k: v for k, v in groups.items()}


def eta(model, r):
    """모델 ETA(구간 길이 기준, 출발 시점). model = (ratio, a, b) ; a, b는 서 있다 출발할 때만."""
    ratio, a, b = model
    t = num(r, "len_m") / (V0 * ratio)
    if r["stationary"] and a is not None:
        need = num(r, "turn_need") or 0.0
        t += a + b * need
    return t


def error_stats(rows, model):
    errs = [eta(model, r) - num(r, "dur_s") for r in rows]
    if not errs:
        return None
    return len(errs), st.mean(errs), st.mean(abs(e) for e in errs), st.median(abs(e) for e in errs)


def fit_model(train):
    """맞춘 날의 기록으로 (순항 비율, 출발 고정 a, 출발 회전 b)를 정한다."""
    v = [num(r, "cruise_mps") for r in train if num(r, "cruise_mps") is not None]
    ratio = min(1.0, st.median(v) / V0) if v else 1.0
    _, fit = depart_fit(train, ratio)
    a, b = (max(0.0, fit[0]), max(0.0, fit[1])) if fit else (None, None)
    return ratio, a, b


def ramp_fixed(train, ratio, b):
    """서 있다 출발한 구간의 (실제 시간 - 길이/속도 - b x 각)의 중앙값. 출발 지연과 가감속 몫을 함께 담는다."""
    res = [num(r, "dur_s") - num(r, "len_m") / (V0 * ratio) - b * (num(r, "turn_need") or 0.0)
           for r in train if r["stationary"]]
    return max(0.0, st.median(res)) if res else None


def fmt(x, d=2):
    return "-" if x is None else f"{x:.{d}f}"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("segments")
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    every = read(args.segments)
    rows = usable(every)
    md = [f"경로가 바뀐 구간 {len(every) - len(rows)}개를 뺀 {len(rows)}개(전체 {len(every)}개)로 맞췄다.\n"]

    # ---- 1. 출발 회전 ----
    md.append("## 1. 출발 회전 (서 있다가 구간을 시작한 것만)\n")
    md.append("| 묶음 | 구간 수 | 출발 고정 a (s, 처음 3 cm 시간 0.25 s를 뺀 값) | 각도 기울기 b (s/rad) | 환산 각속도 1/b (rad/s) | R2 | 잔차 sd (s) |")
    md.append("|---|---|---|---|---|---|---|")
    slots = [("전체", rows)]
    for d in sorted({r["date"] for r in rows}):
        slots.append((f"날짜 {d}", [r for r in rows if r["date"] == d]))
    for rob in sorted({r["robot"] for r in rows}):
        slots.append((f"로봇 {rob}", [r for r in rows if r["robot"] == rob]))
    slots.append(("nav_goal만", [r for r in rows if r["mode"] == "nav_goal"]))
    slots.append(("follow_path만", [r for r in rows if r["mode"] == "follow_path"]))
    dep_csv = []
    for name, sub in slots:
        pts, fit = depart_fit(sub)
        if fit:
            a, b, r2, sd = fit
            md.append(f"| {name} | {len(pts)} | {a:.2f} | {b:.2f} | {fmt(1 / b if b > 0.05 else None)} | {r2:.2f} | {sd:.2f} |")
            dep_csv.append([name, len(pts), round(a, 3), round(b, 3), round(r2, 3), round(sd, 3)])
        else:
            md.append(f"| {name} | {len(pts)} | - | - | - | - | - |")
    with open(f"{args.out}/depart_fit.csv", "w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)
        w.writerow(["group", "n", "a_s", "b_s_per_rad", "r2", "resid_sd_s"])
        w.writerows(dep_csv)
    md.append("")
    md.append("각도 구간별(서 있다 출발, 돌아야 할 각 `turn_need`):\n")
    md.append("| 각도 구간 (rad) | 구간 수 | 출발 지연 중앙값 (s, 3 cm 시간 안 뺌) | 최소 | 최대 | 실제로 돈 각 중앙값 (rad) |")
    md.append("|---|---|---|---|---|---|")
    pts = depart_rows(rows)
    for lo, hi in ((0, 0.1), (0.1, 0.3), (0.3, 0.8), (0.8, 3.2)):
        sub = [r for r in pts if lo <= num(r, "turn_need") < hi]
        if sub:
            d = [num(r, "depart_s") for r in sub]
            md.append(f"| {lo}~{hi} | {len(sub)} | {st.median(d):.2f} | {min(d):.2f} | {max(d):.2f} | "
                      f"{st.median(num(r, 'turn_done') for r in sub):.2f} |")
    md.append("")

    # ---- 2. 순항 속도 ----
    md.append("## 2. 순항 속도 (돌지 않는 곧은 구간의 속도 중앙값, 움직임 시작 뒤와 끝 앞 1 s 뺌)\n")
    md.append("| 날짜 | 로봇 | 모드 | 구간 수 | 중앙값 (m/s) | 최소 | 최대 | 중앙값 / 0.12 |")
    md.append("|---|---|---|---|---|---|---|---|")
    cr = cruise_by(rows, ("date", "robot", "mode"))
    cr_csv = []
    for k in sorted(cr):
        v = cr[k]
        md.append(f"| {k[0]} | {k[1]} | {k[2]} | {len(v)} | {st.median(v):.4f} | {min(v):.3f} | {max(v):.3f} | {st.median(v) / V0:.3f} |")
        cr_csv.append([*k, len(v), round(st.median(v), 4), round(min(v), 4), round(max(v), 4)])
    allv = [v for vs in cr.values() for v in vs]
    md.append(f"| 전체 | - | - | {len(allv)} | {st.median(allv):.4f} | {min(allv):.3f} | {max(allv):.3f} | {st.median(allv) / V0:.3f} |")
    with open(f"{args.out}/cruise_table.csv", "w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)
        w.writerow(["date", "robot", "mode", "n", "median_mps", "min", "max"])
        w.writerows(cr_csv)
    md.append("")

    # ---- 3. 끝 감속 · 정착 ----
    md.append("## 3. 끝 감속 · 정착 (끝난 구간 번호가 올라가기까지, 마지막으로 순항 80 % 이상이던 때부터)\n")
    md.append("| 끝에서 서는가 | 구간 수 | 중앙값 (s) | 평균 (s) | 최대 (s) |")
    md.append("|---|---|---|---|---|")
    for flag, label in (("1", "서서 끝남(다음 5표본 속도 < 0.02)"), ("0", "지나감")):
        t = [num(r, "tail_s") for r in rows if r.get("ends_at_rest") == flag and num(r, "tail_s") is not None]
        if t:
            md.append(f"| {label} | {len(t)} | {st.median(t):.2f} | {st.mean(t):.2f} | {max(t):.2f} |")
    md.append("")

    # ---- 4. 보정값 제안과 날짜로 나눈 오차 ----
    md.append("## 4. 보정값 제안과 단순 길이/속도 모델의 오차(모델 값 - 실제 구간 시간, 구간 시작 시점)\n")
    md.append("이 모델은 구간 전체 길이 / 속도에 출발 항을 더한 단순 모델이다. 실제 관제 ETA(현재 위치, 로봇이 보고한 남은 거리, "
              "Nav2 끝 보정)가 아니므로, 이 표는 실제 관제 ETA 오차를 검증한 것이 아니다.\n")
    full = fit_model(rows)
    md.append(f"전체 기록으로 맞춘 값: 순항 비율 {full[0]:.3f}, 출발 고정 a {fmt(full[1])} s, 출발 회전 b {fmt(full[2])} s/rad.\n")
    splits = [("11-23 · 11-26", ("11-23", "11-26"), "12-02 · 12-03", ("12-02", "12-03")),
              ("12-02 · 12-03", ("12-02", "12-03"), "11-23 · 11-26", ("11-23", "11-26"))]
    md.append("| 맞춘 날 | 잰 날 | 모드 | 모델 | 구간 수 | 평균 오차 (s) | 평균 절대 오차 (s) | 중앙 절대 오차 (s) |")
    md.append("|---|---|---|---|---|---|---|---|")
    err_csv = []
    for tname, tdates, vname, vdates in splits:
        train = [r for r in rows if r["date"] in tdates]
        test = [r for r in rows if r["date"] in vdates]
        ratio, a, b = fit_model(train)
        a_tot = ramp_fixed(train, ratio, b)
        models = [("단순 길이/속도(비율 1, 출발 항 없음)", (1.0, None, None)),
                  (f"순항 비율 {ratio:.3f}만", (ratio, None, None)),
                  (f"비율 + 출발 지연만(a {fmt(a)}, b {fmt(b)})", (ratio, a, b)),
                  (f"비율 + 출발 지연 · 가감속(a {fmt(a_tot)}, b {fmt(b)})", (ratio, a_tot, b))]
        for mode in ("follow_path", "nav_goal"):
            sub = [r for r in test if r["mode"] == mode]
            for mname, model in models:
                s = error_stats(sub, model)
                if s:
                    md.append(f"| {tname} | {vname} | {mode} | {mname} | {s[0]} | {s[1]:+.2f} | {s[2]:.2f} | {s[3]:.2f} |")
                    err_csv.append([tname, vname, mode, mname, s[0], round(s[1], 3), round(s[2], 3), round(s[3], 3)])
    with open(f"{args.out}/eta_error.csv", "w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)
        w.writerow(["fit_dates", "test_dates", "mode", "model", "n", "mean_err_s", "mae_s", "median_abs_err_s"])
        w.writerows(err_csv)
    md.append("")
    md.append("### 구간 종류별 잔차(전체 기록, 모델 = 순항 비율 + 출발 지연만, 실제 - ETA)\n")
    md.append("| 구간 종류 | 구간 수 | 평균 잔차 (s) | 중앙 잔차 (s) |")
    md.append("|---|---|---|---|")
    ratio, a, b = full
    for label, pred in (("서 있다 출발", lambda r: r["stationary"]), ("이어서 출발(지나감)", lambda r: not r["stationary"])):
        for mode in ("follow_path", "nav_goal"):
            res = [num(r, "dur_s") - eta((ratio, a, b), r) for r in rows if pred(r) and r["mode"] == mode]
            if res:
                md.append(f"| {label} · {mode} | {len(res)} | {st.mean(res):+.2f} | {st.median(res):+.2f} |")
    md.append("")
    with open(f"{args.out}/tables.md", "w", encoding="utf-8") as fh:
        fh.write("\n".join(md) + "\n")
    print("\n".join(md))


if __name__ == "__main__":
    main()
