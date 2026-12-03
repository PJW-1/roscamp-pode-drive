"""try1/의 jsonl로 "한 번만 고쳐 보기" 표(markdown)를 만든다(11.8.16). python3 tables_c.py > try1/tables.md

판정 규칙(판 전에 적음): 묶음의 여섯 판 모두 기준 2 비율이 90 % 이상이면 그 묶음은 기준 2를 채운 것이다.
한 판이라도 밑이면 미달이고, 남은 판이 여섯보다 적으면 채웠다고 적지 않는다.
견줄 값 b1~b6은 이 폴더의 analysis_b.jsonl · stub_split*.jsonl · fw_corr.jsonl에서 읽는다.
"""
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
TRY = HERE / "try1"
NEED = 0.90
RUNS = 6
GROUPS = (("b", "후보 없음(b1~b6, 견줄 값)"), ("g", "corner (g1~g6)"), ("h", "front corner (h1~h6)"),
          ("a", "amcl (a1~a6)"), ("f", "front (f1~f6)"))


def load(path):
    if not path.exists():
        return []
    return [json.loads(ln) for ln in path.read_text(encoding="utf-8").splitlines() if ln.startswith("{")]


def files(g):
    if g == "b":
        return {"ana": HERE / "analysis_b.jsonl", "east": HERE / "stub_split.jsonl",
                "south": HERE / "stub_split_e1s.jsonl", "corr": HERE / "fw_corr.jsonl",
                "cause": HERE / "cause_b.jsonl", "front": HERE / "none"}
    return {"ana": TRY / f"{g}_analysis.jsonl", "east": TRY / f"{g}_stub_split.jsonl",
            "south": TRY / f"{g}_stub_split_e1s.jsonl", "corr": TRY / f"{g}_fw_corr.jsonl",
            "cause": TRY / f"{g}_cause.jsonl", "front": TRY / f"{g}_front.jsonl", "amcl": TRY / f"{g}_amcl.jsonl"}


def pct(v):
    return "—" if v is None else f"{v * 100:.1f} %"


def num(v, unit=""):
    return "—" if v is None else f"{v}{unit}"


def verdict(rows):
    if not rows:
        return "판 없음"
    names = [r["run"] for r in rows]
    low = sorted({r["run"] for r in rows
                  if r.get("edge_follow_in_2_4cm") is not None and r["edge_follow_in_2_4cm"] < NEED})
    missing = sorted({r["run"] for r in rows if r.get("edge_follow_in_2_4cm") is None})
    if low:
        more = f", 비율 없는 판 {len(missing)}" if missing else ""
        return f"기준 2 미달: {len(set(names))}판 가운데 {len(low)}판이 90 % 밑({', '.join(low)}){more}"
    if len(set(names)) != len(names):
        return f"판정 못 함: 같은 판이 두 번 들어 있다({sorted(n for n in set(names) if names.count(n) > 1)})"
    if missing:
        return f"판정 못 함: 비율 없는 판 {len(missing)}({', '.join(missing)})"
    if len(rows) != RUNS:
        return f"판정 못 함: 판이 {len(rows)}판({RUNS}판 필요), 있는 판은 모두 90 % 이상"
    return f"기준 2 채움: {RUNS}판 모두 90 % 이상"


def criteria(g, title):
    f = files(g)
    rows = load(f["ana"])
    if not rows and g in "hf":
        return
    front = {r["run"]: r for r in load(f["front"])}
    print(f"## {title}\n")
    print(f"{verdict(rows)}\n")
    print("| 판 | 기준 2: 틈 2~4 cm 비율 | 가장자리 틈 최소 / 중앙 / 최대 | 바깥 벽 최소 틈(기준 5) | 진열대 최소 틈 | 제자리 돌기 최대(기준 4) "
          "| 먼 줄 보정 비율(기준 3) | 앞 벽 보정: 먼 곳 비율 / 최대 | 끝낸 가장자리 | CLEAN_STUCK | 출고 | 모니터 |")
    print("|---|---|---|---|---|---|---|---|---|---|---|---|")
    for r in rows:
        if "error" in r:
            print(f"| {r['run']} | 분석 실패: {r['error']} |")
            continue
        gaps = r.get("edge_follow_gap_mm_p0_50_100") or [None] * 3
        fr = front.get(r["run"], {})
        no_front = "앞 벽 기록 없음" if g in "hf" else "—"
        fr_txt = (f"분석 실패: {fr['error']}" if "error" in fr else no_front) if not fr.get("samples") else (
            f"{pct(fr.get('far_shift_nonzero_frac'))} ({fr.get('far_shift_nonzero')} / {fr.get('far_samples')}) / "
            f"{fr.get('shift_abs_max_mm')} mm")
        mon = r.get("monitor") or {}
        print(f"| {r['run']} | {pct(r.get('edge_follow_in_2_4cm'))} ({r.get('edge_follow_n')}) "
              f"| {' / '.join(num(v) for v in gaps)} mm | {num(r.get('min_gap_outer_wall_mm'), ' mm')} "
              f"| {num(r.get('min_gap_shelf_mm'), ' mm')} | {num(r.get('edge_spin_max_s'), ' s')} "
              f"| {pct(r.get('line_far_shift_nonzero_frac'))} | {fr_txt} | {len(r.get('edge_legs') or [])} "
              f"| {r.get('clean_stuck')} | {r.get('shipped')} | {'PASS' if mon.get('pass') else 'FAIL'}"
              f"{' (시간 상한)' if mon.get('timed_out') else ''} |")
    print()


def spots(g, title):
    f = files(g)
    east = {r["run"]: r for r in load(f["east"])}
    south = {r["run"]: r for r in load(f["south"])}
    corr = {(r["run"], r["leg"]): r for r in load(f["corr"])}
    runs = sorted(set(east) | set(south))
    if not runs:
        return
    print(f"### 두 자리의 분해: {title} (mm, 벽 쪽이 +)\n")
    print("| 판 | 동쪽 토막: 2 cm 밑 / 표본 | 최소 틈 | 참 벗어남 평균 | controller가 본 추종 오차 | 돌기 시작 때 추정 앞섬 | 모퉁이 초기화 "
          "| edge 1 남쪽: 2 cm 밑 / 표본 | 최소 틈 | 참 벗어남 평균 | 추종 오차 |")
    print("|---|---|---|---|---|---|---|---|---|---|---|")

    def cell(split, c):
        if not split or not split.get("n"):
            return ["표본 없음", "—", "—", "—"]
        sc = (c or {}).get("stub_corr") or {}
        return [f"{split.get('n_lt_20mm')} / {split.get('n')}", num(split.get("gap_min_mm")),
                num((sc.get("d_true_mm") or [None, None])[1]), num(sc.get("track_err_mean_mm"))]

    for run in runs:
        ce, cs = corr.get((run, "edge 2")), corr.get((run, "edge 1"))
        e, s = cell(east.get(run), ce), cell(south.get(run), cs)
        ts = (ce or {}).get("turn_start") or {}
        resets = [x for x in ((ce or {}).get("pre") or {}).get("resets", []) if 30 <= x.get("yaw_deg", 0) <= 60]
        print(f"| {run} | {e[0]} | {e[1]} | {e[2]} | {e[3]} | {num(ts.get('est_along_mm'))} | {len(resets)} "
              f"| {s[0]} | {s[1]} | {s[2]} | {s[3]} |")
    print()
    if g in "hf":
        print("front를 켠 판에서 분해의 S와 추종 오차는 옆 벽 보정(applied_shift)만 뺀 값이다. 앞 벽 보정으로 옮긴 양은 그 안에 남아 있다.\n")


def amcl_table():
    rows = [(g, r) for g, _ in GROUPS if g != "b" for r in load(files(g)["amcl"])]
    if not rows:
        return
    print("## 따로 적는 값: TF 외삽 경고, AMCL 갱신, PC CPU\n")
    print("TF 외삽 경고는 launch.log에서 extrapolation이 든 줄 수(모든 로봇 / pode3가 든 줄). AMCL 갱신은 bag의 "
          "/pode3/amcl_pose 수와 시뮬 시간 평균 간격. CPU는 pode3 nav2 컨테이너(AMCL 포함)의 CPU 시간 / 산 시간이며 "
          "PC 값이라 Pi 판정에는 쓰지 않는다.\n")
    print("| 판 | TF 외삽 경고(모두 / pode3) | AMCL 갱신 수 | 평균 간격 | nav2 컨테이너 CPU |")
    print("|---|---|---|---|---|")
    for _, r in rows:
        if "error" in r:
            print(f"| {r['run']} | 분석 실패: {r['error']} |")
            continue
        print(f"| {r['run']} | {r.get('extrapolation_lines')} / {r.get('extrapolation_lines_pode3')} "
              f"| {r.get('amcl_updates')} | {num(r.get('amcl_period_mean_s'), ' s')} "
              f"| {num(r.get('nav2_cpu_pct'), ' %')} |")
    print()


if __name__ == "__main__":
    print("# 한 번만 고쳐 보기 (11.8.16)\n")
    print("판정 규칙: 묶음의 여섯 판 모두 기준 2 비율(analyze.py, 11.2) 90 % 이상이면 채움. 한 판이라도 밑이면 미달, "
          "남은 판이 여섯보다 적으면 채웠다고 적지 않는다. 값은 mm, 비율은 표본 비율.\n")
    for g, title in GROUPS:
        criteria(g, title)
    for g, title in GROUPS:
        spots(g, title)
    amcl_table()
    p = TRY / "rtf_runs.txt"
    if p.exists():
        print("## 실시간 비\n\n```")
        print(p.read_text(encoding="utf-8").strip())
        print("```")
