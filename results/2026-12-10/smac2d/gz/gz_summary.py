#!/usr/bin/env python3
"""Smac 2D Gazebo 요약: RPP + NavFn 대 RPP + Smac 2D, 장면 다섯 x 5판.

칸(장면 x 설정)마다 판정 표, 기록 표(구간 시간 · 제자리 회전 · 카트 · 진열대 모서리까지 몸 최소 거리 ·
collision ahead 멈춤 수 · 길 바꿈 수 · 통로 카트 장면의 첫 계획 길), 전체 판정 줄, 장면마다 궤적 그림.
판 · 칸 판정 규칙은 라티스 4차(2a79cfc2 lattice_gz4/gz_summary.py)와 같다.
칸 폴더는 OUT/<장면>__<설정>/legs/*.json(nav_bench bench_node 기록), launch 로그는 OUT/<장면>__<설정>/<장면>/launch_*.out.
  python3 gz_summary.py OUT                       # 요약(마크다운)과 OUT/plots/*.png. 끝 코드 0 Smac 2D 후보, 1 NavFn 그대로, 2 판정 불가
  python3 gz_summary.py OUT --cell SCENE VARIANT  # 칸 판정 한 줄. 끝 코드 0 통과, 1 실패, 2 판정 불가
"""
import argparse
import glob
import gzip
import json
import math
import re
import sys
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]  # results/2026-12-10/smac2d/gz -> 저장소
sys.path.insert(0, str(ROOT / "tools" / "nav_bench"))
import metrics as mt  # noqa: E402
import movers as mv  # noqa: E402

SCENES = ("e3q2_cart_aisle", "me_q2", "e3q2_cart_side", "oo_oi", "oi_me")  # 사슬 순서
VARIANTS = ("navfn", "smac2d")
SMAC = "smac2d"
LABEL = {"oo_oi": "O_OUT→O_IN", "me_q2": "M_E→Q2", "oi_me": "O_IN→M_E", "e3q2_cart_side": "E-3→Q2 옆면 카트",
         "e3q2_cart_aisle": "E-3→Q2 통로 카트", "navfn": "RPP + NavFn", SMAC: "RPP + Smac 2D"}
VERDICT_CODE = {"통과": 0, "실패": 1, "판정 불가": 2}
OVERALL_CODE = {"Smac 2D 후보": 0, "NavFn 그대로": 1, "판정 불가": 2}
REPEATS = 5
RTF_MIN = 0.8   # 이보다 낮은 판은 유효하지 않다
TRUTH_GAP_S = 0.2  # 참값이 판 처음 · 끝 · 중간에서 이보다 길게 비면 그 판은 유효하지 않다
SPIN_SPEED = 0.02  # 제자리 회전 누적: 참값 두 점 사이 속도가 이보다 낮을 때의 방향 변화를 더한다(m/s)
KEPT, CHANGED = "kept the route", "changed the route"
# RPP 충돌 검사 멈춤 줄(벽시계 시각). 한 사건 = 줄 사이가 EPISODE_GAP_S 이하로 이어진 것
WARN = re.compile(r"\[WARN\] \[(\d+(?:\.\d+)?)\] \[[^\]]*controller_server\]: "
                  r"RegulatedPurePursuitController detected collision ahead")
EPISODE_GAP_S = 0.3
SHELF_Y = 0.364  # 남쪽 진열대 아래 면(통로 카트 장면 첫 계획 길 가르기)


def cell_dir(out: Path, scene: str, variant: str) -> Path:
    return Path(out) / f"{scene}__{variant}"


def load_cfg(scene: str) -> dict:
    return mv.load(HERE / "scenes" / f"{scene}.yaml")


def read_text(path) -> str:
    path = str(path)
    if path.endswith(".gz"):
        with gzip.open(path, "rt") as f:
            return f.read()
    return Path(path).read_text(encoding="utf-8", errors="replace")


def load_recs(out: Path, scene: str, variant: str) -> list[dict]:
    legs = cell_dir(out, scene, variant) / "legs"
    return [json.loads(read_text(p)) for p in sorted(legs.glob("*.json*"))]


def wrap_deg(a: float) -> float:
    return (a + 180.0) % 360.0 - 180.0


def spin_in_place_deg(rec: dict) -> float | None:
    """제자리 회전 누적: 판 안에서 참값 이웃 두 점 사이 속도가 SPIN_SPEED보다 낮을 때 |방향 변화|의 합(°)."""
    truth = mt.within(rec["truth"], rec["t_start"], rec["t_end"])
    if len(truth) < 2:
        return None
    total = 0.0
    for a, b in zip(truth, truth[1:], strict=False):
        dt = b[0] - a[0]
        if dt > 0 and math.dist(a[1:3], b[1:3]) / dt < SPIN_SPEED:
            total += abs(wrap_deg(math.degrees(b[3] - a[3])))
    return total


def keep_lines(rec: dict) -> list[list]:
    """판 안의 길 유지 판단 줄(sim 시각, 글)."""
    return [r for r in mt.within(rec.get("keep_log", []), rec["t_start"], rec["t_end"])
            if r[1].startswith((KEPT, CHANGED))]


def truth_covered(rec: dict) -> bool:
    t0, t1 = rec["t_start"], rec["t_end"]
    ts = [p[0] for p in mt.within(rec["truth"], t0, t1)]
    if not ts:
        return False
    gaps = [ts[0] - t0, t1 - ts[-1], *(b - a for a, b in zip(ts, ts[1:], strict=False))]
    return max(gaps) <= TRUTH_GAP_S


def shelf_corners(path=mt.ARENA) -> list[tuple[float, float]]:
    data = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    out = []
    for x0, y0, x1, y1 in data.get("sim_shelves", data["shelves"]):
        out += [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
    return out


def corner_min(rec: dict, body, corners) -> tuple:
    """진열대 모서리까지 몸 최소 거리: 판 안 참값 자세마다 몸 다각형과 모서리 점 사이 거리의 최솟값과 그 모서리.
    몸 안에 모서리가 들면 0."""
    reach = max(math.hypot(*p) for p in body)
    best, where = math.inf, None
    for _, x, y, yaw in mt.within(rec["truth"], rec["t_start"], rec["t_end"]):
        shape = None
        for c in corners:
            if math.dist((x, y), c) - reach >= best:
                continue
            shape = shape or mv.to_world(body, x, y, yaw)
            d = mv.poly_dist(shape, [c])
            if d < best:
                best, where = d, c
    return (best, where) if where is not None else (None, None)


def cart_min(rec: dict, cfg: dict, body) -> float | None:
    """카트(움직이는 물체 기록)까지 몸 최소 거리. 카트가 없는 장면은 None."""
    movers = [cfg["movers"][n] for n in rec.get("movers_names", [])]
    if not movers or not rec.get("movers"):
        return None
    truth = mt.within(rec["truth"], rec["t_start"], rec["t_end"])
    clear = mt.body_clearance(truth, body, [], movers, rec["movers"])
    return min((d for _, d in clear), default=None)


def route(points) -> str:
    """통로 카트 장면의 길: 카트 x 범위(0.80 ~ 0.92)에서 진열대 아래 면보다 남쪽만 지나면 카트 옆 통로."""
    ys = [p[1] for p in points if 0.80 <= p[0] <= 0.92]
    if not ys:
        return "-"
    return "통로(카트 옆)" if max(ys) < SHELF_Y else "가운데 통로(북쪽)"


def first_plan_route(rec: dict) -> str:
    plans = mt.within(rec.get("plans", []), rec["t_start"], rec["t_end"])
    return route([p[:2] for p in plans[0][1]]) if plans else "-"


def warn_times(cell: Path, scene: str) -> list[float]:
    """칸 launch 로그의 collision ahead 줄 벽시계 시각(정렬)."""
    files = sorted(glob.glob(str(Path(cell) / scene / "launch_*.out*")))
    return sorted(float(m.group(1)) for f in files for m in WARN.finditer(read_text(f)))


def episodes(times: list[float], gap: float = EPISODE_GAP_S) -> int:
    """줄 사이가 gap 이하로 이어진 것을 한 사건으로 센다(소수 오차 1 µs는 이하로 본다)."""
    n, last = 0, None
    for t in sorted(times):
        if last is None or t - last > gap + 1e-6:
            n += 1
        last = t
    return n


def run_warns(rec: dict, warns: list[float]) -> list[float]:
    """판 안(sim t_start ~ t_end)에 든 줄. 벽시계 → sim은 wall_t0 = t_start로 옮긴다(4차 ref_costmap.py와 같음)."""
    if rec.get("wall_t0") is None:
        return []
    off = rec["t_start"] - rec["wall_t0"]
    return [w for w in warns if rec["t_start"] <= w + off <= rec["t_end"]]


def run_row(rec: dict, cfg: dict, body, statics, corners, warns=()) -> dict:
    m = mt.leg_metrics(rec, cfg, body, statics)
    m["spin_deg"] = spin_in_place_deg(rec)
    m["changed_n"] = sum(1 for _, text in keep_lines(rec) if text.startswith(CHANGED))
    m["keep_recorded"] = "keep_log" in rec
    m["cart_min_m"] = cart_min(rec, cfg, body)
    m["corner_min_m"], m["corner"] = corner_min(rec, body, corners)
    m["ahead_n"] = episodes(run_warns(rec, list(warns)))
    m["route"] = first_plan_route(rec)
    m["truth_covered"] = truth_covered(rec)
    m["valid"] = (bool(m["start_ok"]) and m["rtf"] is not None and m["rtf"] >= RTF_MIN
                  and m["truth_covered"] and m["pose_errors"] == 0)
    m["clean"] = bool(m["ok"]) and m["collisions"] == 0 and m["blocked"] == 0
    m["fails"] = fail_kinds(m)
    return m


def fail_kinds(m: dict) -> list[str]:
    """꼭 채울 것 셋(성공 · 접촉 0 · 10 s 멈춤 0) 가운데 어긴 것."""
    kinds = []
    if not m["ok"]:
        kinds.append(f"실패({m['status']})")
    if m["collisions"]:
        kinds.append("접촉")
    if m["blocked"]:
        kinds.append("10 s 멈춤")
    return kinds


def verdict(rows: list[dict], complete: bool = True) -> str:
    """통과: launch가 끝났고 유효한 판 REPEATS개가 모두 깨끗함. 실패: 유효한 판 하나라도 깨끗하지 않음. 그 밖 판정 불가."""
    valid = [r for r in rows if r["valid"]]
    if any(r["fails"] for r in valid):
        return "실패"
    if complete and len(rows) == REPEATS and len(valid) == REPEATS:
        return "통과"
    return "판정 불가"


def mean(values):
    vals = [v for v in values if v is not None]
    return sum(vals) / len(vals) if vals else None


def fmt(v, digits=2):
    return "-" if v is None else f"{v:.{digits}f}"


def cell_complete(out: Path, scene: str, variant: str) -> bool:
    return (cell_dir(out, scene, variant) / "done").exists()


def cell_rows(out: Path, scene: str, variant: str) -> list[dict]:
    cfg = load_cfg(scene)
    body, statics, corners = mt.footprint(), mt.arena_rects(), shelf_corners()
    warns = warn_times(cell_dir(out, scene, variant), scene)
    return [run_row(rec, cfg, body, statics, corners, warns) for rec in load_recs(out, scene, variant)]


def cell_verdict(out: Path, scene: str, variant: str) -> tuple[str, list[dict]]:
    rows = cell_rows(out, scene, variant)
    return verdict(rows, cell_complete(out, scene, variant)), rows


def scene_means(rows: list[dict]) -> tuple | None:
    """성공한 유효 판의 구간 시간 평균 · 제자리 회전 평균. 그런 판이 없으면 None."""
    good = [r for r in rows if r["valid"] and r["ok"]]
    if not good:
        return None
    return mean(r["time_s"] for r in good), mean(r["spin_deg"] for r in good)


def overall(verdicts: dict, means: dict) -> dict:
    """전체 판정. verdicts: (장면, 설정) -> 칸 판정(돌지 않은 칸은 없음), means: (장면, 설정) -> scene_means.
    Smac 2D 칸 하나라도 실패면 NavFn 그대로. 다섯 칸이 모두 통과가 아니면(판정 불가 · 돌지 않음) 판정 불가.
    NavFn 칸이 돌지 않았거나 판정 불가여도 판정 불가.
    모두 통과면 NavFn 칸에 성공한 판이 있는 장면만 더한 구간 시간 합 · 제자리 회전 합이 둘 다 NavFn 이하일 때만 Smac 2D 후보."""
    smac = [verdicts.get((s, SMAC)) for s in SCENES]
    res = {"sums": None, "left_out": []}
    if "실패" in smac:
        return dict(res, text="NavFn 그대로")
    if any(v != "통과" for v in smac):
        return dict(res, text="판정 불가")
    # NavFn 칸이 돌지 않았거나 판정 불가면 비교를 못 한다(그 장면을 빼지 않는다)
    if any(verdicts.get((s, "navfn")) not in ("통과", "실패") for s in SCENES):
        return dict(res, text="판정 불가")
    sums = {v: [0.0, 0.0] for v in VARIANTS}
    for s in SCENES:
        nav = means.get((s, "navfn"))
        if nav is None:
            res["left_out"].append(s)
            continue
        for v, m in (("navfn", nav), (SMAC, means[(s, SMAC)])):
            sums[v][0] += m[0]
            sums[v][1] += m[1] or 0.0
    res["sums"] = sums
    win = sums[SMAC][0] <= sums["navfn"][0] and sums[SMAC][1] <= sums["navfn"][1]
    return dict(res, text="Smac 2D 후보" if win else "NavFn 그대로")


def verdict_table(cells: dict) -> str:
    lines = ["| 장면 | 설정 | launch 끝 | 판(유효) | 성공 | 접촉 판 | 10 s 멈춤 | 판정 | rtf 최소 | 다시 보냄 |",
             "|" + "---|" * 10]
    for (scene, variant), c in cells.items():
        rows = c["rows"]
        lines.append(
            f"| {LABEL[scene]} | {LABEL[variant]} | {'예' if c['done'] else '아니오'} "
            f"| {len(rows)}({sum(r['valid'] for r in rows)}) | {sum(r['ok'] for r in rows)} "
            f"| {sum(1 for r in rows if r['collisions'])} | {sum(r['blocked'] for r in rows)} | {c['verdict']} "
            f"| {fmt(min((r['rtf'] for r in rows if r['rtf'] is not None), default=None))} "
            f"| {sum(r['retried'] for r in rows)} |")
    return "\n".join(lines)


def record_table(cells: dict) -> str:
    """칸마다(평균 = 성공한 유효 판) 그리고 판마다 기록만 하는 값."""
    lines = ["| 장면 | 설정 | 판 | 결과 | 구간 시간 s | 제자리 회전 ° | 카트까지 몸 m | 모서리까지 몸 m "
             "| collision ahead 멈춤 | 길 바꿈 | 첫 계획 길 |",
             "|" + "---|" * 11]
    for (scene, variant), c in cells.items():
        rows = c["rows"]
        m = scene_means(rows)
        lines.append(
            f"| {LABEL[scene]} | {LABEL[variant]} | 칸 | 성공 {sum(r['ok'] for r in rows)}/{len(rows)} "
            f"| {fmt(m and m[0], 1)} | {fmt(m and m[1], 0)} "
            f"| {fmt(min((r['cart_min_m'] for r in rows if r['cart_min_m'] is not None), default=None), 3)} "
            f"| {fmt(min((r['corner_min_m'] for r in rows if r['corner_min_m'] is not None), default=None), 3)} "
            f"| {sum(r['ahead_n'] for r in rows)} | {changed_sum(rows)} "
            f"| {routes(rows) if scene == 'e3q2_cart_aisle' else '-'} |")
        for r in rows:
            corner = "" if r["corner"] is None else f" ({r['corner'][0]:.3f}, {r['corner'][1]:.3f})"
            lines.append(
                f"| {LABEL[scene]} | {LABEL[variant]} | {r['repeat']} | {r['status']}{'' if r['valid'] else ' (무효)'} "
                f"| {fmt(r['time_s'], 1)} | {fmt(r['spin_deg'], 0)} | {fmt(r['cart_min_m'], 3)} "
                f"| {fmt(r['corner_min_m'], 3)}{corner} | {r['ahead_n']} "
                f"| {r['changed_n'] if r['keep_recorded'] else '기록 없음'} "
                f"| {r['route'] if scene == 'e3q2_cart_aisle' else '-'} |")
    return "\n".join(lines)


def changed_sum(rows: list[dict]) -> str:
    missing = sum(1 for r in rows if not r["keep_recorded"])
    return f"{sum(r['changed_n'] for r in rows)}" + (f" (기록 없음 {missing}판)" if missing else "")


def routes(rows: list[dict]) -> str:
    seen: dict[str, int] = {}
    for r in rows:
        seen[r["route"]] = seen.get(r["route"], 0) + 1
    return " · ".join(f"{k} {n}" for k, n in seen.items()) or "-"


def overall_line(res: dict, stop: str | None) -> str:
    text = f"전체 판정: **{res['text']}**"
    if res["sums"]:
        s = res["sums"]
        text += (f" (구간 시간 합 Smac 2D {s[SMAC][0]:.1f} s / NavFn {s['navfn'][0]:.1f} s, "
                 f"제자리 회전 합 Smac 2D {s[SMAC][1]:.0f}° / NavFn {s['navfn'][1]:.0f}°)")
    if res["left_out"]:
        text += (" 합에서 뺀 장면(NavFn 성공 판 없음): "
                 + ", ".join(LABEL[s] for s in res["left_out"]))
    if stop:
        text += f" 사슬 멈춤: {stop}"
    return text


def representative(rows: list[dict], recs: list[dict]) -> dict | None:
    """대표 판: 성공한 판 가운데 시간이 가운데인 판(없으면 모든 판 가운데)."""
    pairs = list(zip(rows, recs, strict=True))
    pool = [p for p in pairs if p[0]["ok"]] or pairs
    if not pool:
        return None
    pool.sort(key=lambda p: p[0]["time_s"])
    return pool[(len(pool) - 1) // 2][1]


def plot(out: Path, cells: dict) -> list[Path]:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon
    plt.rcParams["font.family"] = ["Noto Sans CJK JP", "DejaVu Sans"]  # 한글이 든 CJK 글꼴
    data = yaml.safe_load(mt.ARENA.read_text(encoding="utf-8"))
    x0, y0, x1, y1 = data["bounds"]
    shelves = data.get("sim_shelves", data["shelves"])
    made = []
    (Path(out) / "plots").mkdir(parents=True, exist_ok=True)
    for scene in SCENES:
        cfg = load_cfg(scene)
        fig, axes = plt.subplots(1, len(VARIANTS), figsize=(6.5 * len(VARIANTS), 4.2), sharey=True, squeeze=False)
        for ax, variant in zip(axes[0], VARIANTS, strict=True):
            recs = load_recs(out, scene, variant)
            rows = cells[(scene, variant)]["rows"]
            ax.add_patch(Polygon(mv.rect(x0, y0, x1, y1), fill=False, ec="0.3", lw=1.5))
            for s in shelves:
                ax.add_patch(Polygon(mv.rect(*s), fc="0.75", ec="0.4"))
            for name in cfg["scenarios"][scene]:  # 서 있는 카트
                m = cfg["movers"][name]
                (cx, cy), (sx, sy) = m.path[0], m.size[:2]
                ax.add_patch(Polygon(mv.rect(cx - sx / 2, cy - sy / 2, cx + sx / 2, cy + sy / 2),
                                     fc="tab:orange", ec="0.2", label="카트"))
            for rec in recs:
                t = mt.within(rec["truth"], rec["t_start"], rec["t_end"])
                ax.plot([p[1] for p in t], [p[2] for p in t], color="tab:blue", lw=0.8, alpha=0.45)
            rep = representative(rows, recs)
            if rep is not None:
                t = mt.within(rep["truth"], rep["t_start"], rep["t_end"])
                ax.plot([p[1] for p in t], [p[2] for p in t], color="tab:red", lw=2.0, label="대표 판 실제 궤적")
                plans = mt.within(rep.get("plans", []), rep["t_start"], rep["t_end"])
                if plans:
                    ax.plot([p[0] for p in plans[0][1]], [p[1] for p in plans[0][1]], "k--", lw=1.0,
                            label="대표 판 첫 계획")
                kept = mt.within(rep.get("kept_plans", []), rep["t_start"], rep["t_end"])
                if kept:
                    ax.plot([p[0] for p in kept[0][1]], [p[1] for p in kept[0][1]], color="tab:green",
                            ls=":", lw=1.2, label="대표 판 첫 plan_kept")
            st, gl = cfg["start"], cfg["goal"]
            ax.plot(st["x"], st["y"], "go", ms=7, label="출발")
            ax.plot(gl["x"], gl["y"], "m*", ms=11, label="도착")
            ax.set_title(f"{LABEL[variant]}  성공 {sum(r['ok'] for r in rows)}/{len(rows)}", fontsize=10)
            ax.set_xlim(x0 - 0.05, x1 + 0.05)
            ax.set_ylim(y0 - 0.05, y1 + 0.05)
            ax.set_aspect("equal")
            ax.grid(True, lw=0.3)
            ax.legend(fontsize=7, loc="lower left")
        fig.suptitle(f"{LABEL[scene]} (파랑: 모든 판, 빨강: 대표 판 = 성공한 판 가운데 시간이 가운데)", fontsize=11)
        fig.tight_layout()
        path = Path(out) / "plots" / f"{scene}.png"
        fig.savefig(path, dpi=130)
        plt.close(fig)
        made.append(path)
    return made


def collect(out: Path) -> dict:
    """돈 칸(폴더가 있는 칸)마다 판정 · 판 행 · launch 끝."""
    cells = {}
    for scene in SCENES:
        for variant in VARIANTS:
            if not cell_dir(out, scene, variant).is_dir():
                continue
            v, rows = cell_verdict(out, scene, variant)
            cells[(scene, variant)] = {"verdict": v, "rows": rows, "done": cell_complete(out, scene, variant)}
    return cells


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("--cell", nargs=2, metavar=("SCENE", "VARIANT"))
    ap.add_argument("--no-plot", action="store_true")
    args = ap.parse_args(argv)
    out = Path(args.out)
    if args.cell:
        scene, variant = args.cell
        try:
            v, rows = cell_verdict(out, scene, variant)
        except Exception as e:  # 읽기 실패는 판정 불가(끝 코드 1 = 실패로 읽히지 않게)
            print(f"{scene}:{variant} 판정 불가(요약 오류: {e!r})")
            return 2
        fails = sorted({k for r in rows if r["valid"] for k in r["fails"]})
        print(f"{scene}:{variant} {v} (판 {len(rows)}, 유효 {sum(r['valid'] for r in rows)}"
              + (f", 어긴 것: {' · '.join(fails)}" if fails else "") + ")")
        return VERDICT_CODE[v]
    cells = collect(out)
    verdicts = {k: c["verdict"] for k, c in cells.items()}
    means = {k: scene_means(c["rows"]) for k, c in cells.items()}
    res = overall(verdicts, means)
    stop_file = out / "STOPPED"
    stop = stop_file.read_text(encoding="utf-8").strip() if stop_file.exists() else None
    print("### 판정")
    print()
    print(verdict_table(cells))
    print()
    print(overall_line(res, stop))
    print()
    print("### 기록 (판정에 쓰지 않음, 칸 줄의 시간 · 회전은 성공한 유효 판 평균)")
    print()
    print(record_table(cells))
    if not args.no_plot:
        for p in plot(out, {k: cells.get(k, {"rows": []}) for k in
                            ((s, v) for s in SCENES for v in VARIANTS)}):
            print(f"그림: {p}")
    return OVERALL_CODE[res["text"]]


if __name__ == "__main__":
    sys.exit(main())
