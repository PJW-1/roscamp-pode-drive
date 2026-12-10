#!/usr/bin/env python3
"""MPPI A3f + 라티스 Gazebo 요약: 장면마다 판정(라티스 4차 기준 그대로) 표, 판마다 기록 표(판정 안 함), 장면 그림.

판정 값(성공 · 접촉 · 10 s 멈춤 · 유효한 판 · 칸 판정)은 ../lattice_gz4/gz_summary.py를 그대로 불러 쓴다.
이 실험에서 더 조인 것: MPPI A3f가 실제로 돈 판(같은 controller의 compute_ms가 판 안에 있음)만 유효하다.
기록만 하는 것: 다리(판)별 제자리 회전 시간, shim 들어간 횟수, 진열대 모서리까지 몸 최소 거리, 4차 첫 계획과의 거리.
칸 폴더는 OUT/<장면>__mppi_a3f_lattice/legs/*.json(nav_bench bench_node 기록)이다. 판 기준은 criteria_mppi_lattice.md.
  python3 mppi_summary.py OUT                 # 표(마크다운)를 찍고 OUT/plots/*.png를 그린다
  python3 mppi_summary.py OUT --cell SCENE    # 한 장면 판정을 찍는다. 끝 코드 0 통과, 1 실패, 2 판정 불가
"""
import argparse
import importlib.util
import json
import math
import sys
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]  # results/2026-12-10/lattice_mppi -> 저장소
GZ4_DIR = HERE.parent / "lattice_gz4"
sys.path.insert(0, str(ROOT / "tools" / "nav_bench"))
import metrics as mt  # noqa: E402
import movers as mv  # noqa: E402
import shim_metrics as sm  # noqa: E402


def _load(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


gz4 = _load("gz4_summary", GZ4_DIR / "gz_summary.py")  # 4차 판정 규칙

SCENES = ("me_q2", "e3q2_cart_side", "oo_oi", "oi_me")  # 도는 순서
VAR = "mppi_a3f_lattice"
CONTROLLER = "FollowPathMPPI_G_settle_A3_e_f"
LABEL = {**{s: gz4.LABEL[s] for s in SCENES},
         VAR: "MPPI A3f + Lattice(반지름 0.05, 해석적 확장 끔, pad 0.01)"}
# 4차 같은 장면 RPP + Lattice 기록(첫 계획 비교, 기록만). 4차는 me_q2 칸만 돌았다
REF4 = {"me_q2": GZ4_DIR / "runs" / "me_q2__lattice_r005_noae_pad001" / "legs"}
CODES = {"통과": 0, "실패": 1, "판정 불가": 2}


def cell_dir(out: Path, scene: str) -> Path:
    return Path(out) / f"{scene}__{VAR}"


def load_cfg(scene: str) -> dict:
    return mv.load(HERE / "scenes" / f"{scene}.yaml")


def load_recs(legs: Path) -> list[dict]:
    return [json.loads(p.read_text(encoding="utf-8")) for p in sorted(Path(legs).glob("*.json"))]


def shelf_corners(path=mt.ARENA) -> list[tuple[float, float]]:
    data = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    out = []
    for x0, y0, x1, y1 in data.get("sim_shelves", data["shelves"]):
        out += [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
    return out


def corner_min(rec: dict, body, corners) -> tuple:
    """진열대 모서리까지 몸 최소 거리(기록만): 판 안 참값 자세마다 몸 다각형과 진열대 모서리 점 사이 거리의
    최솟값과 그 모서리. 몸 안에 모서리가 들면 0."""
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


def compute_times(rec: dict) -> list[float]:
    t0, t1 = rec["t_start"], rec["t_end"]
    return sorted(c[0] for c in rec.get("compute", []) if c[1] == CONTROLLER and t0 <= c[0] <= t1)


def shim_count(rec: dict) -> int | None:
    """shim 들어간 횟수(기록만): 판 안 명령 가운데 shim 회전 조각(shim_metrics: MPPI 호출과 짝이 없는 v 0 · w ≠ 0
    명령이 0.15 s 안 간격으로 이어진 것) 수. MPPI가 돌지 않은 판은 None."""
    compute_t = compute_times(rec)
    if not compute_t:
        return None
    cmd = mt.within(rec["cmd"], rec["t_start"], rec["t_end"])
    return len(sm.episodes(cmd, sm.label_cmds(cmd, compute_t)))


def first_plan(rec: dict):
    plans = mt.within(rec.get("plans", []), rec["t_start"], rec["t_end"])
    return [tuple(p) for p in plans[0][1]] if plans else None


def hausdorff(a, b) -> float:
    return max(max(min(math.dist(p, q) for q in b) for p in a),
               max(min(math.dist(p, q) for q in a) for p in b))


def ref4_plans(scene: str) -> list:
    legs = REF4.get(scene)
    if legs is None or not legs.is_dir():
        return []
    return [p for p in (first_plan(r) for r in load_recs(legs)) if p]


def run_row(rec: dict, cfg: dict, body, statics, corners, refs) -> dict:
    m = gz4.run_row(rec, cfg, body, statics)  # 4차 판정 값
    m["mppi_ran"] = bool(compute_times(rec))
    # 더 조임(판 전): MPPI A3f가 실제로 돈 판만 유효하다(controller 고르기가 안 먹으면 RPP가 돈다)
    m["valid"] = m["valid"] and m["mppi_ran"] and rec["controller"] == CONTROLLER
    m["shim_n"] = shim_count(rec)
    rots = [m.get(k) for k in ("first_rot_s", "mid_reint_cmd_s", "goal_rot_s", "other_rot_s")]
    m["shim_rot_s"] = None if any(v is None for v in rots) else sum(rots)
    m["corner_min_m"], m["corner"] = corner_min(rec, body, corners)
    plan = first_plan(rec)
    m["plan_vs4_m"] = min(hausdorff(plan, r) for r in refs) if plan and refs else None
    return m


def cell_rows(out: Path, scene: str) -> list[dict]:
    cfg = load_cfg(scene)
    body, statics, corners = mt.footprint(), mt.arena_rects(), shelf_corners()
    refs = ref4_plans(scene)
    return [run_row(rec, cfg, body, statics, corners, refs)
            for rec in load_recs(cell_dir(out, scene) / "legs")]


def cell_verdict(out: Path, scene: str) -> tuple[str, list[dict]]:
    rows = cell_rows(out, scene)
    return gz4.verdict(rows, (cell_dir(out, scene) / "done").exists()), rows


def overall(verdicts: dict) -> str:
    """실험 판정: 네 장면이 모두 통과면 통과, 하나라도 실패면 실패, 그 밖(돌지 않은 장면 포함)은 판정 불가."""
    got = [verdicts.get(s) for s in SCENES]
    if "실패" in got:
        return "실패"
    return "통과" if all(v == "통과" for v in got) else "판정 불가"


fmt, mean = gz4.fmt, gz4.mean


def verdict_table(out: Path) -> tuple[str, dict]:
    lines = ["| 장면 | launch 끝 | 판(유효) | MPPI 돈 판 | 성공 | 접촉 판 | 10 s 멈춤 | 판정 | 구간 시간 s 평균 "
             "| 몸 최소 거리 m | rtf 최소 | 다시 보냄 |",
             "|" + "---|" * 12]
    verdicts = {}
    for scene in SCENES:
        if not cell_dir(out, scene).is_dir():
            lines.append(f"| {LABEL[scene]} | 돌지 않음 | - | - | - | - | - | - | - | - | - | - |")
            continue
        v, rows = cell_verdict(out, scene)
        verdicts[scene] = v
        valid = [r for r in rows if r["valid"]]
        lines.append(
            f"| {LABEL[scene]} | {'예' if (cell_dir(out, scene) / 'done').exists() else '아니오'} "
            f"| {len(rows)}({len(valid)}) | {sum(r['mppi_ran'] for r in rows)} | {sum(r['ok'] for r in rows)} "
            f"| {sum(1 for r in rows if r['collisions'])} | {sum(r['blocked'] for r in rows)} | {v} "
            f"| {fmt(mean(r['time_s'] for r in rows), 1)} "
            f"| {fmt(min((r['body_min_m'] for r in rows if r['body_min_m'] is not None), default=None), 3)} "
            f"| {fmt(min((r['rtf'] for r in rows if r['rtf'] is not None), default=None))} "
            f"| {sum(r['retried'] for r in rows)} |")
    return "\n".join(lines), verdicts


def record_table(out: Path) -> str:
    lines = ["| 장면 | 판 | 결과 | 어긴 것 | 구간 시간 s | 제자리 회전 s (다리 전체) | 출발 전 제자리 회전 s "
             "| shim 들어간 횟수 | shim 회전 s | 진열대 모서리까지 몸 최소 m (모서리) | 몸 최소 거리 m "
             "| 4차 첫 계획과 거리 m |",
             "|" + "---|" * 12]
    for scene in SCENES:
        if not cell_dir(out, scene).is_dir():
            continue
        for r in cell_rows(out, scene):
            corner = "-" if r["corner"] is None else f"({r['corner'][0]:.3f}, {r['corner'][1]:.3f})"
            lines.append(
                f"| {LABEL[scene]} | {r['repeat']} | {r['status']} | {' · '.join(r['fails']) or '-'} "
                f"| {fmt(r['time_s'], 1)} | {fmt(r['turn_s'], 1)} | {fmt(r['start_turn_s'], 1)} "
                f"| {'-' if r['shim_n'] is None else r['shim_n']} | {fmt(r['shim_rot_s'], 1)} "
                f"| {fmt(r['corner_min_m'], 3)} {corner} | {fmt(r['body_min_m'], 3)} "
                f"| {fmt(r['plan_vs4_m'], 3)} |")
    return "\n".join(lines)


def plot(out: Path) -> list[Path]:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon
    plt.rcParams["font.family"] = ["Noto Sans CJK JP", "DejaVu Sans"]
    data = yaml.safe_load(mt.ARENA.read_text(encoding="utf-8"))
    x0, y0, x1, y1 = data["bounds"]
    shelves = data.get("sim_shelves", data["shelves"])
    (Path(out) / "plots").mkdir(parents=True, exist_ok=True)
    made = []
    for scene in SCENES:
        if not cell_dir(out, scene).is_dir():
            continue
        cfg = load_cfg(scene)
        recs = load_recs(cell_dir(out, scene) / "legs")
        rows = cell_rows(out, scene)
        fig, ax = plt.subplots(figsize=(7.0, 4.4))
        ax.add_patch(Polygon(mv.rect(x0, y0, x1, y1), fill=False, ec="0.3", lw=1.5))
        for s in shelves:
            ax.add_patch(Polygon(mv.rect(*s), fc="0.75", ec="0.4"))
        for name in cfg["scenarios"][scene]:
            m = cfg["movers"][name]
            (cx, cy), (sx, sy) = m.path[0], m.size[:2]
            ax.add_patch(Polygon(mv.rect(cx - sx / 2, cy - sy / 2, cx + sx / 2, cy + sy / 2),
                                 fc="tab:orange", ec="0.2", label="카트"))
        for rec, r in zip(recs, rows, strict=True):
            t = mt.within(rec["truth"], rec["t_start"], rec["t_end"])
            ax.plot([p[1] for p in t], [p[2] for p in t], color="tab:blue" if r["ok"] else "tab:red",
                    lw=1.0, alpha=0.6)
            plan = first_plan(rec)
            if plan:
                ax.plot([p[0] for p in plan], [p[1] for p in plan], "k--", lw=0.6, alpha=0.5)
            if r["corner"] is not None:
                ax.plot(*r["corner"], "rx", ms=7)
        st, gl = cfg["start"], cfg["goal"]
        ax.plot(st["x"], st["y"], "go", ms=7, label="출발")
        ax.plot(gl["x"], gl["y"], "m*", ms=11, label="도착")
        ok = sum(r["ok"] for r in rows)
        ax.set_title(f"{LABEL[scene]} · {LABEL[VAR]}\n성공 {ok}/{len(rows)} (파랑 성공 · 빨강 실패, 점선 첫 계획, "
                     f"x = 가장 가까운 진열대 모서리)", fontsize=9)
        ax.set_xlim(x0 - 0.05, x1 + 0.05)
        ax.set_ylim(y0 - 0.05, y1 + 0.05)
        ax.set_aspect("equal")
        ax.grid(True, lw=0.3)
        ax.legend(fontsize=7, loc="lower left")
        fig.tight_layout()
        path = Path(out) / "plots" / f"{scene}.png"
        fig.savefig(path, dpi=130)
        plt.close(fig)
        made.append(path)
    return made


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("--cell", metavar="SCENE")
    ap.add_argument("--no-plot", action="store_true")
    args = ap.parse_args(argv)
    out = Path(args.out)
    if args.cell:
        v, rows = cell_verdict(out, args.cell)
        bad = [f"{r['repeat']}: {' · '.join(r['fails'])}" for r in rows if r["fails"]]
        invalid = [str(r["repeat"]) for r in rows if not r["valid"]]
        print(f"{args.cell} {v} (판 {len(rows)}, 유효하지 않은 판 {', '.join(invalid) or '없음'}, "
              f"어긴 판 {'; '.join(bad) or '없음'})")
        return CODES[v]
    text, verdicts = verdict_table(out)
    print(text)
    print()
    print(f"실험 판정: **{overall(verdicts)}**")
    print()
    print("### 판마다 기록 (판정 안 함)")
    print()
    print(record_table(out))
    if not args.no_plot:
        for p in plot(out):
            print(f"그림: {p}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
