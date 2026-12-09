#!/usr/bin/env python3
"""Lattice 2차 Gazebo 요약: 칸(장면 x 설정)마다 판정 · 기록 표, 장면마다 두 설정을 나란히 둔 궤적 그림.

칸 폴더는 OUT/<장면>__<설정>/legs/*.json(nav_bench bench_node 기록)이다. 판 기준은 criteria_gz.md.
  python3 gz_summary.py OUT                        # 표(마크다운)를 찍고 OUT/plots/*.png를 그린다
  python3 gz_summary.py OUT --repeated SCENE VAR   # 한 칸에 같은 실패가 두 번 넘게 있으면 끝 코드 1
"""
import argparse
import json
import math
import sys
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(ROOT / "tools" / "nav_bench"))
import metrics as mt  # noqa: E402
import movers as mv  # noqa: E402

SCENES = ("oo_oi", "me_q2", "oi_me")
VARIANTS = ("navfn", "lattice_noae_pad0")
LABEL = {"oo_oi": "O_OUT→O_IN", "me_q2": "M_E→Q2", "oi_me": "O_IN→M_E",
         "navfn": "RPP + NavFn", "lattice_noae_pad0": "RPP + Lattice(해석적 확장 끔, pad 0)"}
REPEATS = 5
RTF_MIN = 0.8   # 이보다 낮은 판은 유효하지 않다(판정에 쓰지 않음)
NEAR_M = 0.15   # 목표 근처: 실제 위치가 goal에서 이 거리 안
TRUTH_GAP_S = 0.2  # 참값(30 Hz)이 판 처음 · 끝 · 중간에서 이보다 길게 비면 그 판은 유효하지 않다


def cell_dir(out: Path, scene: str, variant: str) -> Path:
    return Path(out) / f"{scene}__{variant}"


def load_cfg(scene: str) -> dict:
    return mv.load(HERE / "scenes" / f"{scene}.yaml")


def load_recs(out: Path, scene: str, variant: str) -> list[dict]:
    legs = cell_dir(out, scene, variant) / "legs"
    return [json.loads(p.read_text(encoding="utf-8")) for p in sorted(legs.glob("*.json"))]


def wrap_deg(a: float) -> float:
    return (a + 180.0) % 360.0 - 180.0


def near_goal(rec: dict, cfg: dict) -> dict:
    """목표 근처 움직임(기록만): 처음 NEAR_M 안에 든 뒤 끝까지의 시간, 제자리 회전 시간, wz 부호 바뀜, 끝 방향 오차."""
    t0, t1 = rec["t_start"], rec["t_end"]
    truth = mt.within(rec["truth"], t0, t1)
    goal = cfg["goal"]
    out = {"near_s": None, "turn_near_s": None, "doridori_near": None, "end_yaw_err_deg": None}
    if not truth:
        return out
    out["end_yaw_err_deg"] = abs(wrap_deg(math.degrees(truth[-1][3]) - goal["yaw_deg"]))
    enter = next((p[0] for p in truth if math.dist(p[1:3], (goal["x"], goal["y"])) <= NEAR_M), None)
    if enter is None:
        return out
    cmd = mt.within(rec["cmd"], enter, t1)
    out["near_s"] = t1 - enter
    out["turn_near_s"] = mt.time_split(cmd, enter, t1, cfg["turn_wz"])["turn_s"]
    out["doridori_near"] = mt.sign_changes([c[2] for c in cmd], cfg["doridori_deadband"])
    return out


def truth_covered(rec: dict) -> bool:
    """참값 기록이 판 전체를 덮는지(처음 · 끝 · 중간 빈 곳이 TRUTH_GAP_S 이하)."""
    t0, t1 = rec["t_start"], rec["t_end"]
    ts = [p[0] for p in mt.within(rec["truth"], t0, t1)]
    if not ts:
        return False
    gaps = [ts[0] - t0, t1 - ts[-1], *(b - a for a, b in zip(ts, ts[1:], strict=False))]
    return max(gaps) <= TRUTH_GAP_S


def first_plan_m(rec: dict) -> float | None:
    plans = mt.within(rec.get("plans", []), rec["t_start"], rec["t_end"])
    return mv.path_length([tuple(p) for p in plans[0][1]]) if plans else None


def run_row(rec: dict, cfg: dict, body, statics) -> dict:
    m = mt.leg_metrics(rec, cfg, body, statics)
    m.update(near_goal(rec, cfg))
    m["plan_m"] = first_plan_m(rec)
    m["truth_covered"] = truth_covered(rec)
    m["valid"] = (bool(m["start_ok"]) and m["rtf"] is not None and m["rtf"] >= RTF_MIN
                  and m["truth_covered"])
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


def repeated(rows: list[dict]) -> list[str]:
    """한 칸에서 두 판 이상에 나온 같은 실패(유효 여부와 상관없이)."""
    seen: dict[str, int] = {}
    for r in rows:
        for k in r["fails"]:
            seen[k] = seen.get(k, 0) + 1
    return sorted(k for k, n in seen.items() if n >= 2)


def verdict(rows: list[dict], complete: bool = True) -> str:
    """통과: launch가 끝났고(complete) 유효한 판 REPEATS개가 모두 꼭 채울 것을 채움.
    실패: 유효한 판 하나라도 어김. 그 밖은 판정 불가."""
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
    """run_gz.sh가 그 칸의 launch를 끝까지 마치고 남긴 표지(done)가 있는지."""
    return (cell_dir(out, scene, variant) / "done").exists()


def cell_rows(out: Path, scene: str, variant: str) -> list[dict]:
    cfg = load_cfg(scene)
    body, statics = mt.footprint(), mt.arena_rects()
    return [run_row(rec, cfg, body, statics) for rec in load_recs(out, scene, variant)]


def table(out: Path) -> tuple[str, dict]:
    lines = ["| 장면 | 설정 | launch 끝 | 판(유효) | 성공 | 접촉 판 | 10 s 멈춤 | 판정 | 시간 s 평균 | 실제 길이 m 평균 | 첫 계획 길이 m 평균 "
             "| 목표 근처 s 평균 | 근처 제자리 회전 s 평균 | 근처 wz 부호 바뀜 평균 | 끝 방향 오차 ° 평균 | rtf 최소 | 다시 보냄 |",
             "|" + "---|" * 17]
    verdicts = {}
    for scene in SCENES:
        for variant in VARIANTS:
            rows = cell_rows(out, scene, variant)
            done = cell_complete(out, scene, variant)
            v = verdict(rows, done)
            verdicts[(scene, variant)] = v
            valid = [r for r in rows if r["valid"]]
            lines.append(
                f"| {LABEL[scene]} | {LABEL[variant]} | {'예' if done else '아니오'} | {len(rows)}({len(valid)}) "
                f"| {sum(r['ok'] for r in rows)} | {sum(1 for r in rows if r['collisions'])} "
                f"| {sum(r['blocked'] for r in rows)} | {v} "
                f"| {fmt(mean(r['time_s'] for r in rows), 1)} | {fmt(mean(r['path_m'] for r in rows), 3)} "
                f"| {fmt(mean(r['plan_m'] for r in rows), 3)} | {fmt(mean(r['near_s'] for r in rows), 1)} "
                f"| {fmt(mean(r['turn_near_s'] for r in rows), 1)} "
                f"| {fmt(mean(r['doridori_near'] for r in rows), 1)} "
                f"| {fmt(mean(r['end_yaw_err_deg'] for r in rows), 1)} "
                f"| {fmt(min((r['rtf'] for r in rows if r['rtf'] is not None), default=None))} "
                f"| {sum(r['retried'] for r in rows)} |")
    return "\n".join(lines), verdicts


def overall(verdicts: dict) -> str:
    """Lattice 갈래 판정: 세 장면이 모두 통과면 통과, 하나라도 실패면 실패, 그 밖은 판정 불가."""
    lat = [verdicts[(s, "lattice_noae_pad0")] for s in SCENES]
    if "실패" in lat:
        return "실패"
    return "통과" if all(v == "통과" for v in lat) else "판정 불가"


def representative(rows: list[dict], recs: list[dict]) -> dict | None:
    """대표 판: 성공한 판 가운데 시간이 가운데인 판(없으면 모든 판 가운데)."""
    pairs = [(r, rec) for r, rec in zip(rows, recs, strict=True)]
    pool = [p for p in pairs if p[0]["ok"]] or pairs
    if not pool:
        return None
    pool.sort(key=lambda p: p[0]["time_s"])
    return pool[(len(pool) - 1) // 2][1]


def plot(out: Path) -> list[Path]:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon
    plt.rcParams["font.family"] = ["Noto Sans CJK JP", "DejaVu Sans"]  # 한글이 든 CJK 글꼴(matplotlib에는 JP 이름으로 보임)
    data = yaml.safe_load(mt.ARENA.read_text(encoding="utf-8"))
    x0, y0, x1, y1 = data["bounds"]
    shelves = data.get("sim_shelves", data["shelves"])
    made = []
    (Path(out) / "plots").mkdir(parents=True, exist_ok=True)
    for scene in SCENES:
        cfg = load_cfg(scene)
        fig, axes = plt.subplots(1, 2, figsize=(13, 4.2), sharey=True)
        for ax, variant in zip(axes, VARIANTS, strict=True):
            recs = load_recs(out, scene, variant)
            rows = cell_rows(out, scene, variant)
            ax.add_patch(Polygon(mv.rect(x0, y0, x1, y1), fill=False, ec="0.3", lw=1.5))
            for s in shelves:
                ax.add_patch(Polygon(mv.rect(*s), fc="0.75", ec="0.4"))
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
            st, gl = cfg["start"], cfg["goal"]
            ax.plot(st["x"], st["y"], "go", ms=7, label="출발")
            ax.plot(gl["x"], gl["y"], "m*", ms=11, label="도착")
            ok = sum(r["ok"] for r in rows)
            ax.set_title(f"{LABEL[variant]}  성공 {ok}/{len(rows)}", fontsize=10)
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


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("--repeated", nargs=2, metavar=("SCENE", "VARIANT"))
    ap.add_argument("--no-plot", action="store_true")
    args = ap.parse_args(argv)
    out = Path(args.out)
    if args.repeated:
        scene, variant = args.repeated
        rep = repeated(cell_rows(out, scene, variant))
        print(" · ".join(rep) if rep else "없음")
        return 1 if rep else 0
    text, verdicts = table(out)
    print(text)
    print()
    print(f"Lattice 갈래 판정: **{overall(verdicts)}** (NavFn 칸: "
          + ", ".join(f"{LABEL[s]} {verdicts[(s, 'navfn')]}" for s in SCENES) + ")")
    if not args.no_plot:
        for p in plot(out):
            print(f"그림: {p}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
