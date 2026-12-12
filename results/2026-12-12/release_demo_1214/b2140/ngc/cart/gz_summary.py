#!/usr/bin/env python3
"""2026-12-11 좁은 틈 costmap 회귀 판 사본(원본 origin/feat/lattice-hall-2026-12-09 results/2026-12-10/lattice_gz4/gz_summary.py).
바꾼 것: 판정 칸을 옆면 카트 장면 RPP + NavFn 하나로(SCENES · VARIANTS), 판 수를 --repeats(기본 3)로, nav_bench 모듈을
이 폴더 nav_bench/에서 읽음, --json(판마다 한 줄 + 칸 판정 한 줄), Lattice 갈래 종합 판정 줄을 뺌.
판정 규칙(유효한 판 = start_ok · rtf ≥ 0.8 · 참값 덮음 · 자세 오류 0, 꼭 채울 것 = 성공 · 접촉 0 · 10 s 멈춤 0)은 그대로다.
  python3 gz_summary.py OUT --repeats 3 --json OUT/judge.jsonl --no-plot

Lattice 4차 Gazebo 요약: 칸(장면 x 설정)마다 판정 · 기록 표, NavFn 대 Lattice 비교 표(출발 전 제자리 회전 ·
구간 시간 · 도착 근처 방향 바뀜), 참고 장면 표(판정 안 함), 장면마다 궤적 그림, 판마다 길 유지 판단 줄.
3차 요약(../lattice_gz3/gz_summary.py)과 판정 규칙이 같다.

칸 폴더는 OUT/<장면>__<설정>/legs/*.json(nav_bench bench_node 기록)이다. 판 기준은 criteria_gz4.md.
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
sys.path.insert(0, str(HERE / "nav_bench"))  # 사본(metrics.py는 저장소 뿌리의 발자국 · 경기장 파일을 읽는다)
import metrics as mt  # noqa: E402
import movers as mv  # noqa: E402

SCENES = ("e3q2_cart_side",)  # 판정 장면
LATTICE = "lattice_r005_noae_pad001"
VARIANTS = ("navfn",)
REFERENCE = {}  # 참고 장면 없음
LABEL = {"oo_oi": "O_OUT→O_IN", "me_q2": "M_E→Q2", "oi_me": "O_IN→M_E", "e3q2_cart_side": "E-3→Q2 옆면 카트",
         "e3q2_cart_aisle": "E-3→Q2 통로 카트(3차, 참고)",
         "navfn": "RPP + NavFn", LATTICE: "RPP + Lattice(반지름 0.05, 해석적 확장 끔, pad 0.01)"}
REPEATS = 3  # --repeats로 바꾼다
RTF_MIN = 0.8   # 이보다 낮은 판은 유효하지 않다(판정에 쓰지 않음)
NEAR_M = 0.15   # 목표 근처: 실제 위치가 goal에서 이 거리 안
TRUTH_GAP_S = 0.2  # 참값(30 Hz)이 판 처음 · 끝 · 중간에서 이보다 길게 비면 그 판은 유효하지 않다
SPIN_SPEED = 0.02  # 제자리 회전 누적(기록만): 참값 두 점 사이 속도가 이보다 낮을 때의 방향 변화를 더한다(m/s)
KEPT, CHANGED = "kept the route", "changed the route"
MOVE_M = 0.02  # 출발: 참값이 첫 점에서 이 거리 넘게 처음 벗어난 때(출발 전 제자리 회전을 이때까지 센다)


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


def start_turn(rec: dict, cfg: dict) -> dict:
    """출발 전 움직임(기록만): goal을 보낸 뒤 참값이 MOVE_M 넘게 움직일 때까지의 시간과 그 안의 제자리 회전 시간
    (명령 vx 0, |wz| >= turn_wz). 끝까지 움직이지 않으면 판 끝까지를 센다."""
    t0, t1 = rec["t_start"], rec["t_end"]
    truth = mt.within(rec["truth"], t0, t1)
    out = {"start_wait_s": None, "start_turn_s": None}
    if not truth:
        return out
    first = truth[0][1:3]
    moved = next((p[0] for p in truth if math.dist(p[1:3], first) > MOVE_M), t1)
    out["start_wait_s"] = moved - t0
    out["start_turn_s"] = mt.time_split(mt.within(rec["cmd"], t0, moved), t0, moved, cfg["turn_wz"])["turn_s"]
    return out


def spin_in_place_deg(rec: dict) -> float | None:
    """제자리 회전 누적(기록만): 판 안에서 참값 이웃 두 점 사이 속도가 SPIN_SPEED보다 낮을 때 |방향 변화|의 합(°)."""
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
    """판 안의 길 유지 판단 줄(sim 시각, 글). 기록이 없는 판(record_kept 꺼짐)은 빈 목록."""
    return [r for r in mt.within(rec.get("keep_log", []), rec["t_start"], rec["t_end"])
            if r[1].startswith((KEPT, CHANGED))]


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
    m.update(start_turn(rec, cfg))
    m["plan_m"] = first_plan_m(rec)
    m["spin_deg"] = spin_in_place_deg(rec)
    lines = keep_lines(rec)
    m["kept_n"] = sum(1 for _, text in lines if text.startswith(KEPT))
    m["changed_n"] = sum(1 for _, text in lines if text.startswith(CHANGED))
    m["kept_plans_n"] = len(mt.within(rec.get("kept_plans", []), rec["t_start"], rec["t_end"]))
    m["keep_recorded"] = "keep_log" in rec
    m["truth_covered"] = truth_covered(rec)
    # 3차에서 더 조임(판 전, Codex 지적): 장애물(카트) 위치 설정이 한 번이라도 실패한 판은 유효하지 않다
    m["valid"] = (bool(m["start_ok"]) and m["rtf"] is not None and m["rtf"] >= RTF_MIN
                  and m["truth_covered"] and m["pose_errors"] == 0)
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
    lines = ["| 장면 | 설정 | launch 끝 | 판(유효) | 성공 | 접촉 판 | 10 s 멈춤 | 판정 | 구간 시간 s 평균 "
             "| 출발 전 제자리 회전 s 평균 | 실제 길이 m 평균 | 첫 계획 길이 m 평균 "
             "| 목표 근처 s 평균 | 근처 제자리 회전 s 평균 | 근처 wz 부호 바뀜 평균 | 끝 방향 오차 ° 평균 "
             "| 제자리 회전 누적 ° 평균 · 최대 | 몸 최소 거리 m | 길 유지 kept · changed 합 | rtf 최소 | 다시 보냄 |",
             "|" + "---|" * 21]
    verdicts = {}
    for scene, variant in cells():
        rows = cell_rows(out, scene, variant)
        done = cell_complete(out, scene, variant)
        v = verdict(rows, done) if scene in SCENES else "참고(판정 안 함)"
        if scene in SCENES:
            verdicts[(scene, variant)] = v
        valid = [r for r in rows if r["valid"]]
        lines.append(
            f"| {LABEL[scene]} | {LABEL[variant]} | {'예' if done else '아니오'} | {len(rows)}({len(valid)}) "
            f"| {sum(r['ok'] for r in rows)} | {sum(1 for r in rows if r['collisions'])} "
            f"| {sum(r['blocked'] for r in rows)} | {v} "
            f"| {fmt(mean(r['time_s'] for r in rows), 1)} | {fmt(mean(r['start_turn_s'] for r in rows), 1)} "
            f"| {fmt(mean(r['path_m'] for r in rows), 3)} "
            f"| {fmt(mean(r['plan_m'] for r in rows), 3)} | {fmt(mean(r['near_s'] for r in rows), 1)} "
            f"| {fmt(mean(r['turn_near_s'] for r in rows), 1)} "
            f"| {fmt(mean(r['doridori_near'] for r in rows), 1)} "
            f"| {fmt(mean(r['end_yaw_err_deg'] for r in rows), 1)} "
            f"| {fmt(mean(r['spin_deg'] for r in rows), 0)} · "
            f"{fmt(max((r['spin_deg'] for r in rows if r['spin_deg'] is not None), default=None), 0)} "
            f"| {fmt(min((r['body_min_m'] for r in rows if r['body_min_m'] is not None), default=None), 3)} "
            f"| {keep_sum(rows)} "
            f"| {fmt(min((r['rtf'] for r in rows if r['rtf'] is not None), default=None))} "
            f"| {sum(r['retried'] for r in rows)} |")
    return "\n".join(lines), verdicts


def cells() -> list[tuple[str, str]]:
    """판정 칸(장면 x 설정) 다음에 참고 칸."""
    return ([(s, v) for s in SCENES for v in VARIANTS]
            + [(s, v) for s, vs in REFERENCE.items() for v in vs])


def variants_for(scene: str) -> tuple:
    return VARIANTS if scene in SCENES else REFERENCE[scene]


def compare_table(out: Path) -> str:
    """NavFn 대 Lattice(기록만, 판정 안 함): 장면마다 출발 전 제자리 회전 · 구간 시간 · 도착 근처 방향 바뀜의 평균."""
    head = ["| 장면 | 설정 | 판 | 출발 전 제자리 회전 s | 출발까지 s | 구간 시간 s | 도착 근처 wz 부호 바뀜 |",
            "|---|---|---|---|---|---|---|"]
    lines = list(head)
    for scene in SCENES:
        for variant in VARIANTS:
            rows = cell_rows(out, scene, variant)
            lines.append(f"| {LABEL[scene]} | {LABEL[variant]} | {len(rows)} "
                         f"| {fmt(mean(r['start_turn_s'] for r in rows), 1)} "
                         f"| {fmt(mean(r['start_wait_s'] for r in rows), 1)} "
                         f"| {fmt(mean(r['time_s'] for r in rows), 1)} "
                         f"| {fmt(mean(r['doridori_near'] for r in rows), 1)} |")
    return "\n".join(lines)


def keep_sum(rows: list[dict]) -> str:
    """칸의 길 유지 판단 줄 수. 기록이 빠진 판이 있으면 그 수를 같이 적는다."""
    text = f"{sum(r['kept_n'] for r in rows)} · {sum(r['changed_n'] for r in rows)}"
    missing = sum(1 for r in rows if not r["keep_recorded"])
    return text + (f" (기록 없음 {missing}판)" if missing else "")


def keep_table(out: Path) -> str:
    """판마다 길 유지 판단 줄(기록만): 줄이 하나라도 있는 판의 시각(goal 보낸 뒤 s)과 글."""
    lines = ["| 장면 | 설정 | 판 | 판 시작 뒤 s | 줄 |", "|---|---|---|---|---|"]
    for scene, variant in cells():
        for rec in load_recs(out, scene, variant):
            for t, text in keep_lines(rec):
                lines.append(f"| {LABEL[scene]} | {LABEL[variant]} | {rec['repeat']} "
                             f"| {t - rec['t_start']:.1f} | {text} |")
    return "\n".join(lines) if len(lines) > 2 else "(판 안에 길 유지 판단 줄 없음)"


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
    for scene in [*SCENES, *REFERENCE]:
        cfg = load_cfg(scene)
        names = variants_for(scene)
        fig, axes = plt.subplots(1, len(names), figsize=(6.5 * len(names), 4.2), sharey=True, squeeze=False)
        for ax, variant in zip(axes[0], names, strict=True):
            recs = load_recs(out, scene, variant)
            rows = cell_rows(out, scene, variant)
            ax.add_patch(Polygon(mv.rect(x0, y0, x1, y1), fill=False, ec="0.3", lw=1.5))
            for s in shelves:
                ax.add_patch(Polygon(mv.rect(*s), fc="0.75", ec="0.4"))
            for name in cfg["scenarios"][scene]:  # 서 있는 장애물(카트)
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


def set_repeats(n: int) -> None:
    global REPEATS
    REPEATS = n


def write_json(out: Path, path: Path, verdicts: dict) -> None:
    """판마다 한 줄(판정에 쓰는 값)과 칸마다 판정 한 줄."""
    keys = ("valid", "ok", "status", "fails", "start_ok", "rtf", "truth_covered", "pose_errors", "time_s",
            "body_min_m", "path_m", "plan_m", "start_turn_s", "doridori_near", "retried")
    lines = []
    for scene, variant in cells():
        cell = f"{scene}__{variant}"
        rows = cell_rows(out, scene, variant)
        for rec, r in zip(load_recs(out, scene, variant), rows, strict=True):
            lines.append({"scene": "cart", "cell": cell, "run": rec.get("repeat"),
                          "collisions": len(r["collisions"]) if isinstance(r["collisions"], list) else r["collisions"],
                          "blocked": r["blocked"], **{k: r.get(k) for k in keys}})
        lines.append({"scene": "cart", "cell": cell, "summary": True, "verdict": verdicts[(scene, variant)],
                      "runs": len(rows), "valid_runs": sum(1 for r in rows if r["valid"]),
                      "launch_done": cell_complete(out, scene, variant), "repeats": REPEATS})
    path.write_text("".join(json.dumps(x, ensure_ascii=False, default=str) + "\n" for x in lines), encoding="utf-8")


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("--repeated", nargs=2, metavar=("SCENE", "VARIANT"))
    ap.add_argument("--no-plot", action="store_true")
    ap.add_argument("--repeats", type=int, default=REPEATS)
    ap.add_argument("--json", type=Path, help="판마다 한 줄과 칸 판정 한 줄(summary.py가 읽는다)")
    args = ap.parse_args(argv)
    out = Path(args.out)
    set_repeats(args.repeats)
    if args.repeated:
        scene, variant = args.repeated
        rep = repeated(cell_rows(out, scene, variant))
        print(" · ".join(rep) if rep else "없음")
        return 1 if rep else 0
    text, verdicts = table(out)
    print(text)
    print()
    print("판정: " + ", ".join(f"{LABEL[s]} {LABEL[v]} **{verdicts[(s, v)]}**" for s, v in cells()))
    if args.json:
        write_json(out, args.json, verdicts)
    print()
    print("### NavFn 대 Lattice (기록만, 판정 안 함)")
    print()
    print(compare_table(out))
    print()
    print("### 길 유지 판단 줄 (기록만)")
    print()
    print(keep_table(out))
    if not args.no_plot:
        for p in plot(out):
            print(f"그림: {p}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
