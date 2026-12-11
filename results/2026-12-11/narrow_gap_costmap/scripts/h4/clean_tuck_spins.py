#!/usr/bin/env python3
"""clean_tuck 제자리 회전 순간 뽑기(2026-12-11 사용자 결정 4번의 (1)).

    python3 clean_tuck_spins.py <판 폴더> --json <판.json>          # 판 하나씩(bag 읽기, ROS source 필요)
    python3 clean_tuck_spins.py <판.json>... --md <표.md> --json <합친.json>   # 합치기(bag 안 읽음)

정의는 gazebo/clean_tuck/clean_tuck_spins.md 맨 위(판 전에 커밋)와 같다:
- clean_tuck 구간: MoveCmd target_id clean_tuck을 보낸 때부터 그 goal의 결과까지. 결과 전에 그 로봇에게 다른 명령이나
  그 goal의 CancelCmd가 가면 거기서 끝("끊김"). 결과 뒤부터 다음 명령까지는 "결과 뒤" 구간.
- 제자리 회전: 참 자세 표본마다 앞뒤 표본으로 잰 |v| < 0.02 m/s, |w| > 0.3 rad/s가 이어진 것(0.2 s 넘게 비면 끊음),
  첫 표본부터 끝 표본까지 0.5 s 이상.
- 진열대 틈: shelf_gap_moment(= analyze_gz.gaps)와 같은 발자국 · 거리 함수, 로봇 중심이 진열대 0.15 m 안일 때만.
  그 로봇의 참 자세 표본을 모두 쓴다(원본은 pode1 표본 하나 걸러).
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from collections import Counter
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import shelf_gap_moment as sgm  # noqa: E402

gz = sgm.gz
V_MAX = 0.02  # m/s
W_MIN = 0.3  # rad/s
MIN_S = 0.5  # s
LINK_S = 0.2  # s, 이보다 길게 빈 표본 사이에서 끊는다
UNDER_M = 0.01  # (2) 조건
# costmap 종류는 판 폴더 run_meta.txt 첫 줄의 빌드 기록으로 정한다(판 전 검토 뒤 고침: 전에는 위 폴더 이름). 모르면 "모름".
# local costmap 해상도는 git show <commit>:pode/pode_nav_config/params/nav2_params.yaml로 봤다(0.0125 좁은 틈, 0.025 옛)
KNOWN_BUILDS = {"/gg_build/ngc1211/new/src/install": "좁은 틈",  # 새벽 · 재시험 판(좁은 틈 costmap 브랜치)
                "/gg_build/ngc1211/base/src/install": "옛"}  # 옛 main 확인 판
KNOWN_CODES = {"264ce703": "옛", "645f171c": "옛", "449a7d46": "옛"}  # 옛 청소 판(12-05 ~ 07)의 code=
TUCK = "clean_tuck"
SCENE_PLACE = "남쪽 서쪽 진열대 남동 모서리"  # (2) 장면: 청소 로봇이 (1.014, 0.364) 근처에서 운반 로봇에게 clean_tuck으로 비킴


# ---- fleet_record ----

def tuck_windows(rec, end_t):
    """clean_tuck 명령마다 {robot, goal_id, sent_t, end_t, end, ok, reason, after}. after는 (결과 시각, 다음 명령 또는 end_t)."""
    out, open_ = [], {}
    for r in rec:
        t, o, inp = r.get("t"), r.get("out"), r.get("in")
        if t is None:
            continue
        if o in sgm.CMDS:
            w = open_.pop(r["robot"], None)
            if w is not None:
                if w["end"] is None:
                    w.update(end_t=t, end="끊김")
                else:
                    w["after"] = (w["end_t"], t)
            if o == "MoveCmd" and r.get("target_id") == TUCK:
                w = {"robot": r["robot"], "goal_id": r["goal_id"], "sent_t": t, "end_t": None, "end": None,
                     "ok": None, "reason": None, "after": None, "target": [r.get("x"), r.get("y"), r.get("yaw")]}
                out.append(w)
                open_[r["robot"]] = w
        elif o == "CancelCmd":
            w = open_.get(r.get("robot"))
            if w is not None and w["end"] is None and r.get("goal_id") == w["goal_id"]:
                w.update(end_t=t, end="끊김")
                open_.pop(r["robot"])
        elif inp in sgm.RESULTS:
            w = open_.get(r["args"][0])
            if w is not None and w["end"] is None and r["args"][1] == w["goal_id"]:
                w.update(end_t=t, end="결과", ok=r["args"][2], reason=r["args"][3])
    for w in open_.values():
        if w["end"] is None:
            w.update(end_t=end_t, end="기록 끝")
        else:
            w["after"] = (w["end_t"], end_t)
    return out


# ---- 참 자세 ----

def sample_motion(seq):
    """표본마다 (t, v, w): 앞뒤 표본의 중앙 차분. v는 두 yaw 가운데 방향으로 사영한 몸 앞 방향 속도."""
    out = []
    for a, b, c in zip(seq, seq[1:], seq[2:]):
        dt = c[0] - a[0]
        if dt <= 0:
            continue
        dyaw = math.atan2(math.sin(c[3] - a[3]), math.cos(c[3] - a[3]))
        mid = a[3] + dyaw / 2
        v = ((c[1] - a[1]) * math.cos(mid) + (c[2] - a[2]) * math.sin(mid)) / dt
        out.append((b[0], v, dyaw / dt))
    return out


def spin_spans(motion, t0, t1, v_max=V_MAX, w_min=W_MIN, min_s=MIN_S, link_s=LINK_S):
    """t0 <= t < t1 안의 제자리 회전 구간 [(시작, 끝, 평균 w)]."""
    spans, run = [], []

    def close():
        if run and run[-1][0] - run[0][0] >= min_s - 1e-9:
            spans.append((run[0][0], run[-1][0], sum(x[2] for x in run) / len(run)))

    for t, v, w in motion:
        if not t0 <= t < t1:
            continue
        ok = abs(v) < v_max and abs(w) > w_min
        if ok and run and t - run[-1][0] > link_s + 1e-9:
            close()
            run = []
        if ok:
            run.append((t, v, w))
        else:
            close()
            run = []
    close()
    return spans


def span_gap(seq, ts, te, shelves, near=sgm.NEAR_M):
    """ts <= t <= te 표본에서 진열대 최소 틈(0.15 m 안만)과 그 자리 · 몸 점. 0.15 m 안이 없으면 gap_m None, 자리는 가장 가까운 것."""
    best = closest = None
    for t, x, y, yaw in seq:
        if not ts - 1e-9 <= t <= te + 1e-9:
            continue
        poly = gz.body(x, y, yaw)
        for k, r in enumerate(shelves):
            g = gz.poly_gap(poly, gz.rect(r))
            item = (g, t, k, (x, y, yaw))
            if closest is None or g < closest[0]:
                closest = item
            if r[0] - near <= x <= r[2] + near and r[1] - near <= y <= r[3] + near and (best is None or g < best[0]):
                best = item
    pick = best or closest
    if pick is None:
        return None
    g, t, k, pose = pick
    r = shelves[k]
    _, body_pt, shelf_pt = sgm.closest_pair(gz.body(*pose), r)
    local = sgm.to_body(body_pt, pose)
    return {"gap_m": None if best is None else round(g, 4), "gap_raw": None if best is None else g, "t": round(t, 2),
            "place": f"{sgm.shelf_name(k, r)} {sgm.face_of(shelf_pt, r)}",
            "body_point_local": [round(v, 4) for v in local], "body_part": sgm.body_part(local),
            "pose": [round(v, 4) for v in pose], "nearest_m": round(closest[0], 4),
            "centre_to_shelf_m": round(point_rect(pose[:2], r), 4), "centre_raw": point_rect(pose[:2], r)}


def point_rect(p, r) -> float:
    """점에서 사각형 (x0, y0, x1, y1)까지 유클리드 거리(안이면 0)."""
    return math.hypot(max(r[0] - p[0], 0.0, p[0] - r[2]), max(r[1] - p[1], 0.0, p[1] - r[3]))


# ---- 판 ----

def costmap_of(run, kind=None) -> str:
    """명시 인자(kind)가 있으면 그것, 없으면 run_meta.txt 첫 줄의 code= · build=로. 모르면 "모름"."""
    if kind:
        return kind
    meta = Path(run) / "run_meta.txt"
    first = meta.read_text(encoding="utf-8", errors="replace").splitlines()[:1] if meta.exists() else []
    words = dict(w.split("=", 1) for w in (first[0].split() if first else []) if "=" in w)
    code, build = words.get("code", ""), words.get("build", "")
    for c, k in KNOWN_CODES.items():
        if code.startswith(c):
            return k
    for b, k in KNOWN_BUILDS.items():
        if build.rstrip("/").endswith(b):
            return k
    return "모름"


def window_gaps(seq, w, shelves):
    """clean_tuck 구간의 진열대 최소 틈을 결과 전(보낸 때 ~ 끝) · 결과 뒤(결과 ~ 다음 명령)로 나눠 잰다. 결과 뒤가 없으면 None."""
    before = span_gap(seq, w["sent_t"], w["end_t"], shelves)
    after = span_gap(seq, *w["after"], shelves) if w.get("after") else None
    return before, after


def scene_of(row) -> str:
    """(2) 장면이 생겼나: clean_tuck 구간(결과 전)의 최소 틈 자리가 SCENE_PLACE이고, 그때 로봇 중심에서 그 진열대까지
    실제 거리(유클리드)가 0.15 m 안인 명령이 있으면 생김. 최소 틈 셈은 원본처럼 축마다 0.15 m 상자 조건이지만
    장면 판정만 실제 거리로 본다(판 전 검토 뒤 고침). 거리는 반올림 전 값(centre_raw)으로 본다(1 cm 문턱의 gap_raw와 같음). 참 자세 표본이 없어 틈을 못 구한 구간이 있으면 "관측 못 함"."""
    if not row["tuck_cmds"]:
        return "clean_tuck 없음"
    gaps = [w.get("window_gap") for w in row["windows"]]
    if any(g and g.get("place") == SCENE_PLACE and g.get("gap_m") is not None
           and g.get("centre_raw", g.get("centre_to_shelf_m", 0.0)) <= sgm.NEAR_M + 1e-9 for g in gaps):
        return "장면 생김"
    return "관측 못 함" if any(g is None for g in gaps) else "clean_tuck 다른 자리"


def costmap_cell(run, robot, g, tr):
    """구간 최소 틈 순간(g)의 그 로봇 local · global costmap 칸(shelf_gap_moment와 같은 셈: tf 시각의 참 자세로 odom에 옮김)."""
    if not g:
        return None
    t = g["t"]
    pose = sgm.pose_at(tr[robot], t) or tuple(g["pose"])
    _, _, shelf_pt = sgm.closest_pair(gz.body(*pose), next(
        r for k, r in enumerate(gz.SITE.shelves) if g["place"].startswith(sgm.shelf_name(k, r))))
    ex = sgm.bag_extras(run / "bag", robot, t, sgm.sim_clock(run / "bag"))
    ob = ex["odom_base"]
    tf_truth = ob and sgm.pose_at(tr[robot], ob["t"])
    out = {"t": t, "topics": ex["topics"]}
    for k in ("local_costmap/costmap", "global_costmap/costmap"):
        grid = ex.get(k)
        out[k.split("/")[0]] = grid and {
            "t": grid["t"], "res": round(grid["res"], 4), "t_minus_grid_s": round(t - grid["t"], 2),
            "t_minus_tf_s": round(t - ob["t"], 3) if ob and grid["frame"].endswith("odom") else None,
            **sgm.costmap_cells(grid, shelf_pt, pose, ob and ob["pose"], tf_truth)}
    return out


def describe(run: Path, with_costmap=False, kind=None) -> dict:
    rec = gz.record(run / "fleet_record.jsonl")
    tr = gz.truth(run / "bag")
    shelves = gz.SITE.shelves
    end_t = max((s[-1][0] for s in tr.values() if s), default=0.0)
    windows = tuck_windows(rec, end_t)
    motion = {n: sample_motion(tr.get(n) or []) for n in {w["robot"] for w in windows}}
    spins = []
    for w in windows:
        seq = tr.get(w["robot"]) or []
        w["window_gap"], w["after_gap"] = window_gaps(seq, w, shelves)
        if with_costmap:
            w["cell"] = costmap_cell(run, w["robot"], w["window_gap"], tr)
        phases = [("결과 전", w["sent_t"], w["end_t"])] + ([("결과 뒤", *w["after"])] if w["after"] else [])
        for phase, a, b in phases:
            for s, e, wm in spin_spans(motion[w["robot"]], a, b):
                g = span_gap(seq, s, e, shelves) or {}
                spins.append({"goal_id": w["goal_id"], "robot": w["robot"], "sent_t": w["sent_t"], "phase": phase,
                              "start": round(s, 2), "end": round(e, 2), "len_s": round(e - s, 2),
                              "w_mean": round(wm, 3), **g})
    row = {"run": run.name, "path": str(run), "costmap": costmap_of(run, kind),
           "truth_samples": {n: len(tr.get(n) or []) for n in gz.ROBOTS},
           "tuck_cmds": len(windows), "windows": windows, "spins": spins}
    row["scene"] = scene_of(row)
    return row


def condition(rows):
    """(2) 조건: 좁은 틈 판의 결과 전 회전 구간 중 틈 < 0.01 m가 있거나, 같은 모서리 결과 전 회전 구간이 둘 이상."""
    spins = [s for r in rows if r["costmap"] == "좁은 틈" for s in r["spins"] if s["phase"] == "결과 전"]
    # 문턱은 반올림 전 값으로 본다(gap_raw가 없는 옛 json은 4자리 반올림 값)
    under = [s for s in spins if s.get("gap_m") is not None and s.get("gap_raw", s["gap_m"]) < UNDER_M]
    corners = Counter(s["place"] for s in spins if s.get("place", "").endswith("모서리"))
    repeats = {k: n for k, n in corners.items() if n >= 2}
    return {"hit": bool(under or repeats), "under_1cm": under, "corner_repeats": repeats}


# ---- 표 ----

def f4(v):
    return "-" if v is None else f"{v:.4f}"


def gap_at(g):
    return "-" if g is None else "{} ({} s, {})".format(f4(g["gap_m"]), g["t"], g["place"])


def cell_text(c):
    if not c:
        return "-"
    parts = []
    for k in ("local_costmap", "global_costmap"):
        g = c.get(k)
        if not g:
            continue
        age = f"격자 t-{g['t_minus_grid_s']} s" + (f", tf t-{g['t_minus_tf_s']} s" if g.get("t_minus_tf_s") is not None else "")
        val = f"{g['why']}, 못 읽음" if g.get("why") else f"{g['at_shelf_point']} · {g['at_robot_centre']}"
        parts.append(f"{k.split('_')[0]}({g['res']} m, {g['frame']} 틀, {age}) {val}")
    return "; ".join(parts) or "bag에 costmap 토픽 없음"


def tables(rows) -> str:
    out = ["## 판별 요약", "",
           "| 판 | costmap | 장면 | clean_tuck 명령 | 회전 구간(결과 전 / 결과 뒤) | 결과 전 회전 최소 틈 m · 자리 | clean_tuck 구간 전체 최소 틈 m · 자리 |",
           "|---|---|---|---|---|---|---|"]
    for r in rows:
        before = [s for s in r["spins"] if s["phase"] == "결과 전"]
        after = [s for s in r["spins"] if s["phase"] == "결과 뒤"]
        sb = min((s for s in before if s.get("gap_m") is not None), key=lambda s: s["gap_m"], default=None)
        wg = [w["window_gap"] for w in r["windows"] if w.get("window_gap") and w["window_gap"]["gap_m"] is not None]
        wb = min(wg, key=lambda g: g["gap_m"], default=None)
        out.append(f"| {r['run']} | {r['costmap']} | {r.get('scene') or scene_of(r)} | {r['tuck_cmds']} | {len(before)} / {len(after)} "
                   f"| {gap_at(sb)} | {gap_at(wb)} |")
    out += ["", "## clean_tuck 명령", "",
            "| 판 | 로봇 | goal · 보낸 시각 s | 끝(시각 s) | 결과 | 목표 (x, y, yaw) | 결과 전 최소 틈 m · 시각 · 자리 "
            "| 결과 뒤 구간 s | 결과 뒤 최소 틈 m · 시각 · 자리 | 그 순간 costmap 칸(진열대 점 · 로봇 중심) |",
            "|---|---|---|---|---|---|---|---|---|---|"]
    for r in rows:
        for w in r["windows"]:
            g = w.get("window_gap") or {}
            tgt = ", ".join("-" if v is None else f"{v:.3f}" for v in w["target"])
            res = "-" if w["ok"] is None else f"{'성공' if w['ok'] else '실패'} {w['reason'] or ''}".strip()
            aft = "-" if not w["after"] else f"{w['after'][0]:.2f} ~ {w['after'][1]:.2f}"
            ga = w.get("after_gap") or {}
            out.append(f"| {r['run']} | {w['robot']} | #{w['goal_id']} · {w['sent_t']:.2f} | {w['end']}({w['end_t']:.2f}) "
                       f"| {res} | ({tgt}) | {f4(g.get('gap_m'))} · {g.get('t', '-')} · {g.get('place', '-')} | {aft} "
                       f"| {f4(ga.get('gap_m'))} · {ga.get('t', '-')} · {ga.get('place', '-')} | {cell_text(w.get('cell'))} |")
    out += ["", "## 제자리 회전 구간", "",
            "| 판 | goal | 단계 | 시작 ~ 끝 s(길이) | 평균 w rad/s | 자리 | 최소 틈 m · 시각 s | 몸의 가까운 점(로봇 좌표 m) | 그때 참 자세 |",
            "|---|---|---|---|---|---|---|---|---|"]
    for r in rows:
        for s in r["spins"]:
            bp = s.get("body_point_local") or ["-", "-"]
            out.append(f"| {r['run']} | #{s['goal_id']} | {s['phase']} | {s['start']} ~ {s['end']}({s['len_s']}) "
                       f"| {s['w_mean']} | {s.get('place', '-')} | {f4(s.get('gap_m'))} · {s.get('t', '-')} "
                       f"| {s.get('body_part', '-')} ({bp[0]}, {bp[1]}) | {s.get('pose', '-')} |")
    places = Counter((r["costmap"], s["phase"], s.get("place", "-")) for r in rows for s in r["spins"])
    out += ["", "## 자리별 회전 구간 수", "", "| costmap | 단계 | 자리 | 구간 수 | 최소 틈 m |", "|---|---|---|---|---|"]
    for (cm, ph, pl), n in sorted(places.items()):
        gaps = [s["gap_m"] for r in rows if r["costmap"] == cm for s in r["spins"]
                if s["phase"] == ph and s.get("place", "-") == pl and s.get("gap_m") is not None]
        out.append(f"| {cm} | {ph} | {pl} | {n} | {f4(min(gaps)) if gaps else '-'} |")
    c = condition(rows)
    out += ["", "## (2) 조건", "",
            f"- 좁은 틈 판 결과 전 회전 구간 중 틈 < {UNDER_M} m: {len(c['under_1cm'])}개 "
            + ", ".join(f"{s['gap_m']} m({s['start']} ~ {s['end']} s, {s['place']})" for s in c["under_1cm"]),
            f"- 같은 모서리 결과 전 회전 구간 둘 이상: {c['corner_repeats'] or '없음'}",
            f"- 판정: {'해당' if c['hit'] else '해당 없음'}"]
    return "\n".join(out) + "\n"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="+", type=Path, help="판 폴더, 또는 앞서 --json으로 낸 json")
    ap.add_argument("--md", type=Path)
    ap.add_argument("--json", type=Path)
    ap.add_argument("--costmap", action="store_true", help="clean_tuck 구간 최소 틈 순간의 costmap 칸도 bag에서 읽는다")
    ap.add_argument("--kind", choices=("좁은 틈", "옛"), help="costmap 종류를 직접 준다(없으면 run_meta.txt 빌드 기록, 모르면 모름)")
    a = ap.parse_args()
    rows = []
    for run in a.runs:
        rows += json.loads(run.read_text(encoding="utf-8")) if run.suffix == ".json" else [describe(run, a.costmap, a.kind)]
    for row, label in zip(rows, sgm.run_labels([row["path"] for row in rows])):
        row["run"] = label
    text = tables(rows)
    print(text)
    if a.md:
        a.md.write_text(text, encoding="utf-8")
    if a.json:
        a.json.write_text(json.dumps(rows, ensure_ascii=False, indent=1), encoding="utf-8")


if __name__ == "__main__":
    main()
