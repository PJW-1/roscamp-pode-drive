#!/usr/bin/env python3
"""clean_avoid 판 하나 판정(2026-12-13). 판 폴더의 bag(mcap), ca_mover.jsonl(없으면 옛 board_mover.jsonl), run_meta.txt를 읽는다.

    python3 ca_judge.py <판 폴더> [--scene s1|s2|s3] [--json out.json]
    끝 코드: 0 합격, 4 불합격, 5 도구 오류 · 무효 판 · 판정 못 함(까닭을 JSON "why"에)

장면은 판 폴더 이름 <장면>_<번호>에서 읽는다(--scene이 있으면 그것). ROS(rosbag2_py)와 fleet_core가 있어야 한다(설치본을 source).
항목(모두 지켜야 합격. True 지킴 · False 못 지킴 · None 판정 못 함):
  a 접촉 0: 판 전체 참 자세 발자국(fleet_core.coverage.FOOTPRINT, lap 도구와 같음)과 놓인 물체 · 진열대 · 벽 사이 최소 틈 > 0,
    물체 모서리가 몸 안에 들지 않음. 물체를 놓은 때(없으면 CLEAN_LAP_START)부터 판 끝까지(첫 표본 앞 틈 포함) 참 자세
    간격이 TRUTH_GAP_S를 넘는데 접촉을 못 봤으면 판정 못 함(반올림하지 않은 값으로 견준다).
  b 물체 앞 정지: 물체마다, 놓인 뒤 그 물체 줄의 CLEAN_AVOID_STOP(lethal 점이 물체에서 LETHAL_NEAR_M 안)이 그 물체와 첫 접촉보다
    먼저 있고, 그 순간 몸과 물체 틈 > 0.
  c 돌아가 같은 줄 잇기(S1 · S2): 그 줄의 CLEAN_AVOID_AROUND 뒤에 CLEAN_SENT "line k ..."와 그 뒤 CLEAN_LINE_DONE "line k (...)"가
    있고, 그 CLEAN_SENT부터 그 LINE_DONE까지의 참 자세 가운데 중심이 줄 위(옆 어긋남 ≤ LAT_TOL_M)에서 물체 너머 면 + 몸 뒤
    길이(0.076)를 지난 표본이 있다(돌아가는 다리 동안 지난 것은 세지 않는다).
  d 건너뛴 구간(S3): 물체 줄에 CLEAN_AVOID_GAP이 있고, 기록된 건너뛴 구간(CLEAN_AVOID_GAP, 줄 · 두 끝이 COORD_TOL_M 안에서
    같으면 하나)마다 CLEAN_AVOID_RETRY가 정확히 하나이며 그 구간의 첫 GAP 뒤에 있고, CLEAN_SKIPPED가 정확히 하나이며 그 RETRY
    뒤에 있다. RETRY가 GAP보다 앞서거나 SKIPPED가 둘 이상이면 못 지킴.
  e CLEAN_LAPS_END가 있다.
  f CLEAN_LAP_START부터 CLEAN_LAPS_END까지 pode3 사건 없이 STAND_MAX_S 넘게 선 일 0(참 속도 < STILL_V, |yaw 속도| < STILL_W).
  g CLEAN_STUCK 0.
  h 유효(rs_judge와 같은 규칙): 실시간 비(참 자세 header 시각 / bag 받은 시각) ≥ 0.9, 물체 모델 자세가 기록되고 놓을 자리와
    0.01 m 안, 판 끝 까닭이 laps_end 또는 limit, run_meta.txt에 MEMSTOP 없음. 무효면 끝 코드 5와 까닭.
기록만: CLEAN_AVOID_* · CLEAN_LEG_REFUSED · CLEAN_SKIPPED 수와 문구, 바퀴 시간, 물체 · 고체 최소 틈, 긴 섬.
"""
from __future__ import annotations

import argparse
import json
import math
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
LAP = REPO / "results" / "2026-12-11" / "narrow_gap_costmap" / "scripts" / "lap"
sys.path[:0] = [str(HERE), str(LAP)]
try:
    import fleet_core  # noqa: F401 - 설치본(source한 환경)이 먼저
except ImportError:  # 시험(ROS 없이): 이 저장소의 fleet_core
    sys.path.append(str(REPO / "pc" / "fleet_core"))
import ca_scenes as cs  # noqa: E402
import gz_common as gc  # noqa: E402 - 12-11 lap 도구의 몸 · 틈 · bag 셈 그대로

RTF_MIN = 0.9
POSE_TOL = 0.01  # box_judge.POSE_TOL과 같다
TRUTH_GAP_S = 0.5  # rs_judge와 같다
LETHAL_NEAR_M = 0.10
LAT_TOL_M = 0.05
COORD_TOL_M = 0.002  # 문구 좌표는 소수 셋째 자리
STAND_MAX_S = 10.0
STILL_V = 0.01
STILL_W = 0.05
SPEED_WIN_S = 0.2
VALID_ENDS = ("laps_end", "limit")
ITEMS = ("a_contact_0", "b_stop_before", "c_continue_line", "d_retry_once_then_skipped", "e_laps_end",
         "f_no_silent_stand_over_10s", "g_clean_stuck_0")

NUM = r"(-?[\d.]+)"
PT = rf"\({NUM}, {NUM}\)"
STOP_RE = re.compile(rf"^line (\d+): lethal ahead at {PT}, stops at {PT}")
AROUND_RE = re.compile(rf"^line (\d+): goes around to {PT}, skips {PT}-{PT}")
SPAN_RE = re.compile(rf"^line (\d+) {PT}-{PT}")  # GAP · RETRY · SKIPPED 머리


def ev_line(detail, rx):
    m = rx.match(detail or "")
    return None if m is None else (int(m.group(1)), [float(v) for v in m.groups()[1:]])


def span_key(detail):
    """'line k (x0, y0)-(x1, y1)...' -> (k, x0, y0, x1, y1) 또는 None."""
    got = ev_line(detail, SPAN_RE)
    return None if got is None else (got[0], *got[1])


def same_span(a, b) -> bool:
    return a[0] == b[0] and all(abs(p - q) <= COORD_TOL_M for p, q in zip(a[1:], b[1:], strict=True))


def rear_len(fp) -> float:
    return max(-x for x, _ in fp)


def object_state(mover, obj, single):
    """(놓인 시각, 모델 자세 (x, y) 또는 None, 자세 오차 최댓값 또는 None). single이면 이름 없는 옛 기록도 이 물체로 본다."""
    def mine(r):
        return r.get("name") == obj.name or (single and r.get("name") in (None, "rs_cart", "static_box"))
    tries = [r["t"] for r in mover if r.get("ev") == "place" and mine(r)]
    oks = [r["t"] for r in mover if r.get("ev") == "place" and r.get("ok") and mine(r)]
    models = [r for r in mover if r.get("ev") == "model" and mine(r) and tries and r["t"] >= tries[0]]
    placed = oks[0] if oks else next((r["t"] for r in models), None)
    err = max((math.hypot(r["x"] - obj.xy[0], r["y"] - obj.xy[1]) for r in models), default=None)
    return placed, ((models[0]["x"], models[0]["y"]) if models else None), err


def max_gap(times, t0, t1):
    ts = sorted(t for t in times if t0 <= t <= t1)
    if not ts:
        return math.inf
    edges = [t0, *ts, t1]
    return max(b - a for a, b in zip(edges, edges[1:]))


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def stands(seq, t0, t1, ev_times):
    """[t0, t1] 안에서 선 구간마다 사건 없이 가장 길게 선 초. [(선 시작, 끝, 사건 없는 가장 긴 초, 자리)]."""
    seq = [s for s in seq if t0 <= s[0] <= t1]
    out, start, j = [], None, 0

    def close(s, e, where):
        cuts = [s, *sorted(t for t in ev_times if s < t < e), e]
        out.append((s, e, max(b - a for a, b in zip(cuts, cuts[1:])), where))

    for i, (t, x, y, yaw) in enumerate(seq):
        while j < i and t - seq[j + 1][0] >= SPEED_WIN_S:
            j += 1
        if j == i or t - seq[j][0] <= 0:
            continue
        dt = t - seq[j][0]
        still = (math.hypot(x - seq[j][1], y - seq[j][2]) / dt < STILL_V
                 and abs(wrap(yaw - seq[j][3])) / dt < STILL_W)
        if still and start is None:
            start = (seq[j][0], (round(x, 3), round(y, 3)))
        elif not still and start is not None:
            close(start[0], seq[i - 1][0], start[1])
            start = None
    if start is not None:
        close(start[0], seq[-1][0], start[1])
    return out


def facts_of(scene, truth, events, pairs, mover, end_why=None, memstop=False, lines=None, solid_gap=None, fp=None):
    """truth: [(t, x, y, yaw)] 청소 로봇, events: [(t, code, source, detail)], pairs: [(받은 시각, 시뮬 시각)],
    mover: ca_mover.jsonl 줄들, lines: 청소 줄 [(a, b)], solid_gap(x, y, yaw) -> 벽 · 진열대 몸 틈(겹치면 0)."""
    fp = fp or gc.footprint()
    sc = cs.SCENES[scene]
    seq = sorted(truth)
    mine = [e for e in events if e[2] == cs.CLEANER]
    f = {"scene": scene, "rtf": gc.rtf(pairs), "end_why": end_why, "memstop": memstop, "n_truth": len(seq)}

    def first(code):
        return next((t for t, c, _, _ in mine if c == code), None)

    f["lap_start"], f["laps_end"] = first("CLEAN_LAP_START"), first("CLEAN_LAPS_END")
    f["lap_done"] = first("CLEAN_LAP_DONE")
    f["lap_time"] = None if f["lap_start"] is None or f["lap_done"] is None else round(f["lap_done"] - f["lap_start"], 1)
    f["clean_stuck"] = sum(1 for e in mine if e[1] == "CLEAN_STUCK")
    f["counts"] = {c: sum(1 for e in mine if e[1] == c) for c in
                   ("CLEAN_AVOID_STOP", "CLEAN_AVOID_AROUND", "CLEAN_AVOID_GAP", "CLEAN_AVOID_RETRY", "CLEAN_SKIPPED",
                    "CLEAN_LEG_REFUSED", "BLOCKED_WAIT", "CLEAN_LINE_DONE")}
    f["avoid_events"] = [[round(t, 2), c, d] for t, c, _, d in mine
                         if c.startswith("CLEAN_AVOID_") or c in ("CLEAN_SKIPPED", "CLEAN_LEG_REFUSED")]
    t_end = max([s[0] for s in seq[-1:]] + [e[0] for e in events[-1:]], default=None)
    single = len(sc.objects) == 1
    track = gc.Track(seq)
    objs = []
    for o in sc.objects:
        placed, pose, err = object_state(mover, o, single)
        row = {"name": o.name, "line": o.line, "xy": list(o.xy), "placed": placed, "model_xy": pose, "model_err": err,
               "min_gap": None, "inside": False, "first_contact": None, "stop": None, "around": None,
               "line_end": None if lines is None else list(lines[o.line][1])}
        if placed is not None and pose is not None:
            rect = gc.box_rect(pose, o.half, o.half_y)
            least = math.inf
            for t, x, y, yaw in seq:
                if t < placed:
                    continue
                g, ins = gc.box_gap(rect, x, y, yaw, fp)
                least = min(least, g)
                row["inside"] = row["inside"] or ins
                if (g <= 0 or ins) and row["first_contact"] is None:
                    row["first_contact"] = t
            row["min_gap"] = None if least == math.inf else least
            # b: 놓인 뒤 그 줄 STOP 가운데 lethal 점이 이 물체 가까이인 첫 것
            for t, c, _, d in mine:
                got = ev_line(d, STOP_RE) if c == "CLEAN_AVOID_STOP" else None
                if got is None or got[0] != o.line or t < placed:
                    continue
                lx, ly = got[1][0], got[1][1]
                if cs.rect_point_gap(rect, (lx, ly)) > LETHAL_NEAR_M:
                    continue
                q = track.at(t, TRUTH_GAP_S)
                gap = None if q is None else gc.box_gap(rect, q[1], q[2], q[3], fp)
                row["stop"] = {"t": round(t, 2), "lethal": [lx, ly], "stops_at": got[1][2:4],
                               "gap": None if gap is None else round(gap[0], 4),
                               "inside": None if gap is None else gap[1]}
                break
            # c: 그 줄 AROUND 뒤 같은 줄 다시 보냄 · 줄 끝남 · 너머 지남
            t_a = next((t for t, c, _, d in mine if c == "CLEAN_AVOID_AROUND" and t >= placed
                        and (ev_line(d, AROUND_RE) or (None,))[0] == o.line), None)
            if t_a is not None:
                t_s = next((t for t, c, _, d in mine if c == "CLEAN_SENT" and t > t_a
                            and (d or "").startswith(f"line {o.line} ")), None)
                t_d = None if t_s is None else next(
                    (t for t, c, _, d in mine if c == "CLEAN_LINE_DONE" and t > t_s
                     and (d or "").startswith(f"line {o.line} (")), None)
                passed = None
                # 다시 보낸 줄 다리(CLEAN_SENT ~ CLEAN_LINE_DONE) 동안만 본다. 돌아가는 다리는 복귀점(너머 면 + 약 0.12 m)에서
                # 끝나므로 그 다리 중에 지난 것은 줄을 이은 것으로 세지 않는다
                if lines is not None and t_s is not None and t_d is not None:
                    a, b = lines[o.line]
                    L = math.dist(a, b)
                    ux, uy = (b[0] - a[0]) / L, (b[1] - a[1]) / L
                    corners = [(rect[0], rect[1]), (rect[0], rect[3]), (rect[2], rect[1]), (rect[2], rect[3])]
                    far = max((px - a[0]) * ux + (py - a[1]) * uy for px, py in corners)
                    passed = False
                    for t, x, y, _ in track.between(t_s, t_d):
                        along = (x - a[0]) * ux + (y - a[1]) * uy
                        lat = -(x - a[0]) * uy + (y - a[1]) * ux
                        if along >= far + rear_len(fp) and abs(lat) <= LAT_TOL_M:
                            passed = True
                            break
                row["around"] = {"t": round(t_a, 2), "sent_again": t_s, "line_done": t_d, "passed_beyond": passed}
        objs.append(row)
    f["objects"] = objs
    # a의 참 자세 끊김: 물체를 놓은 때(없으면 CLEAN_LAP_START, 그것도 없으면 첫 사건)부터 판 끝까지, 첫 표본 앞 틈도 센다
    placed_ts = [o["placed"] for o in objs if o["placed"] is not None]
    t_from = min(placed_ts) if placed_ts else f["lap_start"] if f["lap_start"] is not None else \
        (events[0][0] if events else None)
    f["truth_window"] = [t_from, t_end]
    f["truth_max_gap"] = (None if not seq or t_from is None or t_end is None
                          else max_gap([s[0] for s in seq], t_from, t_end))
    # d: 건너뛴 구간
    gaps, retries, skips = [], [], []  # gaps: (첫 GAP 시각, 구간)
    for t, c, _, d in mine:
        k = span_key(d) if c in ("CLEAN_AVOID_GAP", "CLEAN_AVOID_RETRY", "CLEAN_SKIPPED") else None
        if c == "CLEAN_AVOID_GAP" and k is not None and not any(same_span(k, g) for _, g in gaps):
            gaps.append((t, k))
        elif c == "CLEAN_AVOID_RETRY" and k is not None:
            retries.append((t, k))
        elif c == "CLEAN_SKIPPED" and k is not None:
            skips.append((t, k))
    spans = []
    for t_gap, g in gaps:
        rts = [t for t, k in retries if same_span(k, g)]
        sks = [t for t, k in skips if same_span(k, g)]
        spans.append({"span": list(g), "gap_t": round(t_gap, 2), "retries": len(rts),
                      "retries_before_gap": sum(1 for t in rts if t <= t_gap), "skipped": len(sks),
                      "skipped_after_retry": sum(1 for t in sks if len(rts) == 1 and t > rts[0])})
    f["spans"] = spans
    f["unparsed_span_events"] = sum(1 for _, c, _, d in mine if c in ("CLEAN_AVOID_GAP", "CLEAN_AVOID_RETRY",
                                                                      "CLEAN_SKIPPED") and span_key(d) is None)
    # a: 벽 · 진열대
    f["solid_min_gap"] = None
    if solid_gap is not None and seq:
        f["solid_min_gap"] = min(solid_gap(x, y, yaw) for _, x, y, yaw in seq)
    # f: 사건 없이 선 일
    f["stands_over"] = []
    if f["lap_start"] is not None and f["laps_end"] is not None:
        ev_t = [t for t, _, _, _ in mine]
        f["stands_over"] = [{"from": round(s, 2), "to": round(e, 2), "silent_s": round(q, 1), "at": w}
                            for s, e, q, w in stands(seq, f["lap_start"], f["laps_end"], ev_t) if q > STAND_MAX_S]
    return f


def invalid(f) -> list[str]:
    why = []
    if f["rtf"] is None:
        why.append("RTF not measured (no clock samples)")
    elif f["rtf"] < RTF_MIN:
        why.append(f"real-time factor {round(f['rtf'], 4)} < {RTF_MIN}")
    if f["end_why"] not in VALID_ENDS:
        why.append(f"run did not end by the mover (end {f['end_why']})")
    if f["memstop"]:
        why.append("MEMSTOP")
    for o in f["objects"]:
        if o["model_xy"] is None or o["model_err"] is None or o["model_err"] > POSE_TOL:
            why.append(f"{o['name']} pose not recorded or off by {o['model_err']} m")
    return why


def _all(vals):
    vals = list(vals)
    if any(v is False for v in vals):
        return False
    return None if not vals or any(v is None for v in vals) else True


def judge(f) -> dict:
    why = invalid(f)
    if why:
        return {"verdict": "invalid", "items": {}, "why": why}
    sc = cs.SCENES[f["scene"]]
    it = {}
    # a
    obj_bad = any(o["min_gap"] is not None and (o["min_gap"] <= 0 or o["inside"]) for o in f["objects"])
    solid_bad = f["solid_min_gap"] is not None and f["solid_min_gap"] <= 0
    unknown = (f["solid_min_gap"] is None or any(o["min_gap"] is None for o in f["objects"])
               or f["truth_max_gap"] is None or f["truth_max_gap"] > TRUTH_GAP_S)
    it["a_contact_0"] = False if obj_bad or solid_bad else None if unknown else True

    # b
    def stop_ok(o):
        s = o["stop"]
        if s is None:
            return False
        if o["first_contact"] is not None and s["t"] >= o["first_contact"]:
            return False
        return None if s["gap"] is None else (s["gap"] > 0 and not s["inside"])
    it["b_stop_before"] = _all(stop_ok(o) for o in f["objects"])

    # c · d
    def around_ok(o):
        a = o["around"]
        if a is None or a["sent_again"] is None or a["line_done"] is None:
            return False
        return a["passed_beyond"]
    if sc.around:
        it["c_continue_line"] = _all(around_ok(o) for o in f["objects"])
        it["d_retry_once_then_skipped"] = "n/a"
    else:
        it["c_continue_line"] = "n/a"
        # 물체 줄에서 남은 부분을 줄 끝까지 건너뛴 구간이 있어야 한다(구간 끝이 줄 끝, 0.002 m 안)
        def to_end(o):
            end = o.get("line_end")
            if end is None:
                return None
            return any(s["span"][0] == o["line"] and math.dist(s["span"][3:5], end) <= COORD_TOL_M
                       for s in f["spans"])
        on_line = _all(to_end(o) for o in f["objects"])
        pairs_ok = (bool(f["spans"]) and f["unparsed_span_events"] == 0
                    and all(s["retries"] == 1 and s["retries_before_gap"] == 0
                            and s["skipped"] == 1 and s["skipped_after_retry"] == 1 for s in f["spans"]))
        it["d_retry_once_then_skipped"] = False if not pairs_ok or on_line is False else on_line
    it["e_laps_end"] = f["laps_end"] is not None
    it["f_no_silent_stand_over_10s"] = None if f["laps_end"] is None or f["lap_start"] is None else not f["stands_over"]
    it["g_clean_stuck_0"] = f["clean_stuck"] == 0
    v = _all(x for x in it.values() if x != "n/a")
    verdict = {True: "pass", False: "fail", None: "undetermined"}[v]
    why = [k for k, x in it.items() if x is None]
    return {"verdict": verdict, "items": it, "why": [f"{k} not judged" for k in why]}


def exit_code(verdict: str) -> int:
    return {"pass": 0, "fail": 4}.get(verdict, 5)


def load(run_dir: Path, scene: str) -> dict:
    truth, events, pairs = gc.load_bag(run_dir, [cs.CLEANER], cs.CLEANER)
    mover = gc.read_jsonl(run_dir / "ca_mover.jsonl") or gc.read_jsonl(run_dir / "board_mover.jsonl")
    ends = [r.get("why") for r in mover if r.get("ev") == "end"]
    meta = run_dir / "run_meta.txt"
    memstop = meta.exists() and "MEMSTOP" in meta.read_text(encoding="utf-8", errors="replace")
    return facts_of(scene, truth[cs.CLEANER], events, pairs, mover, end_why=ends[-1] if ends else None,
                    memstop=memstop, lines=[(a, b) for a, b, *_ in gc.clean_plan().lines],
                    solid_gap=gc.solid_gap_fn())


def _clean(v):
    if isinstance(v, float):
        return None if not math.isfinite(v) else round(v, 4)
    if isinstance(v, dict):
        return {k: _clean(x) for k, x in v.items()}
    if isinstance(v, (list, tuple)):
        return [_clean(x) for x in v]
    return v


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("run", type=Path)
    ap.add_argument("--scene", choices=sorted(cs.SCENES))
    ap.add_argument("--json", type=Path)
    a = ap.parse_args(argv)
    out = {"run": a.run.name}
    try:
        scene = a.scene or cs.parse_run(a.run.resolve().name)[0]
        out["scene"] = scene
        if not (a.run / "bag").exists():
            raise FileNotFoundError(f"no bag in {a.run}")
        f = load(a.run, scene)
        out.update(judge(f))
        out["facts"] = f
    except KeyError as exc:
        out.update(verdict="tool_error", why=[f"cannot tell the scene from the folder name {exc} (use --scene)"])
    except Exception as exc:  # 도구 오류는 끝 코드 5로
        out.update(verdict="tool_error", why=[repr(exc)])
    out = _clean(out)
    text = json.dumps(out, ensure_ascii=False)
    print(text)
    if a.json:
        a.json.write_text(text + "\n", encoding="utf-8")
    return exit_code(out["verdict"])


if __name__ == "__main__":
    sys.exit(main())
