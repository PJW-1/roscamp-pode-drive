"""MPPI v2 시뮬 판의 멈춤 원인 기록(판 JSON과 칸 bag을 읽기만 한다).
  python3 v2_cause.py --root <원자료>/sim --cells V4s_two [칸...] --out <폴더>
- 명령 출처: 제자리 회전 명령(v == 0, |w| >= 0.02)을 shim(label rot) · MPPI(label mppi)로 센다. 한 주기 끼어듦 =
  길이 1인 rot 조각 가운데 앞뒤 명령이 mppi인 것. compute가 없는 controller(RPP)는 해당 없음.
- shim 각도: kept 항목마다 |shim_angle(길, 도착 + 0.05 s 참값 자세)|. goal 0.05 m 안은 뺀다.
- keeper 판단: bag의 /pode1/plan_keep/decision(JSON 문자열)을 판 시각 구간으로 나눈다. bag 시각은 시뮬 시각이면
  t_start ~ t_end, 벽시계(epoch)면 wall_t0 ~ wall_t1로 나눈다. 토픽이 없거나 bag을 못 읽으면 기록 없음.
결과: <out>/cause.md · cause.json.
"""
from __future__ import annotations

import argparse
import bisect
import collections
import json
import math
import statistics
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[3]
sys.path.insert(0, str(REPO / "tools" / "nav_bench"))
from shim_metrics import episodes, label_cmds, pose_at, shim_angle  # noqa: E402

SPOT_W = 0.02
ARRIVE_DT = 0.05
GOAL_TOL = 0.05
ENGAGE = 0.25
RELEASE = 0.3925
RELEASE_A3D = 0.15
RELEASE_A3E = 0.20  # A3e · A3f(11.6절)
BANDS = (0.15, RELEASE_A3E, ENGAGE, RELEASE)
BAND_KEYS = ("le_0.15", "0.15_0.20", "0.20_0.25", "0.25_0.3925", "gt_0.3925")
LANE_X = (0.6, 1.6)
LANE_Y = 0.364
DECISION = "/pode1/plan_keep/decision"
EPOCH_MIN_S = 1e9
NONE = "기록 없음"
NA = "해당 없음"


# ---- 명령 출처 ----
def cmd_sources(rec) -> dict | None:
    """compute가 없으면 None."""
    compute_t = sorted(c[0] for c in rec.get("compute", []) if c[1] == rec["controller"])
    if not compute_t:
        return None
    cmd = rec["cmd"]
    labels = label_cmds(cmd, compute_t)
    spot = [i for i, (_, v, w) in enumerate(cmd) if v == 0.0 and abs(w) >= SPOT_W]
    eps = episodes(cmd, labels)
    single = [(i, j) for i, j in eps if i == j]
    inter = sum(1 for i, _ in single
                if 0 < i < len(cmd) - 1 and labels[i - 1] == "mppi" and labels[i + 1] == "mppi")
    return {"spot_shim": sum(1 for i in spot if labels[i] == "rot"),
            "spot_mppi": sum(1 for i in spot if labels[i] == "mppi"),
            "rot_eps": len(eps), "rot_single": len(single), "interject": inter,
            "labels": dict(collections.Counter(labels))}


# ---- shim 각도 ----
def band_of(a: float) -> str:
    for edge, key in zip(BANDS, BAND_KEYS, strict=False):
        if a <= edge:
            return key
    return BAND_KEYS[-1]


def shim_angles(rec, t0=None, t1=None) -> list[float]:
    goal = (rec["goal"]["x"], rec["goal"]["y"])
    out = []
    for t, path in rec.get("kept", []):
        if not path or (t0 is not None and t < t0) or (t1 is not None and t > t1):
            continue
        pose = pose_at(rec["truth"], t + ARRIVE_DT)
        if math.hypot(goal[0] - pose[0], goal[1] - pose[1]) < GOAL_TOL:
            continue
        out.append(abs(shim_angle(path, pose)))
    return out


def band_counts(angles) -> dict:
    c = {k: 0 for k in BAND_KEYS}
    for a in angles:
        c[band_of(a)] += 1
    return c


# ---- 통로 ----
def lane(path) -> str | None:
    ys = [p[1] for p in path if LANE_X[0] < p[0] < LANE_X[1]]
    if not ys:
        return None
    return "남쪽" if min(ys) < LANE_Y else "가운데"


# ---- keeper 판단 ----
def parse_decisions(msgs) -> list[tuple[float, dict]]:
    """msgs = [(시각 s, JSON 문자열)]. 못 읽는 문자열은 verdict '?'."""
    out = []
    for t, s in msgs:
        try:
            d = json.loads(s)
            if not isinstance(d, dict):
                raise ValueError
        except ValueError:
            d = {"verdict": "?"}
        out.append((t, d))
    return sorted(out, key=lambda x: x[0])


def bag_topics(bag_dir: Path) -> set[str] | None:
    meta = bag_dir / "metadata.yaml"
    if not meta.is_file():
        return None
    names = set()
    for line in meta.read_text().splitlines():
        s = line.strip()
        if s.startswith("name: "):
            names.add(s[len("name: "):].strip())
    return names


def _import_bag():
    try:
        import rosbag2_py  # noqa: F401
    except ImportError:
        sys.path.append("/opt/ros/jazzy/lib/python3.12/site-packages")
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from std_msgs.msg import String
    return rosbag2_py, deserialize_message, String


def read_bag_decisions(bag_dir: Path) -> list[tuple[float, str]] | None:
    """토픽이 없거나 못 읽으면 None."""
    topics = bag_topics(bag_dir)
    if not topics or DECISION not in topics:
        return None
    try:
        rb, deser, String = _import_bag()
        r = rb.SequentialReader()
        r.open(rb.StorageOptions(uri=str(bag_dir), storage_id="mcap"), rb.ConverterOptions("", ""))
        r.set_filter(rb.StorageFilter(topics=[DECISION]))
        out = []
        while r.has_next():
            _, data, ts = r.read_next()
            out.append((ts / 1e9, deser(data, String).data))
        return out
    except Exception as e:  # noqa: BLE001
        print(f"bag 못 읽음 {bag_dir}: {e}", file=sys.stderr)
        return None


def leg_window(rec, decs) -> tuple[float, float]:
    """bag 시각이 epoch면 벽시계 구간, 아니면 시뮬 구간."""
    if decs and decs[0][0] > EPOCH_MIN_S:
        return rec["wall_t0"], rec["wall_t1"]
    return rec["t_start"], rec["t_end"]


def split_decisions(decs, t0, t1) -> list[tuple[float, dict]]:
    return [(t, d) for t, d in decs if t0 <= t <= t1]


def _path_at(entries, t, before: bool):
    ts = [e[0] for e in entries]
    if before:
        i = bisect.bisect_left(ts, t) - 1
        return entries[i][1] if i >= 0 else None
    i = bisect.bisect_left(ts, t)
    return entries[i][1] if i < len(entries) else None


def keeper_leg(decs, kept=(), plans=()) -> dict:
    """decs = 한 판의 [(t, 판단)]. kept/plans = [(t, 길)]: 통로 바뀜을 길 바꿈 앞뒤 길로 가른다."""
    reasons = collections.Counter()
    other = collections.Counter()
    verdicts = collections.Counter(d.get("verdict", "?") for _, d in decs)
    switch = lane_switch = 0
    kept, plans = list(kept), list(plans)
    for k, (t, d) in enumerate(decs):
        v = d.get("verdict", "?")
        if k == 0 or not d.get("took_new") or v == "same":
            continue
        switch += 1
        prev = decs[k - 1][1].get("verdict")
        if v == "blocked":
            reasons["막힘"] += 1
        elif v == "fresh" and d.get("why") == "no_kept" and prev == "abort":  # 앞 계획 요청 실패만(error는 그 밖)
            reasons["지킨 길 지움"] += 1
        else:
            reasons["그 밖"] += 1
            why = d.get("why")
            other[f"{v}/{why}" if why else v] += 1
        old = _path_at(kept, t, before=True)
        new = _path_at(kept, t, before=False) or _path_at(plans, t, before=False)
        lo, ln = (lane(old) if old else None), (lane(new) if new else None)
        if lo and ln and lo != ln:
            lane_switch += 1
    return {"decisions": len(decs), "switch": switch, "blocked": reasons["막힘"],
            "cleared": reasons["지킨 길 지움"], "other": reasons["그 밖"], "other_detail": dict(other),
            "lane_switch": lane_switch, "abort": verdicts.get("abort", 0), "verdicts": dict(verdicts)}


# ---- 판 하나 ----
def leg_row(rec, cell, decs) -> dict:
    """decs = 칸 bag의 [(t, 판단)] 또는 None(기록 없음)."""
    src = cmd_sources(rec)
    ang = shim_angles(rec)
    row = {"cell": cell, "scenario": rec.get("scenario"), "controller": rec["controller"],
           "repeat": rec.get("repeat"), "status": rec.get("status"),
           "dur_s": round(rec["t_end"] - rec["t_start"], 2), "src": src,
           "shim_n": len(ang), "bands": band_counts(ang),
           "shim_med": round(statistics.median(ang), 3) if ang else None, "angles": ang}
    if decs is None:
        row["keeper"] = None
    else:
        t0, t1 = leg_window(rec, decs)
        row["keeper"] = keeper_leg(split_decisions(decs, t0, t1), rec.get("kept", []), rec.get("plans", []))
    return row


def sum_rows(rows) -> dict:
    """controller별 합."""
    out = {}
    for ctl in sorted({r["controller"] for r in rows}):
        rs = [r for r in rows if r["controller"] == ctl]
        ang = [a for r in rs for a in r["angles"]]
        srcs = [r["src"] for r in rs if r["src"]]
        keeps = [r["keeper"] for r in rs if r["keeper"] is not None]
        s = {"legs": len(rs), "dur_s": round(sum(r["dur_s"] for r in rs), 1),
             "src": ({k: sum(x[k] for x in srcs) for k in ("spot_shim", "spot_mppi", "rot_eps",
                                                         "rot_single", "interject")} if srcs else None),
             "shim_n": len(ang), "bands": band_counts(ang),
             "shim_med": round(statistics.median(ang), 3) if ang else None, "keeper": None}
        if keeps:
            kk = {k: sum(x[k] for x in keeps) for k in ("decisions", "switch", "blocked", "cleared",
                                                         "other", "lane_switch", "abort")}
            det = collections.Counter()
            for x in keeps:
                det.update(x["other_detail"])
            kk["other_detail"] = dict(det)
            s["keeper"] = kk
        out[ctl] = s
    return out


# ---- 표 ----
def _src_cells(src):
    if src is None:
        return [NA] * 3
    return [str(src["spot_shim"]), str(src["spot_mppi"]), f"{src['interject']} ({src['rot_single']}/{src['rot_eps']})"]


def _band_cells(b):
    return [str(b[k]) for k in BAND_KEYS]


def _keep_cells(k):
    if k is None:
        return [NONE] + [""] * 5
    det = ", ".join(f"{a} {n}" for a, n in sorted(k["other_detail"].items())) or "-"
    return [f"{k['switch']}/{k['decisions']}", str(k["blocked"]), str(k["cleared"]),
            f"{k['other']} ({det})", str(k["lane_switch"]), str(k["abort"])]


HEAD_SRC = ["shim 회전", "MPPI 회전", "한 주기 끼어듦 (길이1/조각)"]
HEAD_BAND = ["각도 n", "≤0.15", "0.15~0.20", "0.20~0.25", "0.25~0.3925", ">0.3925", "가운데값"]
HEAD_KEEP = ["길 바꿈/판단", "막힘", "지킨 길 지움", "그 밖 (verdict/why)", "통로 바뀜", "abort"]


def _table(head, rows) -> list[str]:
    return ["| " + " | ".join(head) + " |", "|" + "---|" * len(head)] + ["| " + " | ".join(r) + " |" for r in rows]


def render(cells: dict) -> str:
    out = ["# MPPI v2 멈춤 원인 기록", "",
           f"- 제자리 회전 명령 = v == 0, |w| >= {SPOT_W}. shim = label rot, MPPI = label mppi. "
           "한 주기 끼어듦 = 길이 1 rot 조각 가운데 앞뒤가 mppi인 것. compute 없는 controller는 해당 없음.",
           f"- shim 각도 = kept 항목마다 |shim_angle(길, 도착 + {ARRIVE_DT} s 참값 자세)|, goal {GOAL_TOL} m 안 뺌. "
           f"걸림 {ENGAGE}, 풀림 {RELEASE} (controller 이름에 A3_d가 있으면 {RELEASE_A3D}, A3_e가 있으면 {RELEASE_A3E}).",
           "- 길 바꿈 = took_new 참, verdict != same, 판 첫 판단 아님. 지킨 길 지움 = fresh/no_kept이고 바로 앞 판단이 "
           f"abort(planner_down · rejected · planner_failed). 통로 = 0.6 < x < 1.6 점의 최소 y < {LANE_Y}이면 남쪽, 아니면 가운데.", ""]
    for cell, c in cells.items():
        out += [f"## {cell}", ""]
        if c["keeper_note"]:
            out += [f"- keeper 판단: {c['keeper_note']}", ""]
        for tag, rel in (("A3_d", RELEASE_A3D), ("A3_e", RELEASE_A3E)):
            hit = [ctl for ctl in c["sum"] if tag in ctl]
            if hit:
                out += [f"- 풀림 문턱 {rel}: {', '.join(hit)} (걸림 {ENGAGE}는 같다)", ""]
        out += ["### controller별 합", ""]
        rows = []
        for ctl, s in c["sum"].items():
            med = "-" if s["shim_med"] is None else f"{s['shim_med']:.3f}"
            rows.append([ctl, str(s["legs"]), f"{s['dur_s']:.1f}", *_src_cells(s["src"]),
                         str(s["shim_n"]), *_band_cells(s["bands"]), med, *_keep_cells(s["keeper"])])
        out += _table(["controller", "판 수", "판 시간 합(s)", *HEAD_SRC, *HEAD_BAND, *HEAD_KEEP], rows)
        out += ["", "### 판별", ""]
        rows = []
        for r in c["rows"]:
            med = "-" if r["shim_med"] is None else f"{r['shim_med']:.3f}"
            rows.append([r["controller"], str(r["repeat"]), r["status"] or "", f"{r['dur_s']:.1f}",
                         *_src_cells(r["src"]), str(r["shim_n"]), *_band_cells(r["bands"]), med,
                         *_keep_cells(r["keeper"])])
        out += _table(["controller", "판", "status", "판 시간(s)", *HEAD_SRC, *HEAD_BAND, *HEAD_KEEP], rows)
        out.append("")
    return "\n".join(out)


def load_cell(root: Path, cell: str) -> dict:
    recs = []
    for f in sorted((root / cell / "legs").glob("*.json")):
        rec = json.loads(f.read_text())
        if isinstance(rec, dict) and "controller" in rec and "cmd" in rec:
            recs.append(rec)
    recs.sort(key=lambda r: (r["controller"], r.get("repeat", 0)))
    decs_by_scene, notes = {}, []
    for scene in sorted({r.get("scenario") for r in recs}):
        bag = root / cell / str(scene) / "bag"
        raw = read_bag_decisions(bag)
        if raw is None:
            decs_by_scene[scene] = None
            notes.append(f"{scene}: {NONE} ({DECISION} 토픽 없음 또는 bag 못 읽음)")
        else:
            decs_by_scene[scene] = parse_decisions(raw)
    rows = [leg_row(r, cell, decs_by_scene.get(r.get("scenario"))) for r in recs]
    return {"rows": rows, "sum": sum_rows(rows), "keeper_note": "; ".join(notes)}


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", required=True, type=Path)
    ap.add_argument("--cells", nargs="+", required=True)
    ap.add_argument("--out", required=True, type=Path)
    a = ap.parse_args(argv)
    cells = {c: load_cell(a.root.expanduser(), c) for c in a.cells}
    a.out.mkdir(parents=True, exist_ok=True)
    (a.out / "cause.md").write_text(render(cells))
    dump = {c: {"keeper_note": v["keeper_note"], "sum": v["sum"],
                "rows": [{k: x for k, x in r.items() if k != "angles"} for r in v["rows"]]}
            for c, v in cells.items()}
    (a.out / "cause.json").write_text(json.dumps(dump, ensure_ascii=False, indent=1))
    print(a.out / "cause.md")


if __name__ == "__main__":
    main()
