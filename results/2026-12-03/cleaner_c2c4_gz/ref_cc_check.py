"""충돌 검사를 켠 참고 판 확인(보고서 11.8.10 (A)). python3 ref_cc_check.py <판 폴더>...

판 폴더마다 한 줄 JSON을 낸다. 시간은 시뮬 시간(bag 기록 시각 - truth header와의 차 중앙값).
- cylinder: 원기둥 기록(놓기 · 치우기, 위치 요청 응답 수, 모델의 실제 자세 범위, scan에 보인 점 수)
- stops_near_cylinder: 원기둥이 있는 동안 pode3 참 속도 < 0.01 m/s가 1 s 넘게 이어진 구간과 그때의 틈
- blocked: /pode3/state의 BLOCKED 구간(다리, 원기둥 유무, 자리)
- collision_log: launch.log의 pode3 controller "collision ahead" 기록 묶음
- zero_cmd: 가장자리 다리 도중 명령 속도가 선속도 · 회전 모두 0으로 0.5 s 넘게 이어진 구간(다리 안에 든 부분만 잰다)
- false_stops: 위 셋 가운데 원기둥이 월드에 없는 동안 가장자리 다리에서 난 것의 수
구간의 cylinder는 원기둥이 있던 시간과의 겹침이다: "yes" 내내, "part" 일부, "no" 없음.
헛멈춤은 구간에서 가장자리 다리 안이고 원기둥이 없던 부분(false_parts)이 있으면 센다. 명령 0은 그 부분이 0.5 s 이상이어야 한다.
치우기 응답이 실패면 원기둥이 판 끝까지 있었다고 본다.
"""
import bisect
import json
import math
import re
import sys
from pathlib import Path

import numpy as np

W = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(W / "results/2026-12-01/cleaner_fix_gz"))
import analyze as A  # noqa: E402

CYL_R = 0.05
STILL_V = 0.01      # 참 속도가 이 밑이면 서 있음(m/s)
STILL_S = 1.0       # 서 있음이 이만큼 이어져야 멈춤으로 센다(s)
ZERO_S = 0.5        # 명령 0이 이만큼 이어져야 센다(s)
LOG_GAP = 1.0       # 충돌 검사 기록을 한 묶음으로 보는 간격(s)
LOG_TIME = re.compile(r"\[(\d{9,}\.\d+)\]")


def stamp(m):
    return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9


def spans(times, flags, min_len):
    """flags가 참인 이어진 구간 (t0, t1, i0, i1) 가운데 길이가 min_len 이상인 것."""
    out, start = [], None
    for i, f in enumerate(flags):
        if f and start is None:
            start = i
        if start is not None and (not f or i == len(flags) - 1):
            end = i if f else i - 1
            if times[end] - times[start] >= min_len:
                out.append((times[start], times[end], start, end))
            start = None
    return out


def leg_at(legs, t):
    return next((n for n, a, b in reversed(legs) if a <= t <= b), "none")


def legs_over(legs, t0, t1):
    """구간 [t0, t1]과 겹치는 다리 이름(차례대로, 없으면 "none")."""
    names = [n for n, a, b in legs if a <= t1 and t0 <= b]
    return ", ".join(dict.fromkeys(names)) or "none"


def cyl_gap(x, y, yaw, c):
    pts = np.array(A.body_pts(x, y, yaw, 0.003))
    return float(np.hypot(pts[:, 0] - c[0], pts[:, 1] - c[1]).min()) - CYL_R


def static_chain(bag, child):
    """tf_static에서 child -> base_footprint(또는 base_link)까지 이은 평면 변환(x, y, yaw). 못 찾으면 None."""
    links = {}
    for topic in ("/pode3/tf_static", "/tf_static"):
        for _, m in bag.get(topic, []):
            for tr in m.transforms:
                links[tr.child_frame_id.strip("/")] = (tr.header.frame_id.strip("/"), tr.transform)
    x = y = yaw = 0.0
    frame = child.strip("/")
    for _ in range(10):
        if frame.endswith("base_footprint"):
            return x, y, yaw
        if frame not in links:
            return (x, y, yaw) if frame.endswith("base_link") else None
        parent, tr = links[frame]
        a = A.yaw_of(tr.rotation)
        c, s = math.cos(a), math.sin(a)
        x, y, yaw = tr.translation.x + c * x - s * y, tr.translation.y + s * x + c * y, yaw + a
        frame = parent
    return None


def check(run: Path) -> dict:
    topics = ["/central/events", "/pode3/sim/truth", "/pode3/state", "/pode3/cmd_vel", "/pode3/scan",
              "/pode3/tf_static", "/tf_static"]
    bag = A.read_bag(run / "bag", topics)
    truth = bag["/pode3/sim/truth"]
    res = {"run": run.name, "truth_n": len(truth)}
    if len(truth) < 2:
        return res
    # 기록 시각 -> 시뮬 시각: 실시간 비가 1이 아니라 차가 판 안에서 벌어지므로 참 자세 표본으로 보간한다
    rec_t = np.array([t for t, _ in truth])
    sim_t = np.array([stamp(m) for _, m in truth])
    to_sim = lambda t: float(np.interp(t, rec_t, sim_t))  # noqa: E731
    tt = np.array([stamp(m) for _, m in truth])
    tx = np.array([m.pose.pose.position.x for _, m in truth])
    ty = np.array([m.pose.pose.position.y for _, m in truth])
    tyaw = np.unwrap(np.array([A.yaw_of(m.pose.pose.orientation) for _, m in truth]))
    pose_at = lambda t: (float(np.interp(t, tt, tx)), float(np.interp(t, tt, ty)), float(np.interp(t, tt, tyaw)))  # noqa: E731
    res["sim_span"] = [round(tt[0], 1), round(tt[-1], 1)]

    # 다리 구간
    clean = [(to_sim(t), m) for t, m in bag["/central/events"] if m.code.startswith("CLEAN")]
    legs = []
    for i, (t, m) in enumerate(clean):
        if m.code != "CLEAN_SENT":
            continue
        end = next((t2 for t2, m2 in clean[i + 1:] if m2.code in A.LEG_ENDS), t + 600)
        legs.append((" ".join(m.detail.split(" ")[:2]), t, end))
    res["clean_events"] = [(round(t, 2), m.code, m.detail[:70]) for t, m in clean if m.source == "pode3"]
    res["clean_counts"] = {}
    for _, m in clean:
        if m.source == "pode3":
            res["clean_counts"][m.code] = res["clean_counts"].get(m.code, 0) + 1

    # 원기둥 기록
    rows = []
    p = run / "ref_mover.jsonl"
    if p.exists():
        rows = [json.loads(ln) for ln in p.read_text(encoding="utf-8").splitlines() if ln.strip()]
    place = next((r for r in rows if r["ev"] == "place"), None)
    remove = next((r for r in rows if r["ev"] == "remove"), None)
    pushes = [r for r in rows if r["ev"] == "push"]
    models = [r for r in rows if r["ev"] == "model"]
    asked = [r for r in rows if r["ev"] == "pose"]
    present = None
    if place and place.get("ok"):
        present = (place["t"], remove["t"] if remove and remove.get("ok") else float(tt[-1]))
    mt = [r.get("tm", r["t"]) for r in models]

    def model_at(t):
        """t 때 모델의 실제 자리(그때까지 온 마지막 기록). 없으면 None."""
        j = bisect.bisect_right(mt, t) - 1
        return (models[j]["x"], models[j]["y"]) if j >= 0 else None

    cyl = {"place": place, "remove": remove, "other": [r for r in rows if r["ev"] in ("trigger", "hold", "skipped", "wait_spawn")],
           "push_n": len(pushes), "push_ok": sum(bool(r["ok"]) for r in pushes),
           "push_data_true": sum(bool(r["data"]) for r in pushes), "model_n": len(models)}
    if models:
        cyl["model_x"] = [min(r["x"] for r in models), max(r["x"] for r in models)]
        cyl["model_y"] = [min(r["y"] for r in models), max(r["y"] for r in models)]
        cyl["model_first_last"] = [models[0], models[-1]]
        # 요청한 자리와 실제 자리의 차(같은 때의 마지막 요청과 견줌)
        at = [r["t"] for r in asked]
        diff = []
        for r in models:
            j = bisect.bisect_right(at, r.get("tm", r["t"])) - 1
            if j >= 0:
                diff.append(math.hypot(r["x"] - asked[j]["x"], r["y"] - asked[j]["y"]))
        cyl["model_vs_asked_max_m"] = round(max(diff), 4) if diff else None
    res["cylinder"] = cyl

    # 참 속도와 멈춤
    v = np.hypot(np.gradient(tx, tt), np.gradient(ty, tt))
    stops = []
    gap_min, gap_t = None, None
    if present:
        idx = np.where((tt >= present[0]) & (tt <= present[1]))[0]
        for i in idx:
            c = model_at(tt[i])
            if c is None:
                continue
            g = cyl_gap(tx[i], ty[i], tyaw[i], c)
            if gap_min is None or g < gap_min:
                gap_min, gap_t = g, float(tt[i])
        if len(idx):
            for t0, t1, i0, i1 in spans(tt[idx], v[idx] < STILL_V, STILL_S):
                k = idx[i0]
                c = model_at(tt[k])
                # 구간 안 모든 표본에서 원기둥 틈과 바깥 벽 틈의 최소
                gaps = [cyl_gap(tx[n], ty[n], tyaw[n], model_at(tt[n])) for n in idx[i0:i1 + 1]
                        if model_at(tt[n]) is not None]
                walls = [A.wall_gap(tx[n], ty[n], tyaw[n])[0] for n in idx[i0:i1 + 1]]
                stops.append({"t0": round(t0, 2), "t1": round(t1, 2), "leg": legs_over(legs, t0, t1),
                              "x": round(float(tx[k]), 3), "y": round(float(ty[k]), 3),
                              "yaw_deg": round(math.degrees(math.atan2(math.sin(tyaw[k]), math.cos(tyaw[k]))), 1),
                              "cyl": c, "cyl_gap_mm": round(min(gaps) * 1000, 1) if gaps else None,
                              "wall_gap_mm": round(min(walls) * 1000, 1)})
    res["stops_near_cylinder"] = stops
    res["cyl_gap_min_mm"] = None if gap_min is None else round(gap_min * 1000, 1)
    res["cyl_gap_min_t"] = None if gap_t is None else round(gap_t, 2)
    wall = min((A.wall_gap(tx[i], ty[i], tyaw[i]) + (float(tt[i]),) for i in range(len(tt))), key=lambda r: r[0])
    res["wall_gap_min_mm"] = round(wall[0] * 1000, 1)
    res["wall_gap_min_at"] = [wall[1], round(wall[2], 2)]
    res["final_pose"] = [round(float(tx[-1]), 3), round(float(ty[-1]), 3)]

    def with_cyl(t0, t1=None):
        """구간과 원기둥이 있던 시간의 겹침: "yes" 내내, "part" 일부, "no" 없음."""
        t1 = t0 if t1 is None else t1
        if not present or t1 < present[0] or t0 > present[1]:
            return "no"
        return "yes" if present[0] <= t0 and t1 <= present[1] else "part"

    def edge_parts(t0, t1, min_len=0.0, no_cyl=False):
        """구간에서 가장자리 다리 안에 든 부분들 (다리, 시작, 끝). no_cyl이면 원기둥이 있던 시간을 뺀 부분만."""
        out = []
        for n, a, b in legs:
            if not n.startswith("edge"):
                continue
            lo, hi = max(a, t0), min(b, t1)
            if hi < lo:
                continue
            parts = [(lo, hi)]
            if no_cyl and present:
                parts = []
                if lo < present[0]:
                    parts.append((lo, min(hi, present[0])))
                if hi > present[1]:
                    parts.append((max(lo, present[1]), hi))
            out += [(n, x, y) for x, y in parts if y - x >= min_len]
        return out

    def where(t):
        x, y, yaw = pose_at(t)
        return {"x": round(x, 3), "y": round(y, 3), "yaw_deg": round(math.degrees(math.atan2(math.sin(yaw), math.cos(yaw))), 1),
                "wall_gap_mm": round(A.wall_gap(x, y, yaw)[0] * 1000, 1)}

    def false_parts(t0, t1, min_len=0.0):
        """헛멈춤으로 세는 부분: 가장자리 다리 안이고 원기둥이 월드에 없던 부분."""
        return [{"leg": n, "t0": round(x, 2), "t1": round(y, 2), **where(x)} for n, x, y in edge_parts(t0, t1, min_len, True)]

    # BLOCKED 구간
    st = [(to_sim(t), m) for t, m in bag["/pode3/state"]]
    blocked = []
    if st:
        ts = [t for t, _ in st]
        for t0, t1, i0, _ in spans(ts, [m.state == "BLOCKED" for _, m in st], 0.0):
            m = st[i0][1]
            blocked.append({"t0": round(t0, 2), "t1": round(t1, 2), "leg": legs_over(legs, t0, t1),
                            "cylinder": with_cyl(t0, t1), "false_parts": false_parts(t0, t1),
                            "detail": m.detail, "obstacle": [m.obstacle_kind, round(m.obstacle_x, 3), round(m.obstacle_y, 3)],
                            **where(t0)})
    res["blocked"] = blocked
    res["states"] = sorted({m.state for _, m in st})

    # launch.log의 충돌 검사 기록
    log = run / "launch.log"
    hits, other = [], 0
    if log.exists():
        for ln in log.read_text(encoding="utf-8", errors="replace").splitlines():
            if "pode3" not in ln or "collision" not in ln.lower():
                continue
            if "collision ahead" not in ln.lower() or "controller" not in ln.lower():
                other += 1   # 충돌 검사 기록이 아닌 다른 collision 줄(세지 않고 수만 적는다)
                continue
            m = LOG_TIME.search(ln)
            if m:
                hits.append((to_sim(float(m.group(1))), ln[-120:]))
    groups = []
    for t, ln in hits:
        if groups and t - groups[-1]["t1"] <= LOG_GAP:
            groups[-1]["t1"] = t
            groups[-1]["n"] += 1
        else:
            groups.append({"t0": t, "t1": t, "n": 1, "text": ln, **where(t)})
    for g in groups:
        g["leg"] = legs_over(legs, g["t0"], g["t1"])
        g["cylinder"] = with_cyl(g["t0"], g["t1"])
        g["false_parts"] = false_parts(g["t0"], g["t1"])
        g["t0"], g["t1"] = round(g["t0"], 2), round(g["t1"], 2)
    res["collision_log"] = groups
    res["other_collision_lines"] = other

    # 가장자리 다리 도중 명령 0 구간: 다리마다 그 안에 든 부분이 ZERO_S 이상이면 하나로 센다
    cv = [(to_sim(t), getattr(m, "twist", m)) for t, m in bag["/pode3/cmd_vel"]]
    zero = []
    if cv:
        ts = [t for t, _ in cv]
        for t0, t1, _, _ in spans(ts, [abs(m.linear.x) < 1e-4 and abs(m.angular.z) < 1e-4 for _, m in cv], 0.0):
            for leg, lo, hi in edge_parts(t0, t1, ZERO_S):
                zero.append({"t0": round(lo, 2), "t1": round(hi, 2), "leg": leg, "cylinder": with_cyl(lo, hi),
                             "false_parts": false_parts(lo, hi, ZERO_S), **where(lo)})
    res["zero_cmd"] = zero
    res["false_stops"] = {
        "collision_log": sum(bool(g["false_parts"]) for g in groups),
        "blocked": sum(bool(b["false_parts"]) for b in blocked),
        "zero_cmd": sum(len(z["false_parts"]) for z in zero),
        "collision_log_off_edge_no_cylinder": sum(g["cylinder"] == "no" and not g["false_parts"] for g in groups),
        "blocked_off_edge_no_cylinder": sum(b["cylinder"] == "no" and not b["false_parts"] for b in blocked),
    }

    # scan에 원기둥이 보였는가: 원기둥이 있는 동안, 실제 모델 자리의 원 둘레 2 cm 안에 떨어진 점 수의 최대
    if present and bag["/pode3/scan"] and models:
        frame = bag["/pode3/scan"][0][1].header.frame_id
        mount = static_chain(bag, frame)
        best = {"points": 0}
        if mount is not None:
            for _, m in bag["/pode3/scan"]:
                t = stamp(m)
                if not present[0] <= t <= present[1]:
                    continue
                c = model_at(t)
                if c is None:
                    continue
                x, y, yaw = pose_at(t)
                cs, sn = math.cos(yaw), math.sin(yaw)
                lx, ly, lyaw = x + cs * mount[0] - sn * mount[1], y + sn * mount[0] + cs * mount[1], yaw + mount[2]
                r = np.array(m.ranges, dtype=float)
                ang = lyaw + m.angle_min + m.angle_increment * np.arange(len(r))
                ok = np.isfinite(r) & (r > m.range_min) & (r < m.range_max)
                px, py = lx + r[ok] * np.cos(ang[ok]), ly + r[ok] * np.sin(ang[ok])
                n = int((np.abs(np.hypot(px - c[0], py - c[1]) - CYL_R) < 0.02).sum())
                if n > best["points"]:
                    best = {"points": n, "t": round(t, 2), "cyl": c, "robot": [round(x, 3), round(y, 3)]}
        res["scan_on_cylinder"] = {"frame": frame, "mount": mount, **best}
    return res


if __name__ == "__main__":
    for r in sys.argv[1:]:
        print(json.dumps(check(Path(r)), ensure_ascii=False))
