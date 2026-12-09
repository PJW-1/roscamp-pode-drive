"""질문 A: 새 경로마다 끼어드는 RotationShim 제자리 회전을 경로 도착 · 명령 · MPPI 호출로 맞춘다.
  source /opt/ros/jazzy/setup.bash
  MPPI_AB_BAGS=<풀어 둔 bag 폴더> python3 rotshim_timeline.py > rotshim_timeline.txt
정의(모두 bag 수신 시각):
- 경로 도착: plan_kept 수신. 행동 트리가 이 경로를 FollowPath goal로 다시 보내고 controller가 setPlan한다.
- 명령 가르기: cmd_vel 바로 앞 15 ms 안에 compute_ms가 있으면 mppi(MPPI가 낸 명령),
  아니고 v == 0, w != 0이면 rot(RotationShim 회전 명령, shim은 v를 0으로 둔다), v == w == 0이면 zero.
- shim 다시 계산(Jazzy 소스): 경로 첫 점에서 0.15 m 이상 떨어진 첫 점을 로봇 자세(도착 + 0.05 s)로
  옮겨 atan2(y, x). 0.25 rad 넘으면 회전 시작, 회전 중에는 angular_disengage_threshold(기본 0.3925) 아래로
  내려와야 MPPI로 넘긴다.
- rot 조각: rot 명령이 0.15 s 안 간격으로 이어진 것. 길이 = 마지막 - 첫 + 0.05 s.
  분류: 시작 때 로봇이 그 구간 goal에서 0.05 m 안이면 (ii) goal 방향 맞추기, 아니고 시작 전 0.3 s 안에
  경로 도착이 있으면 (i) 새 경로(구간 첫 경로면 i-첫, 아니면 i-중간), 나머지 (iii).
- odom 제자리 회전 칸: motion.py와 같은 0.5 s 칸(v <= 0.03, |w| > 0.15). 칸 안 명령의 다수 분류로 나눈다.
"""
from __future__ import annotations

import bisect
import collections
import math

import numpy as np

from bagio import NS, Poses, cross_track, legs, path_xy, read, wrap

RUNS = [("1202_l1", False), ("1202_l1_once", True)]
SAMPLE = 0.15
ENGAGE = 0.25
DISENGAGE = 0.785 / 2.0
XY_TOL = 0.05
CELL = 0.5


def shim_angle(path: np.ndarray, pose: tuple[float, float, float]) -> float:
    start = path[0]
    pt = path[-1]
    for p in path[1:]:
        if math.hypot(*(p - start)) >= SAMPLE:
            pt = p
            break
    dx, dy = pt[0] - pose[0], pt[1] - pose[1]
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return math.atan2(-s * dx + c * dy, c * dx + s * dy)


def label_cmds(cmd: list, ct: list[float]) -> list[str]:
    out = []
    for t, m in cmd:
        i = bisect.bisect_right(ct, t) - 1
        if i >= 0 and t - ct[i] <= 0.015:
            out.append("mppi")
        elif m.linear.x == 0.0 and m.angular.z != 0.0:
            out.append("rot")
        elif m.linear.x == 0.0 and m.angular.z == 0.0:
            out.append("zero")
        else:
            out.append("other")
    return out


def stats(xs: list[float]) -> str:
    if not xs:
        return "n 0"
    a = np.array(xs)
    return f"n {len(a)} min {a.min():.2f} p50 {np.median(a):.2f} max {a.max():.2f}"


def run(tag: str, once: bool) -> dict:
    bag = read(tag, {f"{NS}/plan_kept", f"{NS}/plan", f"{NS}/cmd_vel", f"{NS}/odom", f"{NS}/tf"})
    comp = read(f"{tag}_mppi", {f"{NS}/FollowPathMPPI/compute_ms"})[f"{NS}/FollowPathMPPI/compute_ms"]
    ct = [t for t, _ in comp]
    P = Poses(bag)
    cmd = bag[f"{NS}/cmd_vel"]
    T0 = cmd[0][0]
    lab = label_cmds(cmd, ct)
    kept = bag[f"{NS}/plan_kept"]
    plans = bag[f"{NS}/plan"]
    L = legs(kept, cmd[-1][0] + 1.0)
    print(f"\n=== {tag} (rotate_to_heading_once {str(once).lower()}) ===")
    print(f"plan {len(plans)}, plan_kept {len(kept)}; 명령 {collections.Counter(lab)}")

    # 1. 경로 도착 간격과 같은 경로 재전송 여부
    print("\n-- A1 경로 도착(plan_kept) --")
    same_as_plan = 0
    for t, m in kept:
        j = min(range(len(plans)), key=lambda k: abs(plans[k][0] - t))
        a, b = path_xy(m), path_xy(plans[j][1])
        same_as_plan += int(a.shape == b.shape and np.allclose(a, b))
    print(f"plan_kept == 같은 주기 /plan(점 모두 같음): {same_as_plan}/{len(kept)}")
    arrivals = []
    for leg in L:
        ts = [t for t, _ in leg["plans"]]
        dev = []
        for (_, m0), (_, m1) in zip(leg["plans"], leg["plans"][1:]):
            a0, a1 = path_xy(m0), path_xy(m1)
            # 새 경로 점들이 앞 경로에서 떨어진 최대 거리
            dev.append(max(abs(cross_track(a0, tuple(p))) for p in a1) if len(a0) > 1 else 0.0)
        ident = sum(1 for (_, m0), (_, m1) in zip(leg["plans"], leg["plans"][1:])
                    if path_xy(m0).shape == path_xy(m1).shape and np.allclose(path_xy(m0), path_xy(m1)))
        print(f"구간 {leg['name']}: {leg['t0'] - T0:6.1f}~{leg['t1'] - T0:6.1f} s, 경로 {len(ts)}개, "
              f"간격 {stats(list(np.diff(ts)))} s, 점이 모두 같은 재전송 {ident}, "
              f"앞 경로와 최대 차이 {stats([d * 100 for d in dev])} cm")
        for k, (t, m) in enumerate(leg["plans"]):
            arrivals.append((t, k, leg, m))

    # 2. 도착마다 shim 판단 다시 계산
    print("\n-- A2 도착마다 shim 각도(도착 + 0.05 s 자세) --")
    print("  t(s)  구간 k  로봇(x, y, yaw)        시작점거리cm 옆오프셋cm  각도rad  >0.25  관측(0.3 s 안 rot)")
    rot_t = [cmd[i][0] for i in range(len(cmd)) if lab[i] == "rot"]
    rows = []
    for t, k, leg, m in arrivals:
        pose = P.map_pose(t + 0.05)
        path = path_xy(m)
        ang = shim_angle(path, pose)
        d0 = math.hypot(path[0][0] - pose[0], path[0][1] - pose[1])
        off = cross_track(path, pose[:2]) if len(path) > 1 else float("nan")
        gd = math.hypot(leg["goal"][0] - pose[0], leg["goal"][1] - pose[1])
        i = bisect.bisect_left(rot_t, t)
        seen = i < len(rot_t) and rot_t[i] - t <= 0.3
        rows.append({"t": t, "k": k, "leg": leg["name"], "ang": ang, "off": off, "seen": seen, "gd": gd})
        print(f"{t - T0:6.2f}  {leg['name']:>3} {k:2d}  ({pose[0]:.3f}, {pose[1]:.3f}, {pose[2]:+.2f})  "
              f"{d0 * 100:5.1f}  {off * 100:+6.1f}  {ang:+6.2f}  {'Y' if abs(ang) > ENGAGE else '.'}  "
              f"{'rot' if seen else '-'}  goal까지 {gd * 100:.1f} cm")

    # 3. rot 조각과 분류
    print("\n-- A3 rot 조각(shim 회전 명령) --")
    eps = []
    i = 0
    while i < len(cmd):
        if lab[i] != "rot":
            i += 1
            continue
        j = i
        while j + 1 < len(cmd) and lab[j + 1] == "rot" and cmd[j + 1][0] - cmd[j][0] < 0.15:
            j += 1
        eps.append((i, j))
        i = j + 1
    arr_t = [r["t"] for r in rows]
    cls_time: collections.Counter = collections.Counter()
    ep_cls = []
    print("  시작(s) 길이(s) 회전(rad,odom) 최대|w|cmd  goal거리cm  앞 도착(s)  분류")
    for i, j in eps:
        ts, te = cmd[i][0], cmd[j][0]
        dur = te - ts + 0.05
        pose = P.map_pose(ts)
        leg = next((lg for lg in L if lg["t0"] <= ts < lg["t1"]), L[-1])
        gd = math.hypot(leg["goal"][0] - pose[0], leg["goal"][1] - pose[1])
        a = bisect.bisect_right(arr_t, ts) - 1
        lagp = ts - arr_t[a] if a >= 0 else 99.0
        if gd <= XY_TOL:
            c = "ii-goal"
        elif lagp <= 0.3:
            c = "i-first" if rows[a]["k"] == 0 else "i-mid"
        else:
            c = "iii"
        turned = P.odom_pose(te + 0.05)[2] - P.odom_pose(ts)[2]
        wmax = max(abs(cmd[k][1].angular.z) for k in range(i, j + 1))
        cls_time[c] += dur
        ep_cls.append((ts, te + 0.05, c))
        print(f"  {ts - T0:7.2f} {dur:6.2f} {turned:+6.2f} {wmax:6.2f}  {gd * 100:6.1f}  "
              f"{lagp if lagp < 99 else float('nan'):6.2f}  {c}  [{leg['name']}]")
    n_by = collections.Counter(c for _, _, c in ep_cls)
    print("rot 조각 수 " + ", ".join(f"{k} {v}" for k, v in sorted(n_by.items())))
    print("rot 명령 시간(s) " + ", ".join(f"{k} {v:.2f}" for k, v in sorted(cls_time.items()))
          + f", 합 {sum(cls_time.values()):.2f}")
    single = sum(1 for i, j in eps if i == j)
    print(f"명령 1개짜리 rot 조각(0.25~0.39 rad 사이 1주기 개입으로 보임): {single}")

    # MPPI 호출 끊김
    gaps = [(a, b) for a, b in zip(ct, ct[1:]) if b - a > 0.15]
    print(f"compute_ms 간격 > 0.15 s: {len(gaps)}번, 합 {sum(b - a for a, b in gaps):.1f} s")

    # odom 제자리 회전 칸 나누기(motion.py 기준)
    moving = [t for t, m in cmd if abs(m.linear.x) > 0.005 or abs(m.angular.z) > 0.05]
    t0, t1 = moving[0], moving[-1]
    ot, ov, ow = P.ot, P.ov, P.ow
    cmd_t = [t for t, _ in cmd]
    rot_cells: collections.Counter = collections.Counter()
    for k in range(int((t1 - t0) / CELL) + 1):
        a, b = t0 + k * CELL, t0 + (k + 1) * CELL
        sel = (ot >= a) & (ot < b)
        if not sel.any():
            continue
        v, w = ov[sel].mean(), np.abs(ow[sel]).mean()
        if not (v <= 0.03 and w > 0.15):
            continue
        # 칸 안(명령은 0.1 s 앞서 낸 것으로 본다)의 명령 분류 다수
        i0, i1 = bisect.bisect_left(cmd_t, a - 0.1), bisect.bisect_left(cmd_t, b - 0.1)
        labs = []
        for q in range(i0, i1):
            if lab[q] == "rot":
                c = next((cc for s, e, cc in ep_cls if s <= cmd_t[q] < e), "iii")
                labs.append("rot:" + c)
            else:
                labs.append(lab[q])
        top = collections.Counter(labs).most_common(1)[0][0] if labs else "none"
        rot_cells[top] += CELL
    print("odom 제자리 회전 칸(s) 다수 명령별: " + ", ".join(f"{k} {v:.1f}" for k, v in sorted(rot_cells.items()))
          + f", 합 {sum(rot_cells.values()):.1f}")

    # 명령 1개짜리 rot(0.25~0.39 rad 1주기 개입)의 속도 손실
    print("\n-- A3b 명령 1개짜리 rot: odom v 앞(-0.05 s) / 최소(0~0.6 s) / 0.3 s 뒤 --")
    for i, j in eps:
        if i != j:
            continue
        t = cmd[i][0]
        k0 = bisect.bisect_left(P.ot, t - 0.05)
        sel = (P.ot >= t) & (P.ot <= t + 0.6)
        vb = P.ov[k0]
        vmin = P.ov[sel].min() if sel.any() else float("nan")
        k3 = bisect.bisect_left(P.ot, t + 0.3)
        c = next((cc for s, e, cc in ep_cls if s <= t < e), "?")
        print(f"  {t - T0:7.2f} {c:8s} 명령 w {cmd[i][1].angular.z:+.2f}, 앞 명령 v {cmd[i - 1][1].linear.x:.3f}; "
              f"odom v {vb:.3f} / {vmin:.3f} / {P.ov[min(k3, len(P.ov) - 1)]:.3f}, 손실 {vb - vmin:+.3f}")

    # 회전 조각의 가속: closed_loop라 명령 = 측정 w ± 0.1이고 측정이 늦으면 오르막이 느려진다
    print("\n-- A3c 0.5 s 넘는 rot 조각의 오르막: 시작 → odom |w| 0.5 도달 시간, 시작 1 s 안 |명령 w| <= 0.12인데 odom w = 0인 명령 수 --")
    for i, j in eps:
        ts, te = cmd[i][0], cmd[j][0]
        if te - ts < 0.5:
            continue
        sel = np.where((P.ot >= ts) & (P.ot <= te + 0.1))[0]
        reach = next((P.ot[k] - ts for k in sel if abs(P.ow[k]) >= 0.5), float("nan"))
        dead = 0
        for k in range(i, j + 1):
            t = cmd[k][0]
            if t - ts > 1.0:
                break
            q = bisect.bisect_left(P.ot, t + 0.10)
            if abs(cmd[k][1].angular.z) <= 0.12 and q < len(P.ot) and abs(P.ow[q]) < 1e-3:
                dead += 1
        print(f"  {ts - T0:7.2f} 길이 {te - ts + 0.05:.2f} s, |w| 0.5까지 {reach:.2f} s, 작은 명령에 odom 0: {dead}")

    # MPPI가 몰 때 shim 각도(그때 받은 경로로 20 Hz 다시 계산)
    print("\n-- A2b MPPI 명령 때마다 shim 각도(최근 경로) --")
    kt = [t for t, _ in kept]
    angs = []
    for idx, (t, m) in enumerate(cmd):
        if lab[idx] != "mppi" or m.linear.x < 0.05:
            continue
        q = bisect.bisect_right(kt, t) - 1
        if q < 0:
            continue
        path = path_xy(kept[q][1])
        pose = P.map_pose(t)
        leg = next((lg for lg in L if lg["t0"] <= t < lg["t1"]), L[-1])
        if math.hypot(leg["goal"][0] - pose[0], leg["goal"][1] - pose[1]) < 0.15:
            continue
        angs.append(abs(shim_angle(path, pose)))
    a = np.array(angs)
    print(f"MPPI 명령(v >= 0.05, goal 15 cm 밖) {len(a)}개: |각도| p50 {np.median(a):.2f} p90 {np.percentile(a, 90):.2f}; "
          f"> 0.25 {np.mean(a > 0.25):.2f}, > 0.39 {np.mean(a > DISENGAGE):.2f}, > 0.5 {np.mean(a > 0.5):.2f}, "
          f"> 0.785 {np.mean(a > 0.785):.2f}")

    # AMCL 보정: map→odom이 바뀔 때 로봇 map 자세가 튄 크기
    jumps = []
    prev = None
    for t, mx, my, myaw in P.mo:
        if prev is not None and (mx, my, myaw) != prev[1:]:
            x, y, th = P.odom_pose(t)
            def comp(o):
                c, s = math.cos(o[3]), math.sin(o[3])
                return o[1] + c * x - s * y, o[2] + s * x + c * y, o[3] + th
            a0, a1 = comp(prev), comp((t, mx, my, myaw))
            jumps.append((t, math.hypot(a1[0] - a0[0], a1[1] - a0[1]), abs(wrap(a1[2] - a0[2]))))
        prev = (t, mx, my, myaw)
    jp = np.array([j[1] for j in jumps]) * 100
    jy = np.array([j[2] for j in jumps])
    print(f"\n-- A5 AMCL 보정 {len(jumps)}번: 위치 p50 {np.median(jp):.2f} p90 {np.percentile(jp, 90):.2f} "
          f"max {jp.max():.2f} cm, yaw p50 {np.median(jy):.3f} p90 {np.percentile(jy, 90):.3f} max {jy.max():.3f} rad")
    jt = [j[0] for j in jumps]
    for r in rows:
        lo = bisect.bisect_left(jt, r["t"] - 1.1)
        hi = bisect.bisect_right(jt, r["t"] + 0.05)
        seg = jumps[lo:hi]
        r["jpos"] = max((j[1] for j in seg), default=0.0)
        r["jyaw"] = max((j[2] for j in seg), default=0.0)
    mid = [r for r in rows if r["k"] > 0 and r["gd"] > XY_TOL]
    for name, grp in (("> 0.25", [r for r in mid if abs(r["ang"]) > ENGAGE]),
                      ("<= 0.25", [r for r in mid if abs(r["ang"]) <= ENGAGE])):
        if grp:
            print(f"  중간 경로 각도 {name} ({len(grp)}개): 앞 1.1 s 최대 보정 위치 p50 "
                  f"{np.median([g['jpos'] for g in grp]) * 100:.2f} cm, yaw p50 {np.median([g['jyaw'] for g in grp]):.3f} rad, "
                  f"옆 오프셋 p50 {np.median([abs(g['off']) for g in grp]) * 100:.2f} cm")
    big = [r for r in mid if abs(r["ang"]) > ENGAGE]
    expl = sum(1 for r in big if r["jyaw"] + abs(r["off"]) / SAMPLE >= abs(r["ang"]) - ENGAGE + 1e-9
               and r["jyaw"] + abs(r["off"]) / SAMPLE > 0.5 * abs(r["ang"]))
    print(f"  각도 > 0.25 중 (yaw 보정 + 옆 오프셋/0.15)이 각도의 반을 넘는 도착: {expl}/{len(big)}")
    return {"rows": rows, "eps": ep_cls}


def main() -> None:
    res = {tag: run(tag, once) for tag, once in RUNS}
    print("\n=== A4 도착 때 각도 분포(|각도|, rad) ===")
    for tag, r in res.items():
        for part, sel in (("전체", lambda x: True), ("구간 첫 경로", lambda x: x["k"] == 0),
                          ("중간 경로", lambda x: x["k"] > 0)):
            a = [abs(x["ang"]) for x in r["rows"] if sel(x)]
            if not a:
                continue
            cnt = {th: sum(v > th for v in a) for th in (0.25, DISENGAGE, 0.5, 0.785)}
            print(f"{tag} {part}: n {len(a)}, p50 {np.median(a):.2f}, p90 {np.percentile(a, 90):.2f}, "
                  f"max {max(a):.2f}; >0.25 {cnt[0.25]}, >0.39 {cnt[DISENGAGE]}, >0.5 {cnt[0.5]}, "
                  f">0.785 {cnt[0.785]}")
        mid = [x for x in r["rows"] if x["k"] > 0 and x["gd"] > XY_TOL]
        offs = [abs(x["off"]) * 100 for x in mid]
        print(f"{tag} 중간 경로(goal 5 cm 밖) 옆 오프셋 cm: {stats(offs)}")
        print(f"{tag} 중간 경로 각도 > 0.25인 도착의 옆 오프셋 cm: "
              f"{stats([abs(x['off']) * 100 for x in mid if abs(x['ang']) > ENGAGE])}")
        hist = np.histogram([abs(x['ang']) for x in mid], bins=[0, .1, .2, .25, .3925, .5, .785, 1.6, 3.2])
        print(f"{tag} 중간 경로 각도 칸 {list(np.round(hist[1], 3))} → {list(hist[0])}")


if __name__ == "__main__":
    main()
