"""질문 B: 1202_l1_once 2바퀴 B의 E-3 앞 멈춤.
  source /opt/ros/jazzy/setup.bash
  MPPI_AB_BAGS=<풀어 둔 bag 폴더> LAUNCH_LOG=<풀어 둔 launch_114723.log> python3 stall_e3.py > stall_e3.txt
가정:
- 멈춤 창: 그 구간에서 goal까지 0.10 m 안에 처음 든 때부터 구간 끝(bag 끝)까지.
- 명령 응답: 명령 뒤 0.10 s의 odom 속도(지연 C 참고)와 견준다.
- 근사 costmap(기록 없음): 창 안 scan 점을 map 틀로 옮겨 2.5 cm 칸에 찍고 Nav2 inflation 식
  (d = 0 → 254, d <= 내접 반지름 → 253, d <= 0.15 → 252·exp(-3.0·(d - 내접)))으로 부풀린다.
  발자국 비용은 Nav2 footprintCost처럼 다각형 테두리 칸의 최댓값, 가운데 점 비용도 따로 낸다.
  local costmap은 odom 틀이지만 창 안 AMCL 보정이 작아 map 틀에서 본다(아래 출력으로 확인).
- critic 비교: Jazzy 소스 식 그대로 GoalCritic(5 × 궤적 평균 거리), GoalAngleCritic(3 × 평균 |yaw 오차|)만
  일정한 (v, w) 궤적(56 × 0.05 s)과 손으로 만든 궤적에 매긴다. MPPI 표본 · 다른 critic은 넣지 않은 근사다.
"""
from __future__ import annotations

import bisect
import math
import os
import re
from pathlib import Path

import numpy as np

from bagio import E3, NS, Poses, legs, read, wrap
from rotshim_timeline import label_cmds

RES = 0.025
INFL = 0.15
K = 3.0
FOOT = np.array([[0.040, 0.021], [0.036, 0.031], [0.029, 0.056], [-0.029, 0.056], [-0.049, 0.049],
                 [-0.071, 0.042], [-0.076, 0.037], [-0.076, -0.037], [-0.071, -0.042], [-0.049, -0.049],
                 [-0.029, -0.056], [0.029, -0.056], [0.036, -0.031], [0.040, -0.021]])
LIDAR_X = -0.017  # base_link → rplidar_mount, rplidar_link는 yaw π


def inscribed() -> float:
    best = 1e9
    for a, b in zip(FOOT, np.roll(FOOT, -1, axis=0)):
        d = b - a
        u = max(0.0, min(1.0, float(-a @ d) / float(d @ d)))
        best = min(best, float(np.hypot(*(a + u * d))))
    return best


INSC = inscribed()


def scan_pts(m, pose) -> np.ndarray:
    """scan → map 틀 점. lidar가 몸과 180° 돌아 있다."""
    r = np.array(m.ranges)
    a = m.angle_min + m.angle_increment * np.arange(len(r))
    ok = np.isfinite(r) & (r > m.range_min) & (r < 1.0)
    xb = LIDAR_X - r[ok] * np.cos(a[ok])
    yb = -r[ok] * np.sin(a[ok])
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return np.stack([pose[0] + c * xb - s * yb, pose[1] + s * xb + c * yb], axis=1)


class Grid:
    def __init__(self, pts: np.ndarray, center, half=0.4):
        self.ox, self.oy = center[0] - half, center[1] - half
        n = int(2 * half / RES)
        self.n = n
        occ = np.zeros((n, n), bool)
        for x, y in pts:
            i, j = int((x - self.ox) / RES), int((y - self.oy) / RES)
            if 0 <= i < n and 0 <= j < n:
                occ[i, j] = True
        oi = np.argwhere(occ)
        self.cost = np.zeros((n, n))
        if len(oi):
            ii, jj = np.meshgrid(np.arange(n), np.arange(n), indexing="ij")
            d = np.full((n, n), 1e9)
            for a, b in oi:
                d = np.minimum(d, np.hypot(ii - a, jj - b) * RES)
            c = np.where(d <= INFL, 252.0 * np.exp(-K * (d - INSC)), 0.0)
            c = np.where(d <= INSC, 253.0, c)
            c = np.where(d == 0, 254.0, c)
            self.cost = np.floor(c)
        self.occ = occ

    def at(self, x, y) -> float:
        i, j = int((x - self.ox) / RES), int((y - self.oy) / RES)
        return float(self.cost[i, j]) if 0 <= i < self.n and 0 <= j < self.n else float("nan")

    def foot(self, x, y, th) -> float:
        c, s = math.cos(th), math.sin(th)
        best = 0.0
        for a, b in zip(FOOT, np.roll(FOOT, -1, axis=0)):
            for u in np.linspace(0, 1, 6):
                p = a + u * (b - a)
                best = max(best, self.at(x + c * p[0] - s * p[1], y + s * p[0] + c * p[1]))
        return best


def critic_cost(x0, y0, th0, vs, ws, goal, gyaw, dt=0.05):
    x, y, th = x0, y0, th0
    dist, ang = [], []
    for v, w in zip(vs, ws):
        th += w * dt
        x += v * math.cos(th) * dt
        y += v * math.sin(th) * dt
        dist.append(math.hypot(x - goal[0], y - goal[1]))
        ang.append(abs(wrap(th - gyaw)))
    return 5.0 * float(np.mean(dist)), 3.0 * float(np.mean(ang)), (x, y, th)


def response_table(cmd, P, title):
    """명령 크기 칸별 0.10 s 뒤 odom 속도."""
    print(f"\n{title}")
    for key, bins in (("v", [0, 1e-9, 0.005, 0.01, 0.02, 0.04, 0.08, 0.2]),
                      ("w", [0, 1e-9, 0.05, 0.1, 0.2, 0.4, 0.8, 2.0])):
        for lo, hi in zip(bins, bins[1:]):
            sel = []
            for t, m in cmd:
                c = abs(m.linear.x if key == "v" else m.angular.z)
                other = abs(m.angular.z if key == "v" else m.linear.x)
                if lo <= c < hi and (other < 0.05 if key == "v" else other < 0.005):
                    i = bisect.bisect_left(P.ot, t + 0.10)
                    if i < len(P.ot):
                        sel.append(abs(P.ov[i] if key == "v" else P.ow[i]))
            if sel:
                s = np.array(sel)
                print(f"  |{key}cmd| {lo:.3f}~{hi:.3f}: n {len(s):4d}, odom |{key}| p50 {np.median(s):.4f} "
                      f"p90 {np.percentile(s, 90):.4f}, 0인 비율 {np.mean(s < 1e-4):.2f}")


def main() -> None:
    want = {f"{NS}/{x}" for x in ("cmd_vel", "odom", "tf", "plan_kept", "scan", "amcl_pose")}
    once = read("1202_l1_once", want)
    P = Poses(once)
    cmd = once[f"{NS}/cmd_vel"]
    T0 = cmd[0][0]
    comp = read("1202_l1_once_mppi", {f"{NS}/FollowPathMPPI/compute_ms"})[f"{NS}/FollowPathMPPI/compute_ms"]
    ct = [t for t, _ in comp]
    lab = label_cmds(cmd, ct)
    L = legs(once[f"{NS}/plan_kept"], cmd[-1][0] + 1.0)
    leg = L[3]
    gx, gy, gyaw = leg["goal"]
    print(f"구간 {leg['name']} goal ({gx:.3f}, {gy:.3f}, yaw {gyaw:+.2f}), {leg['t0'] - T0:.1f}~{leg['t1'] - T0:.1f} s"
          f"(bag 0 = 첫 cmd_vel), 내접 반지름 {INSC:.3f} m, 외접 {np.max(np.hypot(*FOOT.T)):.4f} m")

    # B1 창 · 자세
    ts = np.arange(leg["t0"], min(leg["t1"], cmd[-1][0]), 0.05)
    dist = np.array([math.hypot(P.map_pose(t)[0] - gx, P.map_pose(t)[1] - gy) for t in ts])
    w0 = float(ts[np.argmax(dist < 0.10)])
    w1 = float(min(leg["t1"], cmd[-1][0]))
    print(f"\n-- B1 멈춤 창 {w0 - T0:.1f}~{w1 - T0:.1f} s ({w1 - w0:.1f} s) --")
    print("  t(s)   map x   map y   yaw   goal거리cm  goal방향(몸 기준)rad  yaw-goalyaw rad")
    for t in np.arange(w0, w1, 5.0):
        x, y, th = P.map_pose(t)
        br = wrap(math.atan2(gy - y, gx - x) - th)
        print(f"  {t - T0:6.1f} {x:.3f} {y:.3f} {th:+.2f}  {math.hypot(gx - x, gy - y) * 100:5.1f}  "
              f"{br:+.2f}  {wrap(th - gyaw):+.2f}")
    sel = [(t, m, lab[i]) for i, (t, m) in enumerate(cmd) if w0 <= t <= w1]
    v = np.array([m.linear.x for _, m, _ in sel])
    w = np.array([m.angular.z for _, m, _ in sel])
    print(f"창 안 명령 {len(sel)}개, 분류 " + str({k: sum(1 for *_, l in sel if l == k) for k in ('mppi', 'rot', 'zero', 'other')}))
    print(f"  v == 0 정확히 {np.mean(v == 0):.2f}, w == 0 정확히 {np.mean(w == 0):.2f}, 둘 다 0 {np.mean((v == 0) & (w == 0)):.2f}")
    nz = np.abs(v[v != 0])
    print(f"  0 아닌 |v|: n {len(nz)}, p50 {np.median(nz):.4f}, p90 {np.percentile(nz, 90):.4f}, max {nz.max():.4f} m/s")
    nzw = np.abs(w[w != 0])
    print(f"  0 아닌 |w|: n {len(nzw)}, p50 {np.median(nzw):.4f}, p90 {np.percentile(nzw, 90):.4f}, max {nzw.max():.4f} rad/s")
    print(f"  v 부호: + {np.sum(v > 0)}, - {np.sum(v < 0)}")
    osel = (P.ot >= w0) & (P.ot <= w1)
    print(f"  odom |v| p50 {np.median(np.abs(P.ov[osel])):.4f} p95 {np.percentile(np.abs(P.ov[osel]), 95):.4f}, "
          f"|w| p50 {np.median(np.abs(P.ow[osel])):.4f} p95 {np.percentile(np.abs(P.ow[osel]), 95):.4f}")
    a, b = P.odom_pose(w0), P.odom_pose(w1)
    ma, mb = P.map_pose(w0), P.map_pose(w1)
    path_len = float(np.sum(np.hypot(np.diff(P.ox[osel]), np.diff(P.oy[osel]))))
    print(f"  odom 이동: 직선 {math.hypot(b[0] - a[0], b[1] - a[1]) * 100:.1f} cm, 누적 {path_len * 100:.1f} cm, "
          f"회전 {b[2] - a[2]:+.2f} rad; map 이동 {math.hypot(mb[0] - ma[0], mb[1] - ma[1]) * 100:.1f} cm "
          f"(차이 = AMCL 보정)")
    am = [(t, m.pose.pose.position.x, m.pose.pose.position.y) for t, m in once[f"{NS}/amcl_pose"] if w0 <= t <= w1]
    print(f"  amcl_pose 갱신 {len(am)}번" + (f", 첫 ({am[0][1]:.3f}, {am[0][2]:.3f}) 끝 ({am[-1][1]:.3f}, {am[-1][2]:.3f})" if am else ""))

    # 작은 명령에 대한 응답(데드밴드)
    response_table([(t, m) for t, m, _ in sel], P, "멈춤 창: 명령 크기별 odom 응답(0.10 s 뒤, 다른 축 작을 때)")
    response_table(cmd, P, "1202_l1_once 전체: 명령 크기별 odom 응답")
    rpp = read("1202_rpp", {f"{NS}/cmd_vel", f"{NS}/odom", f"{NS}/tf", f"{NS}/plan_kept"})
    PR = Poses(rpp)
    response_table(rpp[f"{NS}/cmd_vel"], PR, "1202_rpp 전체: 명령 크기별 odom 응답")
    print("\nRPP가 E-3 15 cm 안에서 낸 0 아닌 v 명령(구간별 최소)과 0.10 s 뒤 odom v:")
    for lg in legs(rpp[f"{NS}/plan_kept"], rpp[f"{NS}/cmd_vel"][-1][0] + 1):
        if not lg["name"].endswith("B"):
            continue
        near = []
        for t, m in rpp[f"{NS}/cmd_vel"]:
            if lg["t0"] <= t < lg["t1"] and m.linear.x != 0:
                x, y, _ = PR.map_pose(t)
                if math.hypot(x - E3[0], y - E3[1]) < 0.15:
                    i = bisect.bisect_left(PR.ot, t + 0.10)
                    near.append((m.linear.x, PR.ov[min(i, len(PR.ov) - 1)]))
        if near:
            mn = min(near, key=lambda p: abs(p[0]))
            print(f"  {lg['name']}: 명령 {len(near)}개, 최소 v {mn[0]:.4f} → odom {mn[1]:.4f}, "
                  f"v 범위 {min(p[0] for p in near):.3f}~{max(p[0] for p in near):.3f}")

    # B2 로그
    log = os.environ.get("LAUNCH_LOG")
    if log and Path(log).exists():
        print("\n-- B2 launch 로그 --")
        for line in Path(log).read_text().splitlines():
            if "Failed to make progress" in line or "Aborting" in line or "Failed to get result" in line:
                st = float(re.search(r"\[(\d+\.\d+)\]", line).group(1))
                x, y, _ = P.map_pose(st)
                tag = "Failed to make progress" if "progress" in line else ("Aborting" if "Abort" in line else "halt")
                if tag != "Aborting":
                    print(f"  {st - T0:7.1f} s {tag}: goal까지 {math.hypot(x - gx, y - gy) * 100:.1f} cm")

    # B3 근사 costmap
    scans = [(t, m) for t, m in once[f"{NS}/scan"] if w0 <= t <= w1]
    pts = np.concatenate([scan_pts(m, P.map_pose(t)) for t, m in scans[::5]])
    x, y, th = P.map_pose((w0 + w1) / 2)
    near = pts[np.hypot(pts[:, 0] - x, pts[:, 1] - y) < 0.25]
    print(f"\n-- B3 scan 점(창 안 scan {len(scans)}개 중 1/5, map 틀) --")
    print(f"로봇 가운데 ({x:.3f}, {y:.3f}) 0.25 m 안 점 {len(near)}개")
    if len(near):
        cells = {}
        for p in near:
            k = (round(p[0] / RES) * RES, round(p[1] / RES) * RES)
            cells[k] = cells.get(k, 0) + 1
        for k, n in sorted(cells.items(), key=lambda kv: -kv[1])[:12]:
            d = math.hypot(k[0] - x, k[1] - y)
            br = wrap(math.atan2(k[1] - y, k[0] - x) - th)
            print(f"  칸 ({k[0]:.3f}, {k[1]:.3f}) 점 {n:3d}, 로봇에서 {d:.3f} m, 몸 기준 방향 {br:+.2f} rad, "
                  f"goal에서 {math.hypot(k[0] - gx, k[1] - gy):.3f} m")
    G = Grid(pts, (gx, gy))
    print(f"근사 비용: 로봇 자세 발자국 {G.foot(x, y, th):.0f} / 가운데 {G.at(x, y):.0f}; "
          f"goal 자세 발자국 {G.foot(gx, gy, gyaw):.0f} / 가운데 {G.at(gx, gy):.0f}")
    print("로봇 → goal 직선(지금 yaw / goal 쪽 yaw / goal yaw)의 발자국 비용과 가운데 비용:")
    hd = math.atan2(gy - y, gx - x)
    for u in np.linspace(0, 1, 6):
        px, py = x + u * (gx - x), y + u * (gy - y)
        print(f"  {u:.1f}: ({px:.3f}, {py:.3f}) 발자국 {G.foot(px, py, th):.0f} / {G.foot(px, py, hd):.0f} / "
              f"{G.foot(px, py, gyaw):.0f}, 가운데 {G.at(px, py):.0f}")

    # B4 같은 반사가 다른 판 E-3 도착 때도 있었나
    print("\n-- B4 E-3 도착 때 goal 0.25 m 안 scan 점(각 판 B 구간 끝 2 s) --")
    for tag in ("1202_rpp", "1202_l1", "1202_l1_once"):
        bb = read(tag, {f"{NS}/{x}" for x in ("cmd_vel", "odom", "tf", "plan_kept", "scan")})
        PP = Poses(bb)
        for lg in legs(bb[f"{NS}/plan_kept"], bb[f"{NS}/cmd_vel"][-1][0] + 1):
            if not lg["name"].endswith("B"):
                continue
            tt = [t for t, _ in bb[f"{NS}/cmd_vel"] if lg["t0"] <= t < lg["t1"]]
            # 도착 = goal 0.12 m 안에 든 첫 때
            arr = next((t for t in tt if math.hypot(PP.map_pose(t)[0] - gx, PP.map_pose(t)[1] - gy) < 0.12), tt[-1])
            sc = [(t, m) for t, m in bb[f"{NS}/scan"] if arr <= t <= arr + 2.0]
            if not sc:
                continue
            q = np.concatenate([scan_pts(m, PP.map_pose(t)) for t, m in sc])
            dd = np.hypot(q[:, 0] - gx, q[:, 1] - gy)
            close = q[dd < 0.25]
            mind = dd.min()
            nearest = q[np.argmin(dd)]
            sw = np.sum(np.hypot(q[:, 0] - 0.50, q[:, 1] - 0.09) < 0.04) / len(sc)
            print(f"  {tag} {lg['name']}: 점 {len(close) / len(sc):.1f}개/scan, goal에서 가장 가까운 점 "
                  f"({nearest[0]:.3f}, {nearest[1]:.3f}) {mind:.3f} m, (0.50, 0.09) 4 cm 안 {sw:.1f}개/scan")

    # B5 critic 근사 비교
    print("\n-- B5 GoalCritic + GoalAngleCritic 근사(멈춤 자세, 56 × 0.05 s) --")
    x, y, th = P.map_pose(w0 + 10.0)
    n = 56
    rows = []
    for vv in np.linspace(-0.05, 0.12, 18):
        for ww in np.linspace(-1.0, 1.0, 41):
            g, a, end = critic_cost(x, y, th, [vv] * n, [ww] * n, (gx, gy), gyaw)
            rows.append((g + a, g, a, vv, ww, end))
    rows.sort()
    stay = critic_cost(x, y, th, [0] * n, [0] * n, (gx, gy), gyaw)
    print(f"자세 ({x:.3f}, {y:.3f}, {th:+.2f}), goal까지 {math.hypot(gx - x, gy - y) * 100:.1f} cm, "
          f"yaw 오차 {wrap(th - gyaw):+.2f} rad")
    print(f"  제자리: Goal {stay[0]:.3f} + GoalAngle {stay[1]:.3f} = {stay[0] + stay[1]:.3f}")
    for tot, g, a, vv, ww, end in rows[:5]:
        print(f"  일정 (v {vv:+.3f}, w {ww:+.2f}): Goal {g:.3f} + Angle {a:.3f} = {tot:.3f}, "
              f"끝 goal거리 {math.hypot(end[0] - gx, end[1] - gy) * 100:.1f} cm")
    # 손 궤적: goal 쪽으로 돌고 가서 goal yaw로 되돌기
    br = wrap(math.atan2(gy - y, gx - x) - th)
    d = math.hypot(gx - x, gy - y)
    k1 = int(abs(br) / 1.0 / 0.05) + 1
    k2 = int(d / 0.12 / 0.05) + 1
    back = wrap(gyaw - (th + br))
    k3 = int(abs(back) / 1.0 / 0.05) + 1
    vs = [0.0] * k1 + [0.12] * k2 + [0.0] * k3
    ws = [math.copysign(abs(br) / (k1 * 0.05), br)] * k1 + [0.0] * k2 + [back / (k3 * 0.05)] * k3
    vs += [0.0] * (n - len(vs))
    ws += [0.0] * (n - len(ws))
    g, a, end = critic_cost(x, y, th, vs[:n], ws[:n], (gx, gy), gyaw)
    print(f"  돌고-가고-돌기(돌 각 {br:+.2f}, 되돌 {back:+.2f}): Goal {g:.3f} + Angle {a:.3f} = {g + a:.3f}, "
          f"끝 goal거리 {math.hypot(end[0] - gx, end[1] - gy) * 100:.1f} cm")


if __name__ == "__main__":
    main()
