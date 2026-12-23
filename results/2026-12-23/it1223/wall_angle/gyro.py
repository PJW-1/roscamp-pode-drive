"""라이다 벽 각도와 별개로: 앞벽(마커 벽)을 보고 멈춘 때 각도 + 그 뒤 돈 각도(자이로 · 바퀴) → 끝난 자세의 방향. 자이로 배율은 판 전체 회전으로 맞춘다"""
from common import *
import warnings; warnings.simplefilter("ignore")
def integ(I): dt = np.r_[0, np.diff(I[:, 1])]; dt[(dt < 0) | (dt > .5)] = 0; return np.cumsum(I[:, 2] * dt)
for run, b in (("c1b", "1"), ("c2c", "1"), ("c2c", "3")):
    d = load(f"{run}_{b}"); o = d["odom"]; to = o[:, 1]; uo = np.unwrap(o[:, 4]); z = np.load(S + f"pts_{run}_{b}.npz")["H"]; tz, th = z[:, 0] + .05, np.unwrap(z[:, 3])
    slow = np.abs(z[:, 5]) < .05; src = {"바퀴": (to, uo)}
    if len(d["imu"]): src["자이로"] = (d["imu"][:, 1], integ(d["imu"]))
    cal = {}
    for n, (t, y) in src.items():
        yy = np.interp(tz, t, y); J = np.column_stack((yy, tz - tz[0], np.ones(len(tz)))); m = slow.copy()
        for _ in range(5): x = np.linalg.lstsq(J[m], th[m], rcond=None)[0]; r = th - J @ x; m = slow & (np.abs(r) < math.radians(8))
        cal[n] = x; print(f"{run} pode{b} {n}: 배율 {x[0]:.4f} 치우침 {math.degrees(x[1]) * 60:.2f} 도/분, 남은 차 {math.degrees(r[m].std()):.2f} 도, 판 회전 범위 {math.degrees(np.ptp(yy)):.0f} 도")
    for k in docks(run, "pode" + b):
        if not k.get("ok") or k["id"][0] == "P": continue
        ph = dict((p, t) for t, p in k["ph"]); a = [t for t, p in k["ph"] if p == "ALIGN_WALL"][0]
        off = np.median(o[:, 0] - o[:, 1])     # 받은 시각 - 로봇 시계
        def heads(t0, t1, sides):
            m, R = med(d, t0, t1); ok = np.isfinite(m); P = pts(m)[ok]; return {s: fit(P, SIDES[s]) for s in sides}, len(R)
        f0, n0 = heads(a - .5, a - .02, ["front"]); f1, n1 = heads(k["t1"] + .5, k["t1"] + 4, ["right", "front"])
        if not f0["front"]: print("앞벽 없음"); continue
        row = f"  {k['id']:8s} 앞벽(마커 벽) {f0['front'][0]:+5.2f} ({f0['front'][1] * 100:.1f}cm, {n0}장)"
        turn90 = 90 * (1 if k["id"] == "OUTBOUND" else 1)
        for n, (t, y) in src.items():
            at = lambda u, v: np.median(y[(t > u - off) & (t < v - off)])
            dy = math.degrees(at(k["t1"] + .5, k["t1"] + 3) - at(a - .4, a - .05)); s = cal[n]; adj = dy * s[0] + math.degrees(s[1]) * (k["t1"] + 1.7 - a)
            row += f" | {n} {dy:+7.2f} (배율 뒤 {adj:+7.2f}) → 끝 방향 {f0['front'][0] + adj - turn90:+5.2f}"
        fr = f1["front"]
        print(row, f"| 라이다 옆벽 {f1['right'][0]:+5.2f} 앞벽 {fr[0]:+5.2f} ({fr[1]*100:.0f}cm)")
