import json, math, os, numpy as np, sys
sys.path.insert(0, "/home/ane/ros2camp/wt/dock-wall-align/pode/pode_dock")
from pode_dock import wall as W
S = "/tmp/claude-1000/s/947251910084/scratchpad/b/"
FL = "/home/ane/ros2camp/wt/data-real-1217/results/2026-12-17/real_3robot/fleet/fleet_1223_%s.jsonl"
def load(tag):
    z = np.load(S + tag + ".npz"); return {k: z[k] for k in z.files}
def docks(run, bot):
    out, cur = [], None
    for l in open(FL % run):
        if "DockCmd" not in l and "on_dock_" not in l: continue
        x = json.loads(l)
        if x.get("out") == "DockCmd" and x["robot"] == bot: cur = dict(id=x["dock_id"], t0=x["t"], ph=[]); out.append(cur)
        elif x.get("in") == "on_dock_feedback" and x["args"][0] == bot and cur: cur["ph"].append((x["t"], x["args"][2]))
        elif x.get("in") == "on_dock_result" and x["args"][0] == bot and cur: cur["t1"], cur["ok"], cur["rep"] = x["t"], x["args"][2], x["args"][3:]
    return out
A = -math.pi + np.arange(720) * 0.008738784119486809          # 스캔 틀 각도
def pts(r, lx=-0.017, yaw=math.pi, da=0.0, s=0.0, b=0.0, k=1.0):
    """median 거리 → 몸 기준 점. s = 빔이 회전축에서 옆으로 비낀 거리, b = 거리 치우침, da = 각도별 오차(rad)"""
    a = A + yaw + da; rr = r * k + b
    return np.column_stack((lx + rr * np.cos(a) - s * np.sin(a), rr * np.sin(a) + s * np.cos(a)))
def med(d, t0, t1):
    m = (d["h"][:, 0] >= t0) & (d["h"][:, 0] <= t1); R = d["R"][m].astype(float); R[~np.isfinite(R) | (R < .03)] = np.nan
    import warnings; warnings.simplefilter("ignore")
    v = np.nanmedian(R, axis=0); v[np.isfinite(R).sum(0) < .5 * len(R)] = np.nan
    return v, R
def uv(P, side):
    c, s = math.cos(side), math.sin(side); return P[:, 0] * c + P[:, 1] * s, -P[:, 0] * s + P[:, 1] * c
def fit(P, side, vlo=-.25, vhi=.25, umin=.03, umax=.6, tol=.006, g0=None):
    """강건한 직선: (각도 deg, 거리, 점수, 잔차 mm, v, u, 고른 점)"""
    u, v = uv(P, side); ok = np.isfinite(u) & (u > umin) & (u < umax) & (v > vlo) & (v < vhi); u, v = u[ok], v[ok]
    best, bb = -1, None
    for i in range(0, len(u), 3):
        dv = v - v[i]
        for j in range(0, len(u), 4):
            if dv[j] < .05: continue
            k = (u[j] - u[i]) / dv[j]
            if abs(k) > .5: continue
            n = np.abs(u - u[i] - k * dv) < tol
            if n.sum() > best: best, bb = n.sum(), n
    if bb is None: return None
    for _ in range(3):
        k, c = np.polyfit(v[bb], u[bb], 1); bb = np.abs(u - c - k * v) < tol
    return math.degrees(math.atan(k)), c * math.cos(math.atan(k)), int(bb.sum()), (u - c - k * v)[bb].std() * 1000, v, u, bb
SIDES = dict(front=0., left=math.pi / 2, back=math.pi, right=-math.pi / 2)
