"""달리는 중의 스캔도 바퀴 기록으로 펴서 네 벽(직선)에 붙은 점만 모은다: track.py <tag> → pts_<tag>.npz
벽 번호 0 서 1 동 2 남 3 북. 라이다 보정은 하지 않은 원래 값(빔 번호, 거리)을 남긴다."""
from common import *
import io, contextlib
argv = sys.argv; tag = argv[1]; sys.argv = [argv[0]]
import segs as G
d = load(tag); o = d["odom"]; hd = d["h"]; to, ox, oy, oth = o[:, 1], o[:, 2], o[:, 3], np.unwrap(o[:, 4])
if abs(np.median(o[:, 0] - o[:, 1])) > 5: raise SystemExit("시계 어긋남")
FACE = [(0, -.006), (0, 1.986), (1, -.006), (1, .986)]
def deskew(P, idx, t0):
    tau = t0 + .1 * (1 - idx / 720.); q = lambda v: np.interp(tau, to, v); b = [np.interp(t0, to, v) for v in (ox, oy, oth)]
    c, s = math.cos(b[2]), math.sin(b[2]); dx, dy = q(ox) - b[0], q(oy) - b[1]; dth = q(oth) - b[2]
    tx, ty = c * dx + s * dy, -s * dx + c * dy
    return tx, ty, dth
def assoc(X, Y, tol):
    w = np.full(len(X), -1); 
    inx = (X > .04) & (X < 1.94); iny = (Y > .04) & (Y < .94)
    w[(np.abs(X - FACE[0][1]) < tol) & iny] = 0; w[(np.abs(X - FACE[1][1]) < tol) & iny] = 1
    par = (np.abs(X - .25) < .035) | (np.abs(X - .51) < .035)
    w[(np.abs(Y - FACE[2][1]) < tol) & inx & ~par] = 2; w[(np.abs(Y - FACE[3][1]) < tol) & inx] = 3
    return w
def refine(p, P):
    for tol in (.08, .05, .035, .03, .03):
        c, s = math.cos(p[2]), math.sin(p[2]); X = p[0] + c * P[:, 0] - s * P[:, 1]; Y = p[1] + s * P[:, 0] + c * P[:, 1]; w = assoc(X, Y, tol)
        ew, ns = (w == 0) | (w == 1), w >= 2
        if ew.sum() < 25 or ns.sum() < 25: return None
        r = np.where(ew, X - np.where(w == 0, -.006, 1.986), Y - np.where(w == 2, -.006, .986)); m = w >= 0
        J = np.column_stack((ew, ns, np.where(ew, -(Y - p[1]), X - p[0])))[m].astype(float)
        dp = np.linalg.lstsq(J, -r[m], rcond=None)[0]; p = p + dp
    return p, w, np.sqrt(np.mean(r[m] ** 2))
pose = None; lastk = None; rec = []; bad = 0; tried = 0; lastpose = None
def od(t): return np.array([np.interp(t, to, v) for v in (ox, oy, oth)])
for k in range(len(hd)):
    t0 = hd[k, 1]
    if t0 < to[0] or t0 > to[-1] - .3: continue
    r = d["R"][k].astype(float); ok = np.isfinite(r) & (r > .05); idx = np.flatnonzero(ok)
    if len(idx) < 250: continue
    P = pts(r)[ok]; tx, ty, dth = deskew(P, idx, t0); c, s = np.cos(dth), np.sin(dth)
    P = np.column_stack((tx + c * P[:, 0] - s * P[:, 1], ty + s * P[:, 0] + c * P[:, 1])); now = od(t0)
    if pose is None:
        if k % 15: continue
        tried += 1
        if tried > 60: break
        L = G.locate(P)
        if L[0] > .014: continue
        pose, last = np.array(L[1:]), now
    dw = now - last; c, s = math.cos(pose[2] - last[2]), math.sin(pose[2] - last[2])
    g = np.array([pose[0] + c * dw[0] - s * dw[1], pose[1] + s * dw[0] + c * dw[1], pose[2] + dw[2]])
    # 거의 안 움직였으면 10장에 1장만
    f = refine(g, P)
    if f is None or f[2] > .014 or np.hypot(*(f[0][:2] - g[:2])) > .06:
        bad += 1
        if bad > 40: pose = None; bad = 0
        continue
    bad = 0; pose, w, rms = f; last = now
    if lastpose is not None and math.hypot(*(pose[:2] - lastpose[:2])) < .01 and abs(pose[2] - lastpose[2]) < math.radians(1.5) and k - lastk < 100: continue
    lastpose, lastk = pose.copy(), k; q = w >= 0; n = q.sum()
    om = np.interp(t0 + .05, to, o[:, 6]); v = np.interp(t0 + .05, to, o[:, 5])
    rec.append((np.r_[t0, pose, v, om, rms], np.column_stack((idx[q], r[idx[q]], w[q], tx[q], ty[q], dth[q]))))
if rec:
    np.savez_compressed(S + "pts_" + tag, H=np.array([a for a, _ in rec]), n=np.array([len(b) for _, b in rec]), D=np.concatenate([b for _, b in rec]).astype(np.float32))
print(tag, "scans", len(hd), "kept", len(rec), "rms", np.round(np.median([a[6] for a, _ in rec]) * 1000, 1) if rec else "")
