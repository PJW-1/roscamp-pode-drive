"""거리 오차 f(거리) 하나만 두고(방향 항 없음) 옆벽 · 앞벽 각도를 각각 따로 맞춘다. 두 벽이 서로 맞아야 한다는 조건은 넣지 않는다.
창을 라이다 발밑에 대칭으로 자른 맞춤(모형 없음)도 같이 낸다."""
from common import *
import warnings; warnings.simplefilter("ignore")
from scipy.optimize import least_squares
KN = np.array([.075, .085, .10, .12, .15, .20, .30, .60])
def get(tag):
    run, b = tag.split("_"); d = load(tag); out = []
    for k in docks(run, "pode" + b):
        if not k.get("ok") or k["id"][0] == "P": continue
        m, R = med(d, k["t1"] + .5, k["t1"] + 4); ok = np.isfinite(m); P = pts(m); a0 = A + math.pi; walls = {}
        for s, um in (("right", .16), ("front", .62)):
            f = fit(P[ok], SIDES[s], umax=um); u, v = uv(P, SIDES[s]); kk = math.tan(math.radians(f[0])); c = f[1] / math.cos(math.radians(f[0]))
            q = ok & (np.abs(v) < .25) & (np.abs(u - c - kk * v) < .022) & (v > (-.115 if s == "right" else -.25)); walls[s] = (a0[q], m[q], f[0], f[1])
        # 모형 없는 대칭 창: 몸 축이 아니라 라이다 발(v = -1.7 cm / 0) 가운데
        def sym(r):
            Q = pts(r); g = np.isfinite(r); o = []
            for s, v0, h, um in (("right", -.017, .085, .16), ("front", 0, .085, .35)):
                u, v = uv(Q[g], SIDES[s]); q = (np.abs(v - v0) < h) & (u > .05) & (u < um)
                if q.sum() < 12: o.append(np.nan); continue
                md = np.median(u[q]); q &= np.abs(u - md) < .025; z = np.polyfit(v[q], u[q], 1); o.append(math.degrees(math.atan(z[0])))
            return o
        ss = np.array([sym(r) for r in R]); out.append((k, walls, np.nanmean(ss, 0), np.nanstd(ss, 0) / math.sqrt(len(ss) / 4)))
    return out
def model(x, W_, nf, per):
    """잰 거리 - (곧은 벽까지의 거리 + f). 거리 쪽으로 재므로 점이 한곳에 모이는 거짓 해가 없다"""
    fk = x[:nf]; res = []; j = nf
    for a, r, _, _ in W_:
        th, D = x[j], x[j + 1]; j += 2; s = per[len(res)]; n = s - th      # 몸이 +th 돌면 벽 수직은 몸 기준 -th
        t = (D + .017 * math.cos(n)) / np.cos(a - n); res.append((r - t - np.interp(t, KN, fk)) * np.cos(a - n) * 1000)
    return np.concatenate(res)
def solve(docks_, fixed=None):
    W_, per = [], []
    for _, w, _, _ in docks_:
        for s in ("right", "front"): W_.append(w[s]); per.append(SIDES[s])
    x0 = [q for w in W_ for q in (math.radians(w[2]), w[3])]; nf = len(KN)
    if fixed is None: r = least_squares(lambda x: np.r_[model(x, W_, nf, per), 300 * np.diff(x[:nf], 2), 3000 * x[nf - 1]], np.r_[np.zeros(nf), x0], loss="soft_l1", f_scale=1.5, x_scale="jac")
    else: r = least_squares(lambda y: model(np.r_[fixed, y], W_, nf, per), x0, loss="soft_l1", f_scale=1.5, x_scale="jac")
    x = r.x if fixed is None else np.r_[fixed, r.x]; return x[:nf], np.degrees(x[nf::2]).reshape(-1, 2), np.median(np.abs(model(x, W_, nf, per)))
if __name__ == "__main__":
    T = {t: get(t) for t in ("c1b_1", "c2c_1", "c2c_3")}; F = {t: solve(T[t])[0] for t in T}
    print("거리 오차(mm, 읽은 거리 cm:", KN * 100, ")"); [print(" ", t, np.round(F[t] * 1000, 1)) for t in F]
    for t in T:
        tests = [("같은 판 f", F[t])] + ([("다른 판 f", F["c1b_1" if t == "c2c_1" else "c2c_1"])] if t.endswith("_1") else [])
        G = [solve(T[t], f) for _, f in tests]
        for i, (k, w, s, e) in enumerate(T[t]):
            print(f"{t} {k['id']:8s} 원래 옆 {w['right'][2]:+5.2f} 앞 {w['front'][2]:+5.2f} 차 {w['front'][2] - w['right'][2]:+5.2f} | 대칭 창 옆 {s[0]:+5.2f}±{e[0]:.2f} 앞 {s[1]:+5.2f}±{e[1]:.2f}", *[f"| {n} 옆 {g[1][i, 0]:+5.2f} 앞 {g[1][i, 1]:+5.2f} 차 {g[1][i, 1] - g[1][i, 0]:+5.2f} (남음 {g[2]:.1f}mm)" for (n, _), g in zip(tests, G)])
