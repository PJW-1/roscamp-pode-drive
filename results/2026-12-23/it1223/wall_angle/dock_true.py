"""도킹해 선 자세마다: 벽 하나씩만 써서 잰 몸 방향(원래 값 / 보정 값). 0 = 그 벽에 똑바름, 반시계 +"""
from common import *
import warnings; warnings.simplefilter("ignore")
from calib import solve, read, show
import segs as G
BASE = {"WORK": 90, "OUTBOUND": 180, "P-1": 90, "P-2": 90, "P-3": 90}
MODEL = sys.argv[1] if len(sys.argv) > 1 else "wbps1n"
def corr(r, q):
    a0 = A + math.pi; e = sum(q.get(f"c{i}", 0) * np.cos(i * a0) + q.get(f"s{i}", 0) * np.sin(i * a0) for i in (1, 2, 3, 4)); s = q.get("s", 0)
    rr = r + q.get("b", 0) + q.get("bn", 0) * np.exp(-r / .1); a = a0 + e
    return np.column_stack((-.017 + rr * np.cos(a) - s * np.sin(a), rr * np.sin(a) + s * np.cos(a)))
def one(P, pose, w, lo=.04, hi=None, rlim=9, tol=.012):
    """벽 w에 붙은 점으로 직선 → 몸 방향(벽 기준 deg)과 점 수, 폭"""
    c, s = math.cos(pose[2]), math.sin(pose[2]); X = pose[0] + c * P[:, 0] - s * P[:, 1]; Y = pose[1] + s * P[:, 0] + c * P[:, 1]
    u, al = (X, Y) if w < 2 else (Y, X); L = .98 if w < 2 else 1.98; f = (-.006, 1.986, -.006, .986)[w]
    m = (np.abs(u - f) < .035) & (al > lo) & (al < (hi or L - .04)) & (np.hypot(P[:, 0], P[:, 1]) < rlim)
    if w == 2: m &= (np.abs(X - .25) > .035) & (np.abs(X - .51) > .035)
    if m.sum() < 15: return None
    for _ in range(4):
        k, b = np.polyfit(al[m], u[m], 1); m2 = m & (np.abs(u - b - k * al) < tol)
        if m2.sum() < 15: return None
        m = m2; tol = max(.006, tol * .7)
    n = m.sum(); sd = math.degrees((u[m] - b - k * al[m]).std() / (al[m].std() * math.sqrt(max(1, n / 4))))
    # 그림 속 벽이 기운 각 = 자세 각의 틀린 몫의 반대
    tilt = -math.atan(k) if w < 2 else math.atan(k)
    return math.degrees(pose[2] - tilt), n, np.ptp(al[m]), sd
if __name__ == "__main__":
    cal = {}
    for p, tags in (("1", ["c1b_1", "c2c_1"]), ("2", ["c1b_2", "c2c_2"]), ("3", ["c2c_3"])):
        H, D, sid, _ = read(tags, 4); g, x, *_ = solve(H, D, sid, MODEL); cal[p] = dict(zip(g, x)); print(p, show(g, x))
    for run, b in (("c2c", "1"), ("c2c", "3"), ("c2c", "2"), ("c1b", "1"), ("c1b", "2")):
        d = load(f"{run}_{b}")
        for k in docks(run, "pode" + b):
            if not k.get("ok"): continue
            m, R = med(d, k["t1"] + .5, k["t1"] + 4); ok = np.isfinite(m); P0 = pts(m)[ok]; L = G.locate(P0); q = cal[b]; P1 = corr(m, q)[ok]; pose = np.array(L[1:]); th = BASE[k["id"]]
            print(f"{run} pode{b} {k['id']:8s} {k['t1'] - 1.798e9:.0f} pose({pose[0]:.3f},{pose[1]:.3f},{(math.degrees(pose[2]) - th + 180) % 360 - 180:+.1f})")
            for nm, P in (("원래", P0), ("보정", P1)):
                row = []
                for w in range(4):
                    v = one(P, pose, w); row.append(f"{'서동남북'[w]} {(v[0] - th + 180) % 360 - 180:+5.2f}±{v[3]:.2f}(n{v[1]},{v[2]:.2f}m)" if v else f"{'서동남북'[w]}   -              ")
                print("    ", nm, " ".join(row))
