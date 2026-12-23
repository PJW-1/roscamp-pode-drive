"""스캔마다의 자세 + 네 벽의 방향 · 자리 + 라이다 왜곡을 한꺼번에 맞춘다: calib.py <tag,tag..> <모형> [걸러낼 조건]
모형 글자: k 배율, b 거리 더함, s 빔이 축에서 비낀 거리, 1 각도 오차 1차(편심), 2 2차, 3 3차, n 가까운 거리 더함 exp(-r/0.1), w 벽 방향, m 옆 이동
벽 각도 기준: 서쪽 벽 0. 값은 반시계 +(도)."""
from common import *
import warnings, functools; print = functools.partial(print, flush=True); warnings.simplefilter("ignore")
FACE = np.array([-.006, 1.986, -.006, .986])
THIN = 3
def read(tags, step=1, sel=None):
    H, D, sid, n0, src = [], [], [], 0, []
    for q, t in enumerate(tags):
        z = np.load(S + f"pts_{t}.npz"); h, n, dd = z["H"], z["n"], z["D"].astype(float); c = np.r_[0, np.cumsum(n)]
        for i in range(0, len(h), step):
            x = dd[c[i]:c[i + 1]][i % THIN::THIN]
            if len({*x[:, 2].astype(int)}) < 2 or abs(h[i, 5]) > .4 or (sel and not sel(h[i])): continue
            H.append(h[i]); D.append(x); sid.append(np.full(len(x), n0)); src.append(q); n0 += 1
    return np.array(H), np.concatenate(D), np.concatenate(sid), np.array(src)
def names(model):
    g = []
    for c in model: g += dict(k=["k"], b=["b"], s=["s"], n=["bn"], w=["aN", "aE", "aS"], p=["pE", "pN"], i=["inc"], c=["bc"], t=["tl"], **{str(i): [f"c{i}", f"s{i}"] for i in (1, 2, 3, 4)})[c]
    return g
def resid(p, pose, D, sid, g, robust=True):
    q = dict(zip(g, p)); a0 = A[D[:, 0].astype(int)] + math.pi; r = D[:, 1]
    e = sum(q.get(f"c{i}", 0) * np.cos(i * a0) + q.get(f"s{i}", 0) * np.sin(i * a0) for i in (1, 2, 3, 4)); a = a0 + e
    rr = r * (1 + q.get("k", 0)) + q.get("b", 0) + q.get("bn", 0) * np.exp(-r / .1); s = q.get("s", 0)
    X = -.017 + rr * np.cos(a) - s * np.sin(a); Y = rr * np.sin(a) + s * np.cos(a)
    c_, s_ = np.cos(D[:, 5]), np.sin(D[:, 5]); X, Y = D[:, 3] + c_ * X - s_ * Y, D[:, 4] + s_ * X + c_ * Y
    P = pose[sid]; c, s_ = np.cos(P[:, 2]), np.sin(P[:, 2]); gx, gy = P[:, 0] + c * X - s_ * Y, P[:, 1] + s_ * X + c * Y
    w = D[:, 2].astype(int); ew = w < 2; ang = np.array([0, q.get("aE", 0), q.get("aS", 0), q.get("aN", 0)])[w]; pos = (FACE + np.array([0, q.get("pE", 0), 0, q.get("pN", 0)]))[w]
    # 벽이 반시계로 ang만큼 돌았다. 회전 중심은 각 벽의 가운데
    res = np.where(ew, (gx - pos) * np.cos(ang) + (gy - .49) * np.sin(ang), (gy - pos) * np.cos(ang) - (gx - .99) * np.sin(ang))
    J = np.column_stack((np.where(ew, 1., 0), np.where(ew, 0, 1.), np.where(ew, -(gy - P[:, 1]), gx - P[:, 0])))
    return res, J, (gx, gy, a, rr)
def solve(H, D, sid, model, it=8, w0=.004, verbose=False):
    g = names(model); p = np.zeros(len(g)); pose = H[:, 1:4].copy(); n = len(H)
    for _ in range(it):
        r, J, aux = resid(p, pose, D, sid, g); W = 1 / (1 + (r / w0) ** 2)
        G = np.empty((len(r), len(g)))
        for j in range(len(g)):
            h = 1e-5; q = p.copy(); q[j] += h; G[:, j] = (resid(q, pose, D, sid, g)[0] - r) / h
        acc = lambda v: np.stack([np.bincount(sid, v[:, i], n) for i in range(v.shape[1])], 1)
        Hpp = np.stack([acc(W[:, None] * J * J[:, [i]]) for i in range(3)], 1) + 1e-6 * np.eye(3); bp = acc(W[:, None] * J * r[:, None])
        if len(g):
            Hpg = np.stack([acc(W[:, None] * G * J[:, [i]]) for i in range(3)], 1); Hgg = G.T @ (W[:, None] * G); bg = G.T @ (W * r)
            K = np.linalg.solve(Hpp, Hpg); Sg = Hgg - np.einsum("nij,nik->jk", Hpg, K); rhs = bg - np.einsum("nij,ni->j", Hpg, np.linalg.solve(Hpp, bp[..., None])[..., 0])
            dg = -np.linalg.solve(Sg + 1e-9 * np.eye(len(g)), rhs); p = p + dg
            dp = -np.linalg.solve(Hpp, (bp + Hpg @ dg)[..., None])[..., 0]
        else: dp = -np.linalg.solve(Hpp, bp[..., None])[..., 0]
        pose = pose + dp
    r, J, aux = resid(p, pose, D, sid, g); return g, p, pose, r, aux
UN = dict(k=100, b=1e3, s=1e3, bn=1e3, pE=1e3, pN=1e3)
def show(g, p): return " ".join(f"{n}={v * UN.get(n, 180 / math.pi):+.2f}" for n, v in zip(g, p))
if __name__ == "__main__":
    tags = sys.argv[1].split(","); H, D, sid, src = read(tags, int(sys.argv[3]) if len(sys.argv) > 3 else 1)
    print(tags, "scans", len(H), "pts", len(D), "heading hist(45deg)", np.histogram(np.degrees(H[:, 3]) % 360, np.arange(0, 361, 45))[0])
    for m in sys.argv[2].split(","):
        g, p, pose, r, _ = solve(H, D, sid, m.replace("0", "")); a = np.abs(r)
        # 자세를 덩이 여섯으로 나눠 흔들림
        ps = []
        if g:
            for j in range(4):
                keep = (np.arange(len(H)) * 4 // len(H)) != j; km = keep[sid]; ren = np.cumsum(keep) - 1
                ps.append(solve(H[keep], D[km], ren[sid[km]], m, it=5)[1])
            sd = np.std(ps, 0) * math.sqrt(3)
        print(f"  {m:8s} med|r| {np.median(a) * 1000:.2f} mm p90 {np.percentile(a, 90) * 1000:.1f} cost {np.mean(np.log1p((r / .004) ** 2)):.4f} |", show(g, p), "| sd", show(g, sd).replace("+", "") if g else "")
