"""곧은 벽 + 다른 판에서 잰 거리 오차 f + 뒤쪽 가림만으로 도킹 노드 fit_wall이 얼마나 틀리는지 계산. 끝에 smooth 민감도와 바퀴 전진 견줌"""
import range_fix as RF
from range_fix import *
T = {t: get(t) for t in ("c1b_1", "c2c_1", "c2c_3")}; F = {t: solve(T[t])[0] for t in T}
def synth(f, side, D, back, fwd=.25, th=0.):
    a = A + math.pi; s = SIDES[side]; n = s - th; c = np.cos(a - n); t = np.where(c > .1, (D + .017 * math.cos(n)) / np.where(c > .1, c, 1), np.nan)
    P0 = np.column_stack((-.017 + t * np.cos(a), t * np.sin(a))); v = uv(P0, s)[1]; t[(v < back) | (v > fwd)] = np.nan
    r = t + np.interp(t, KN, f); return pts(r)[np.isfinite(r)]
nd = lambda P, s, mx=.25: (lambda x: math.degrees(x.angle) if x else float("nan"))(W.fit_wall(P, SIDES[s]))
print("몸이 똑바를 때(0도) fit_wall이 내는 값. 거리 오차는 다른 판에서 잰 것")
for nm, f in (("pode1(c1b)", F["c1b_1"]), ("pode1(c2c)", F["c2c_1"]), ("pode3", F["c2c_3"])):
    print(f" {nm}: 옆벽 9.7cm 뒤 -11cm에서 가림 {nd(synth(f, 'right', .097, -.11), 'right'):+.2f} · 뒤 -9.5cm {nd(synth(f, 'right', .097, -.095), 'right'):+.2f} · 가림 없음 {nd(synth(f, 'right', .097, -.25), 'right'):+.2f} | 앞벽 24.5cm(옆벽에서 잘림 -9cm) {nd(synth(f, 'front', .245, -.09), 'front'):+.2f} | 대칭 창 ±8.5cm {np.degrees(np.arctan(np.polyfit(*(lambda u, v: (v[np.abs(v + .017) < .085], u[np.abs(v + .017) < .085]))(*uv(synth(f, 'right', .097, -.11), SIDES['right'])), 1)[0])):+.2f}")
print("몸이 실제로 +2도일 때 pode1 옆벽:", " ".join(f"{D * 100:.1f}cm {nd(synth(F['c1b_1'], 'right', D, -.11, th=math.radians(2)), 'right'):+.2f}" for D in (.085, .09, .097, .105, .12, .15)))
print("f의 매끄러움 세기를 바꿀 때 끝 방향(옆 / 앞)")
src = open("range_fix.py").read()
for w in ("100", "1000", "3000"):
    ns = {}; exec(compile(src.replace("300 * np.diff", w + " * np.diff").split("if __name__")[0], "x", "exec"), ns)
    for t in T: x = ns["solve"](T[t]); print(" ", w, t, " ".join(f"{k[0]['id'][:4]} {q[0]:+.2f}/{q[1]:+.2f}" for k, q in zip(T[t], x[1])), "f", np.round(x[0] * 1000, 1), f"남음 {x[2]:.1f}")
print("앞벽으로 곧게 가는 단계(MOVE_WALL): 바퀴 전진과 라이다 앞 거리 줄어든 양(mm), f가 말하는 차이")
for t in T:
    run, b = t.split("_"); d = load(t); o = d["odom"]
    for k in docks(run, "pode" + b):
        if not k.get("ok") or k["id"][0] == "P": continue
        ph = [(p, x) for x, p in k["ph"]]; n = {p: x for p, x in ph}
        if "MOVE_WALL" not in n or "TURN_SIDE" not in n: continue
        def fr(t0, t1):
            m, _ = med(d, t0, t1); ang = (np.degrees(A) + 360) % 360 - 180; P = pts(m); q = np.abs((np.degrees(A) + 360) % 360 - 180) < 200
            aa = (np.degrees(A) + 180 + 180) % 360 - 180; return np.nanmedian((m * np.cos(np.radians(aa)))[np.abs(aa) < 12])
        a, e = n["MOVE_WALL"], n["TURN_SIDE"]; oo = lambda t0, t1: np.median(o[(o[:, 0] > t0) & (o[:, 0] < t1), 2:4], 0)
        r0, r1 = fr(a - .25, a + .02), fr(e - .1, e + .12); w = np.hypot(*(oo(e - .02, e + .12) - oo(a - .25, a)))
        print(f"  {t} {k['id']:8s} 라이다 {r0 * 1000:.0f} → {r1 * 1000:.0f} ({(r0 - r1) * 1000:.0f}), 바퀴 {w * 1000:.0f}, 바퀴 - 라이다 {(w - r0 + r1) * 1000:+.0f}, f 차이 {(np.interp(r1, KN, F[t]) - np.interp(r0, KN, F[t])) * 1000:+.0f}")
