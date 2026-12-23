"""선생 규칙이 마지막으로 세운 뒤 로봇이 얼마나 빨리 떠나는지. 이미 있는 평가 기록만 읽음, Isaac 불필요.

앞쪽 256대(rollouts.npz) 가운데 규칙이 세운 스텝이 0.5 s 이상이고 성공했거나 사람과 부딪힌 판만 센다.
사용: python leave_time.py <xcross 평가 폴더>...
"""
import os
import sys

import numpy as np

MIN_WAIT_S, GO_M, FIRST_S = 0.5, 0.16, 3.0


def leave(d: str) -> dict:
    ep, ro = np.load(os.path.join(d, "episodes.npz")), np.load(os.path.join(d, "rollouts.npz"))
    keys, kinds = [str(x) for x in ep["keys"]], [str(x) for x in ep["hit_kinds"]]
    row = {int(e): i for i, e in reversed(list(enumerate(ep["env"])))}  # env 마다 첫 판
    dt, hold, done, v, xy = float(ro["dt"]), ro["blocked"], ro["done"], ro["cmd"][..., 0], ro["pose"][..., :2]
    out = {k: {"n": 0, "never": 0, "go_s": [], "v": []} for k in ("success", "person")}
    for e in range(hold.shape[1]):
        end = int(np.argmax(done[:, e])) if done[:, e].any() else len(done) - 1
        held = np.nonzero(hold[: end + 1, e])[0]
        if len(held) * dt < MIN_WAIT_S - 1e-9 or held[-1] + 1 > end:
            continue
        code = keys[ep["code"][row[e]]]
        if code == "collision" and kinds[ep["hit_kind"][row[e]]] == "mover":
            code = "person"
        if code not in out:
            continue
        at, r = int(held[-1]), out[code]
        far = np.linalg.norm(xy[at : end + 1, e] - xy[at, e], axis=1) >= GO_M - 1e-9  # 끝난 스텝도 옮기기 전 자세
        r["n"] += 1
        r["never"] += not far.any()
        r["go_s"] += [int(np.argmax(far)) * dt] if far.any() else []
        first = v[at + 1 : min(at + 1 + round(FIRST_S / dt), end), e]  # 끝난 스텝의 명령은 초기화된 값이라 뺌
        r["v"] += [float(first.mean())] if len(first) else []
    return out


def show(d: str) -> None:
    for k, r in leave(d).items():
        if r["n"]:
            go = np.round(np.percentile(r["go_s"], [10, 50, 90]), 2) if r["go_s"] else "-"
            v = f"{np.median(r['v']):.3f}" if r["v"] else "-"
            print(f"{os.path.basename(os.path.normpath(d))} {k}: n {r['n']}, {GO_M} m after the last hold p10/50/90 {go} s, never "
                  f"{r['never']}, mean commanded v in the first {FIRST_S:.0f} s (or until the end) median {v} m/s")


if __name__ == "__main__":
    for d in sys.argv[1:]:
        show(d)
