"""선생 규칙이 세우는 동안과 풀어 주는 때에 사람이 카메라의 화각 안에 있었는지. rollouts.npz 만 읽음, Isaac 불필요.

정책이 선생을 따라 배우려면 선생이 출발을 정하는 자리에서 정책도 사람을 볼 수 있어야 한다
(docs/rl_band_memory_2026-12-23.md 덧붙임, docs/rl_band_teacher16_2026-12-23.md).
참 위치와 vision_sim 의 화각 · 거리로 셈한다: 가림, 늦음, 놓침은 넣지 않으므로 정책이 실제로 보는 것보다 좋게 나온다.
기다림 = 첫 에피소드에서 세운 스텝이 0.5 s 이상. 풀어 준 때 = 마지막으로 세운 스텝의 다음 스텝 (끝까지 세우고 있었으면 없음).
스텝 i 의 판단은 물리 전 상태로 하고 rollouts 에는 물리 뒤 상태가 적히므로 (끝난 스텝의 사람 자리는 다음 에피소드의 것), 스텝 i 의
판단은 i - 1 의 자세와 사람 자리로 본다.

사용: python band_seen.py <out.json> <min share> <평가 폴더>...
      풀어 준 때 화각 안이던 비율이 폴더마다 min share 이상이고 풀어 준 때가 MIN_RELEASES 개 이상이면 0, 아니면 1.
"""

from __future__ import annotations

import json
import math
import os
import sys

import numpy as np
import torch

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import vision_sim as vsim  # noqa: E402

PERSON_R = 0.04
FOV_HALF = math.radians(sum(vsim.FOV_HALF_DEG) / 2)
MIN_WAIT_S = 0.5
MIN_RELEASES = 30


def in_view(pose, person) -> np.ndarray:
    """(n, 3), (n, 2) -> (n,): 사람의 가장 가까운 표면 점이 화각과 거리 안."""
    n = len(pose)
    p, c = torch.as_tensor(pose, dtype=torch.float32), torch.as_tensor(person, dtype=torch.float32)[:, None]
    zero = torch.zeros(n, 1)
    return vsim.candidate_truth(p[:, :2], p[:, 2], c, zero, torch.zeros(n, 1, 2), zero + PERSON_R, zero < 1,
                                torch.full((n, 360), math.inf), torch.full((n,), FOV_HALF))[2][:, 0].numpy()


def seen(d: str) -> dict:
    z = np.load(os.path.join(d, "rollouts.npz"))
    dt, hold, done, pose, person = float(z["dt"]), z["blocked"], z["done"], z["pose"], z["mover_xy"][:, :, 0]
    waits, held, held_in, release, unseen = 0, 0, 0, [], []
    for e in range(hold.shape[1]):
        end = int(np.argmax(done[:, e])) if done[:, e].any() else len(done) - 1
        idx = np.nonzero(hold[: end + 1, e])[0]
        if len(idx) * dt < MIN_WAIT_S - 1e-9:
            continue
        waits += 1
        vis = in_view(pose[: end + 1, e], person[: end + 1, e])
        held += len(idx)
        held_in += int(vis[np.maximum(idx - 1, 0)].sum())
        at = int(idx[-1])  # 풀어 준 스텝 at + 1 의 판단에 쓴 상태
        if at + 1 > end:
            continue
        release.append(bool(vis[at]))
        before = np.nonzero(vis[: at + 1])[0]
        unseen.append((at - int(before[-1])) * dt if len(before) else math.inf)
    n = len(release)
    return {"waits": waits, "held_steps": held, "held_in_view": held_in, "releases": n, "releases_in_view": sum(release),
            "share": sum(release) / n if n else 0.0, "unseen_s_median": float(np.median(unseen)) if n else None}


def main(argv) -> int:
    if len(argv) < 4:
        print(__doc__)
        return 2
    bar = float(argv[2])
    runs = {os.path.basename(os.path.normpath(d)): seen(d) for d in argv[3:]}
    ok = all(r["releases"] >= MIN_RELEASES and r["share"] >= bar for r in runs.values())
    with open(argv[1], "w", encoding="utf-8") as f:
        json.dump({"pass": ok, "min_share": bar, "min_releases": MIN_RELEASES, "runs": runs}, f, indent=1)
    for name, r in runs.items():
        print(f"{name}: in view at {r['releases_in_view']} of {r['releases']} releases ({100 * r['share']:.1f} %), in "
              f"{100 * r['held_in_view'] / max(r['held_steps'], 1):.1f} % of {r['held_steps']} held steps")
    print("the person is in view where the teacher waits:", "yes" if ok else "NO")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv))
