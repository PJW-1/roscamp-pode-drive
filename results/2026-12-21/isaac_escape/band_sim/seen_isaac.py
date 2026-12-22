"""The person in the camera cone while the teacher holds, from the 16 tracked robots of Isaac evaluations with
--person_band: python seen_isaac.py <evaluation dir>... True positions, no occlusion, no detection noise.
Runs before beb125b02 did not save the heading: there it is the direction of the path at its nearest point (the last column says how
far that direction is from the saved heading in the runs that have both). A wait is the time from the first to the last held step of an episode; its release is the first step after the last held one."""
import math
import os
import sys

import numpy as np
import torch

LEARNING = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "..", "learning")
sys.path[:0] = [os.path.join(LEARNING, "store_arena"), os.path.join(LEARNING, "goal_reach")]
import vision_sim as V  # noqa: E402

def path_heading(z, e, xy):
    r = int(z["route"][0, e])
    p = z["path"][r][: int(z["npts"][r])]
    i = np.linalg.norm(xy[:, None] - p[None], axis=-1).argmin(1).clip(1, len(p) - 2)
    t = p[i + 1] - p[i - 1]
    return np.arctan2(t[:, 1], t[:, 0])


for d in sys.argv[1:]:
    z = np.load(os.path.join(d, "rollouts.npz"))
    dt, hold, done, person = float(z["dt"]), z["blocked"], z["done"], z["mover_xy"][:, :, 0]
    saved, off = "pose" in z.files, []
    seen_steps, held_steps, at_release, unseen, before_wait = 0, 0, [], [], []
    for e in range(hold.shape[1]):
        end = int(np.argmax(done[:, e])) if done[:, e].any() else len(done) - 1
        idx = np.nonzero(hold[: end + 1, e])[0]
        if len(idx) < 10:  # 0.5 s: did not wait
            continue
        n = end + 1
        yaw = path_heading(z, e, z["xy"][:n, e])
        xy = z["xy"][:n, e]
        if saved:
            a = z["pose"][:n, e]
            off += np.degrees(np.abs((yaw - a[:, 2] + np.pi) % (2 * np.pi) - np.pi))[idx].tolist()
            xy, yaw = a[:, :2], a[:, 2]
        p = torch.tensor(np.concatenate((xy, yaw[:, None]), 1), dtype=torch.float32)
        c = torch.tensor(person[:n, e], dtype=torch.float32)[:, None]
        vis = V.candidate_truth(p[:, :2], p[:, 2], c, torch.zeros(n, 1), torch.zeros(n, 1, 2), torch.full((n, 1), 0.04),
                                torch.ones(n, 1, dtype=torch.bool), torch.full((n, 360), math.inf),
                                torch.full((n,), math.radians(30.0)))[2][:, 0].numpy()
        held_steps += len(idx)
        before_wait += vis[max(idx[0] - 60, 0): idx[0]].tolist()  # 3 s before the wait: the same calculation must see the person
        seen_steps += int(vis[idx].sum())
        go = idx[-1] + 1
        if go > end:  # still held at the end of the episode
            continue
        at_release.append(bool(vis[go]))
        before = np.nonzero(vis[: go + 1])[0]
        unseen.append((go - before[-1]) * dt if len(before) else math.nan)
    q = np.nanpercentile(unseen, (10, 50, 90)) if unseen else (math.nan,) * 3
    print(f"{os.path.basename(d):22s} in view in {100 * seen_steps / max(held_steps, 1):5.1f} % of {held_steps} held steps ({100 * np.mean(before_wait):.0f} % in the 3 s before) | "
          f"at the release {sum(at_release)}/{len(at_release)} | unseen before it, s p10/50/90 {q[0]:.2f} {q[1]:.2f} {q[2]:.2f} | "
          + (f"path direction off by p50 {np.median(off):.0f} p90 {np.percentile(off, 90):.0f} deg" if off else "heading from the path"))
