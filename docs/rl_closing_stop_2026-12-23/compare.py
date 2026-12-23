"""규칙(다가오면 멈춤)을 끈 평가와 켠 평가를 같은 에피소드끼리 견준다. 기준은 같은 폴더의 README.md.

python compare.py <끈 결과 폴더> <켠 결과 폴더> [<끈> <켠> ...]   쌍이 여럿이면(seed) 쌍마다와 합친 값을 낸다.
"""
import json
import os
import sys

import numpy as np

NEAR_M = 0.5  # 사람 · 다른 로봇의 중심이 모두 이 밖이면 "근처에 움직이는 것이 없다"(11-26 작업 기록 24절)
STILL_MPS = 0.02  # 실제 속도가 이보다 작으면 서 있는 것으로 센다(제자리 회전도 들어간다)


def episodes(folder: str) -> dict:
    z = np.load(os.path.join(folder, "episodes.npz"), allow_pickle=True)
    order = np.argsort(z["env"], kind="stable")
    env = z["env"][order]
    if len(np.unique(env)) != len(env):
        raise SystemExit(f"{folder}: more than one episode per env")
    keys, kinds = [str(k) for k in z["keys"]], [str(k) for k in z["hit_kinds"]]
    code, hit = z["code"][order], z["hit_kind"][order]
    out = {k: code == i for i, k in enumerate(keys)}
    hit_name = np.array([kinds[h] if 0 <= h < len(kinds) else "-" for h in hit])
    return {"env": env, "scene": z["env_scene_hash"] if "env_scene_hash" in z.files
            else np.nan_to_num(z["box_gap_m"][order], posinf=9.0),  # 11-26 files have no scene hash
            "len_s": z["length_s"][order], "hit": hit_name,
            "cross_path": z["cross_path"][order].astype(bool), "kinds": kinds, **out}


def stops(folder: str) -> dict:
    """추적한 env의 첫 에피소드마다: 서 있던 초, 근처에 아무도 없는데 서 있던 초, 규칙이 막은 초, 아무도 없는데 막은 초."""
    z = np.load(os.path.join(folder, "rollouts.npz"), allow_pickle=True)
    dt, done, xy = float(z["dt"]), z["done"].astype(bool), z["xy"]
    first = np.cumsum(done, axis=0) - done == 0  # 끝나는 스텝까지 첫 에피소드
    far = np.ones(done.shape, dtype=bool)
    coming = np.zeros((done.shape[0] - 1, done.shape[1]), dtype=bool)
    for who in ("mover", "robot"):
        at, there = z[f"{who}_xy"], z[f"{who}_on"].astype(bool)
        d = np.linalg.norm(at - xy[:, :, None, :], axis=-1)
        far &= ~((d <= NEAR_M) & there).any(-1)
        # 로봇을 앞 줄의 자리에 둔 채 상대만 움직여 본다: 0.5 m 안에서 다가오는 것이 하나라도 있는가
        moved = np.linalg.norm(at[1:] - xy[:-1, :, None, :], axis=-1) - d[:-1]
        coming |= ((moved < -1e-4) & (d[:-1] <= NEAR_M) & there[:-1]).any(-1)
    # 줄 t의 위치는 스텝 t가 끝난 뒤의 것이고, 끝난 줄에는 리셋 뒤의 위치가 적힌다: 첫 줄과 끝나는 줄은 뺀다
    inside = first[1:] & ~done[1:]
    still = np.linalg.norm(xy[1:] - xy[:-1], axis=-1) / dt < STILL_MPS
    out = {"still_s": (still & inside).sum(0) * dt, "still_alone_s": (still & far[:-1] & inside).sum(0) * dt,
           "steps_alone": (far[:-1] & first[1:]).sum(0), "steps": first[1:].sum(0)}
    # 막기는 스텝이 시작할 때의 판단이라 바로 앞 줄의 위치와 짝짓는다
    blocked = z["blocked"].astype(bool) if "blocked" in z.files else np.zeros(done.shape, dtype=bool)
    out["blocked_s"] = (blocked[1:] & first[1:]).sum(0) * dt
    out["blocked_idle_s"] = (blocked[1:] & ~coming & inside).sum(0) * dt
    out["blocked_alone_s"] = (blocked[1:] & far[:-1] & first[1:]).sum(0) * dt
    return out


def paired(a, b, scale=100.0) -> tuple:
    d = (b.astype(float) - a.astype(float)) * scale
    return float(a.mean() * scale), float(b.mean() * scale), float(d.mean()), float(d.std(ddof=1) / np.sqrt(len(d)))


def line(name: str, row: tuple, unit: str) -> str:
    return f"  {name:<34} off {row[0]:7.2f}  on {row[1]:7.2f}  diff {row[2]:+6.2f} +- 2SE {2 * row[3]:.2f} {unit}"


def table(off: dict, on: dict, soff: dict, son: dict) -> None:
    person = [k for k in off["kinds"] if "person" in k or "mover" in k]
    for name, a, b in (
        ("person collision", np.isin(off["hit"], person) & off["collision"], np.isin(on["hit"], person) & on["collision"]),
        ("success", off["success"], on["success"]),
        ("collision, all", off["collision"], on["collision"]),
        ("timeout", off["timeout"], on["timeout"]),
    ):
        print(line(name, paired(a, b), "%p"))
    p = off["cross_path"]
    if p.any():
        print(line(f"person collision, cross on path ({int(p.sum())})",
                   paired((np.isin(off["hit"], person) & off["collision"])[p], (np.isin(on["hit"], person) & on["collision"])[p]),
                   "%p"))
    for name, key in (("standing, nobody within 0.5 m", "still_alone_s"), ("standing, all", "still_s")):
        print(line(name, paired(soff[key], son[key], 1.0), "s/episode"))
    share = 100.0 * son["blocked_alone_s"].sum() / max(son["blocked_s"].sum(), 1e-9)
    alone = son["steps_alone"].sum()
    dt_steps = son["blocked_alone_s"].sum() / max(son["blocked_s"].sum(), 1e-9) * son["blocked_steps"]
    print(f"  rule held it back {son['blocked_s'].mean():.2f} s/episode, {share:.1f} % of that with nobody within 0.5 m"
          f" = {100.0 * dt_steps / max(alone, 1):.2f} % of the steps with nobody near (limit 5)")
    print(f"  of the held time, {son['blocked_idle_s'].mean():.2f} s/episode with nothing coming closer (0.5 m)")
    both = off["success"] & on["success"]
    print(f"  time to goal, both arrive ({int(both.sum())}): off {np.median(off['len_s'][both]):.1f} s, on {np.median(on['len_s'][both]):.1f} s")


def join(parts: list) -> dict:
    return {k: (np.concatenate([p[k] for p in parts]) if isinstance(parts[0][k], np.ndarray)
                else sum(p[k] for p in parts) if isinstance(parts[0][k], (int, float)) else parts[0][k]) for k in parts[0]}


def main(argv: list) -> None:
    if not argv or len(argv) % 2:
        raise SystemExit(__doc__)
    alls = []
    for a, b in zip(argv[::2], argv[1::2], strict=True):
        off, on, soff, son = episodes(a), episodes(b), stops(a), stops(b)
        same = len(off["scene"]) == len(on["scene"]) and bool((off["scene"] == on["scene"]).all())
        if not same or not (off["env"] == on["env"]).all():
            raise SystemExit(f"{a} and {b}: not the same scenes, cannot pair")
        for s, f in ((soff, a), (son, b)):
            dt = float(np.load(os.path.join(f, "rollouts.npz"))["dt"])
            s["blocked_steps"] = float(s["blocked_s"].sum() / dt)
        print(f"{os.path.basename(a)} -> {os.path.basename(b)}: {len(off['env'])} episodes, tracked {len(soff['still_s'])}")
        with open(os.path.join(b, "eval.json"), encoding="utf-8") as fh:
            print("  eval.json closing:", {k: v for k, v in json.load(fh).items() if "clos" in k or "block" in k})
        table(off, on, soff, son)
        alls.append((off, on, soff, son))
    if len(alls) > 1:
        print(f"ALL {len(alls)} pairs")
        table(*(join([t[i] for t in alls]) for i in range(4)))


if __name__ == "__main__":
    main(sys.argv[1:])
