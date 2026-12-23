"""실물 기록 (real_c3/<pode>.npz, results/2026-12-23/person_fusion/real/extract.py) 에 융합 추적을 돌린다.

사람의 참 위치가 없으므로 합격 · 불합격을 정하지 않는다. 카메라 시야 밖에서 추적이 이어진 시간, 그동안 map 틀에서
옮겨 간 거리, 다시 시야에 들어왔을 때 카메라가 같은 자리를 사람이라고 했는지만 적는다.
    python learning/store_arena/track_real.py REAL_DIR --boxes ROLLOUTS_NPZ
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys

import numpy as np
import torch

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, "..", "goal_reach")]
import scan_follow as sf  # noqa: E402
import track_gap as tg  # noqa: E402

FOV = math.radians(31.0)
RANGE_M = 1.0
SWEEP_S = 0.1
BACK_IN = (math.radians(25.0), 0.15, 0.95)  # 다시 시야에 들어왔다고 보는 각 · 거리
BACK_WAIT_S = 2.0


def compose(a, b):
    c, s = np.cos(a[..., 2]), np.sin(a[..., 2])
    return np.stack((a[..., 0] + c * b[..., 0] - s * b[..., 1], a[..., 1] + s * b[..., 0] + c * b[..., 1], a[..., 2] + b[..., 2]), -1)


def run(path, robots, me, boxes, params=None):
    z = np.load(path)
    t, ranges = z["scan_t"], z["scan_ranges"].astype(np.float32)
    n_ray = ranges.shape[1]
    rel = z["scan_angle_min"] + z["scan_angle_increment"] * np.arange(n_ray)
    lid = z["lidar_pose"]
    order = np.argsort(np.arctan2(np.sin(rel + lid[2]), np.cos(rel + lid[2])))  # base 기준 -180 도부터
    odom, m_o = z["odom_base"], z["map_odom"]
    p = params or sf.FollowParams(gap_rays=6)  # 0.5 도 간격이라 레이 번호 한도를 두 배로 (같은 3 도)
    fol = sf.ScanFollow(1, "cpu", p)
    kinds, dt_, drecv = z["det_kind"].astype(str), z["det_t"], z["det_recv"]
    use = np.isin(kinds, ("person", "object", "robot", "unknown")) & (dt_ > 0)
    frames = {}
    for i in np.nonzero(use)[0]:  # 메시지 하나 = 받은 시각이 같은 검출들 (같은 스캔을 두 번 쓴 메시지도 따로)
        frames.setdefault((drecv[i], dt_[i]), []).append(i)
    queue = sorted((k[0], k[1], v) for k, v in frames.items())
    others = [(robots[f"{r}_t"], robots[f"{r}_pose"]) for r in ("pode1", "pode2", "pode3") if r != me]
    odom_u = np.column_stack((odom[:, :2], np.unwrap(odom[:, 2])))
    out, q = [], 0
    for k in range(len(t)):
        recv = t[k] + SWEEP_S  # 스캔을 다 받은 때 (로봇에서 약 100 ms 뒤)
        while q < len(queue) and queue[q][0] <= recv:
            _, stamp, ids = queue[q]
            q += 1
            j = int(np.argmin(np.abs(t - stamp)))
            if abs(t[j] - stamp) > 0.01 or not z["odom_ok"][j]:
                continue
            xy = z["det_xy"][ids]
            ids_ = np.argsort(np.hypot(*xy.T))
            w = compose(odom[j][None], np.column_stack((xy[ids_], np.zeros(len(xy)))))[:, :2]
            kk = kinds[ids][ids_]
            fol.labels(torch.tensor([stamp]), torch.tensor(w)[None], torch.tensor(kk == "person")[None],
                       torch.ones(1, len(kk), dtype=torch.bool), torch.tensor(kk != "unknown")[None])
        if not (z["odom_ok"][k] and z["map_ok"][k]):
            continue
        # 도는 동안의 자세: 이번 스캔의 시작과 다음 스캔의 시작 사이
        end = odom_u[min(k + 1, len(t) - 1)] if k + 1 < len(t) and t[k + 1] - t[k] < 0.2 else odom_u[k]
        f = np.arange(n_ray)[:, None] / n_ray
        pose_i = odom_u[k][None] * (1 - f) + end[None] * f
        r = ranges[k]
        ok_r = np.isfinite(r) & (r > 0.05)
        rr = np.where(ok_r, r, 1e6)
        base = np.column_stack((lid[0] + rr * np.cos(rel + lid[2]), lid[1] + rr * np.sin(rel + lid[2]), np.zeros(n_ray)))
        pts = compose(pose_i, base)[:, :2]
        mpts = compose(m_o[k][None], np.column_stack((pts, np.zeros(n_ray))))[:, :2]
        rob = []
        for rt, rp in others:
            i = np.searchsorted(rt, t[k]) - 1
            if 0 <= i and t[k] - rt[i] < 1.0 and np.isfinite(rp[i]).all():
                rob.append(rp[i][:2])
        rob = np.array(rob or [[1e3, 1e3]], dtype=np.float32)
        rng = torch.tensor(np.where(ok_r, r, np.inf)[order])[None]
        tp = torch.tensor(pts[order])[None]
        ok = sf.unexplained(rng, torch.tensor(mpts[order], dtype=torch.float32)[None], boxes, torch.tensor(rob)[None],
                            torch.ones(1, len(rob), dtype=torch.bool), p)
        near, good = sf.cluster_points(rng, tp, ok, p)
        now = torch.tensor([t[k] + SWEEP_S / 2])
        fol.scan(now, near, good)
        xy, vel, valid, cam_age = fol.state(now)
        d = xy[0].numpy() - odom[k][:2]
        brg = math.atan2(d[1], d[0]) - odom[k][2]
        brg = math.atan2(math.sin(brg), math.cos(brg))
        mp = compose(m_o[k], np.array([*xy[0].numpy(), 0.0]))[:2]
        out.append((t[k], bool(valid[0]), mp[0], mp[1], brg, float(np.hypot(*d)), float(cam_age[0]), float(vel[0].norm()), float(fol.start[0])))
    return np.array(out)


def episodes(a):
    """시야 밖 구간: 추적이 쓸 수 있고, 추적 자리가 시야 (±31 도, 1 m) 밖인 동안. 카메라가 1 s 안에 사람이라고 한 뒤 시작."""
    t, valid, dist, brg, age, start = a[:, 0], a[:, 1] > 0, a[:, 5], a[:, 4], a[:, 6], a[:, 8]
    out = (np.abs(brg) > FOV) | (dist > RANGE_M) | (dist < 0.15)
    rows, k = [], 1
    while k < len(a):
        if not (valid[k] and out[k] and valid[k - 1] and not out[k - 1] and age[k] <= 1.0):
            k += 1
            continue
        k0 = k
        while k < len(a) and valid[k] and out[k] and start[k] == start[k0]:
            k += 1
        end = "end" if k >= len(a) else ("lost" if not valid[k] or start[k] != start[k0] else "back")
        m0 = a[k0, 2:4]
        moved = np.linalg.norm(a[k0:k, 2:4] - m0, axis=1).max()
        agree = None
        if end == "back":
            j, inview = k, 0.0
            while j < len(a) and valid[j] and start[j] == start[k0] and t[j] - t[k] < 10.0:
                if abs(brg[j]) < BACK_IN[0] and BACK_IN[1] < dist[j] < BACK_IN[2]:
                    inview += t[j] - t[j - 1]
                    if age[j] < t[j] - t[k] + 0.3:
                        agree = True
                        break
                    if inview >= BACK_WAIT_S:
                        agree = False
                        break
                j += 1
        rows.append(dict(at=round(t[k0] - t[0], 1), s=round(t[k - 1] - t[k0] + 0.1, 1), end=end, moved=round(float(moved), 3),
                         map=[round(float(v), 2) for v in m0], agree=agree))
    return rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("real_dir")
    ap.add_argument("--boxes", required=True)
    ap.add_argument("--pode", default="pode1")
    ap.add_argument("--out", default="")
    a = ap.parse_args()
    torch.set_num_threads(1)
    boxes = torch.tensor(np.load(a.boxes)["boxes"], dtype=torch.float32)
    tr = run(os.path.join(a.real_dir, a.pode + ".npz"), np.load(os.path.join(a.real_dir, "robots.npz")), a.pode, boxes)
    ev = episodes(tr)
    s = {"pode": a.pode, "scans": len(tr), "valid_s": round(float(tr[:, 1].sum() / 9.87), 1),
         "events": len(ev), "hold": {str(k): v for k, v in tg.survival([(e["s"], e["end"] == "lost") for e in ev]).items()},
         "back": sum(e["end"] == "back" for e in ev), "agree": [sum(e["agree"] is v for e in ev) for v in (True, False, None)]}
    print(json.dumps(s))
    for e in ev:
        print("  ", json.dumps(e))
    if a.out:
        np.savez_compressed(a.out, track=tr)


if __name__ == "__main__":
    main()
