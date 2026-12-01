"""x_cross 보충 숫자 (판정 기준 아님): 충돌 1 s 전보다 앞의 사람 보임, 출발에서 충돌까지 시간, 감속 시점.
사용: python supplementary.py <xcross_run 결과 폴더> <출력 json>
"""

import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..",
                                "learning", "store_arena"))
import xcross_diag as X  # noqa: E402

run, out_path = sys.argv[1], sys.argv[2]
ep = dict(np.load(os.path.join(run, "episodes.npz")))
st = dict(np.load(os.path.join(run, "steps.npz")))  # 한 번만 풂
code, hk, L, trig = ep["code"], ep["hit_kind"], ep["length"], ep["trig_step"]
kinds = [str(k) for k in ep["hit_kinds"]]
ph = (code == 1) & (hk == kinds.index("mover"))
caught, v = st["caught"], st["v"]
dt = 0.05
out = {"person_collisions": int(ph.sum())}
for lo, hi in ((20, 40), (40, 60), (60, 100)):  # 충돌 전 lo..hi 스텝
    w = X.last_window(caught, L, hi)[:, : hi - lo][ph]
    out[f"caught_ratio_{lo * dt:.0f}_to_{hi * dt:.0f}s_before"] = X.quartiles(np.nanmean(w, 1))
sel = ph & (trig >= 0)
out["trigger_to_collision_s"] = X.quartiles((L - trig)[sel] * dt)
idx = np.nonzero(sel)[0]
out["caught_ratio_trigger_to_collision"] = X.quartiles(
    [caught[trig[e]:L[e], e].mean() for e in idx])
runs, dec = [], []
for e in np.nonzero(ph)[0]:
    c = caught[: L[e], e] > 0
    j = L[e] - 1
    while j >= 0 and c[j]:
        j -= 1
    runs.append((L[e] - 1 - j) * dt)  # 충돌까지 끊김 없이 사람이 섹터 최솟값인 시간
    seg = v[max(0, L[e] - 60): L[e], e]
    k = np.nonzero(seg < 0.06)[0]
    dec.append((len(seg) - k[0]) * dt if len(k) else 0.0)
out["continuous_caught_until_collision_s"] = X.quartiles(runs)
out["first_v_below_0_06_s_before_collision_within_3s"] = X.quartiles(np.array(dec)[np.array(dec) > 0])
out["share_v_never_below_0_06_in_last_3s"] = round(float(np.mean(np.array(dec) == 0)), 4)
with open(out_path, "w", encoding="utf-8") as f:
    json.dump(out, f, indent=1)
print(json.dumps(out, indent=1))
