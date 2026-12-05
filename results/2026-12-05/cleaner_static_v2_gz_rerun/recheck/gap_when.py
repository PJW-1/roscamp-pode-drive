"""판마다 pode3의 물체 몸 틈이 0.010 m 밑인 구간(시각 · 최소 틈 · 자세)을 찾는다. 원래 판정 도구 함수로 잰다(기록용)."""
import math, sys, json
from pathlib import Path
H = Path("/mnt/c/Users/pjw/ros2camp/wt/w5-tt75gz/results/2026-12-05/cleaner_static_v2_gz_rerun/scripts")
sys.path.insert(0, str(H))
import analyze
R = Path.home() / "gz_runs/cleaner_v2_gz_rerun"
for n in sys.argv[1:]:
    d = R / n
    bag = analyze.read_bag(d / "bag", ["/pode3/sim/truth"])
    seq = [(analyze._stamp(m.header.stamp), m.pose.pose.position.x, m.pose.pose.position.y,
            analyze._yaw(m.pose.pose.orientation)) for _, m in bag["/pode3/sim/truth"]]
    mover = [json.loads(x) for x in (d / "board_mover.jsonl").read_text().splitlines() if x.strip()]
    rec = json.loads([l for l in (R / "analysis_fixed.jsonl").read_text().splitlines() if f'"run": "{n}"' in l][0])
    obj = rec["facts"]["object"]
    real = {"shape": obj["shape"], "xy": obj["model_xy"]}
    scene_obj = None
    spans, cur = [], None
    for t, x, y, yaw in seq:
        if t < obj["placed"] or (obj["removed"] is not None and t > obj["removed"]):
            continue
        try:
            g, _ = analyze.object_gap({**(scene_obj or {}), **real} if scene_obj else real, x, y, yaw)
        except Exception as e:
            print(n, "object_gap needs", e); break
        if g < 0.010:
            if cur is None: cur = [t, t, g, (round(x, 3), round(y, 3), round(math.degrees(yaw)))]
            cur[1] = t
            if g < cur[2]: cur[2], cur[3] = g, (round(x, 3), round(y, 3), round(math.degrees(yaw)))
        elif cur is not None:
            spans.append(cur); cur = None
    if cur: spans.append(cur)
    print(n, [(round(a, 1), round(b, 1), round(g * 1000, 1), p) for a, b, g, p in spans])
