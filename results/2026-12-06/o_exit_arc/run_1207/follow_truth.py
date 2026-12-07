"""G15 까닭 분석(읽기만): 나섬마다 truth로 출발 방향, 제자리 회전이 일어난 자리, 보낸 길에서 벗어난 정도를 낸다.

python3 follow_truth.py <o_exit_gz.py가 있는 폴더> <판 폴더>   (WSL, ROS 환경, bag은 reindex 뒤)
출력 뜻: start/yaw0 = 나섬 명령 때 truth 자세, spin_after = o_exit_gz.py와 같은 2 mm 기준 회전 중 출발점 3 cm 밖 몫,
max_dev_cm = O 서쪽에서 보낸 길(꺾은 선)까지 가장 먼 거리, big_block = 가장 큰 연속 "회전" 덩어리(그동안 움직인 거리 moved_cm),
strict05 = 표본 사이 0.5 mm 미만(약 1.4 cm/s 미만)일 때만 센 회전.
"""
import json
import math
import sys
from pathlib import Path

sys.path.insert(0, sys.argv[1])
import o_exit_gz as g  # noqa: E402

folder = Path(sys.argv[2])
rows = [json.loads(line) for line in open(folder / "fleet_record.jsonl", encoding="utf-8") if line.strip()]
rows = [r for r in rows[1:] if isinstance(r, dict) and "t" in r]
starts = g.exit_starts(rows)
paths = {}
for r in rows:
    if r.get("out") == "MoveOrderCmd":
        for seg in (*r.get("base", ()), *r.get("horizon", ())):
            if seg.get("end_node") == "O_OUT" and seg.get("path"):
                paths.setdefault((r["robot"], r["t"]), [tuple(p[:2]) for p in seg["path"]])
truth = g.truth_poses(folder / "bag", sorted({n for _, n in starts}))


def seg_dist(p, a, b):
    ax, ay = a; bx, by = b; px, py = p
    dx, dy = bx - ax, by - ay
    L = dx * dx + dy * dy
    u = 0.0 if L == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L))
    return math.hypot(px - ax - u * dx, py - ay - u * dy)


for t0, name in starts:
    path = paths.get((name, t0))
    seq = [p for p in truth.get(name, []) if t0 <= p[0] <= t0 + g.LIMIT_S]
    out = []
    for p in seq:
        out.append(p)
        if math.dist(p[1:3], g.O_OUT) <= g.REACH_M:
            break
    if not out:
        continue
    start = out[0]
    spin_near = spin_far = 0.0  # O에서 3 cm 안 / 밖에서 돈 몫
    first_move_t = None
    for a, b in zip(out, out[1:]):
        if math.dist(a[1:3], b[1:3]) < g.STILL_M:
            d = abs(math.remainder(b[3] - a[3], math.tau))
            if math.dist(a[1:3], start[1:3]) < 0.03:
                spin_near += d
            else:
                spin_far += d
        elif first_move_t is None:
            first_move_t = a[0]
    west_of_o = [p for p in out if p[1] <= g.O[0]]
    dev = max((min(seg_dist(p[1:3], path[i], path[i + 1]) for i in range(len(path) - 1)) for p in west_of_o),
              default=None) if path else None
    spins = []  # (x, y, yaw before, 돈 각) 제자리 회전 표본
    for a, b in zip(out, out[1:]):
        if math.dist(a[1:3], b[1:3]) < g.STILL_M:
            d = math.degrees(abs(math.remainder(b[3] - a[3], math.tau)))
            if d > 0.05:
                spins.append((a[1], a[2], math.degrees(a[3]), d))
    where = ""
    if spins:
        tot = sum(s[3] for s in spins)
        sx = sum(s[0] * s[3] for s in spins) / tot
        sy = sum(s[1] * s[3] for s in spins) / tot
        where = (f" spin_at=({sx:.3f},{sy:.3f}) d_O={math.dist((sx, sy), g.O):.3f} d_OUT={math.dist((sx, sy), g.O_OUT):.3f}"
                 f" yaw_from={spins[0][2]:.0f} yaw_to={spins[-1][2] + 0:.0f}")
    # 가장 큰 연속 회전 덩어리: 자리, 시작 · 끝 방향, 걸린 초, 그 자리 길의 방향
    blocks, cur = [], []
    for a, b in zip(out, out[1:]):
        if math.dist(a[1:3], b[1:3]) < g.STILL_M and abs(math.remainder(b[3] - a[3], math.tau)) > 1e-3:
            cur.append((a, b))
        elif cur:
            blocks.append(cur); cur = []
    if cur:
        blocks.append(cur)
    big = " |"
    if blocks and path:
        blk = max(blocks, key=lambda c: abs(math.remainder(c[-1][1][3] - c[0][0][3], math.tau)))
        a0, b1 = blk[0][0], blk[-1][1]
        i = min(range(len(path) - 1), key=lambda k: seg_dist(a0[1:3], path[k], path[k + 1]))
        tan = math.degrees(math.atan2(path[i + 1][1] - path[i][1], path[i + 1][0] - path[i][0]))
        big = (f" | big_block at=({a0[1]:.3f},{a0[2]:.3f}) yaw {math.degrees(a0[3]):.0f}->{math.degrees(b1[3]):.0f}"
               f" in {b1[0] - a0[0]:.2f}s path_tan={tan:.0f} moved_cm={100 * sum(math.dist(x[1:3], y[1:3]) for x, y in blk):.1f}"
               f" n={len(blk)} dt_med={sorted(y[0] - x[0] for x, y in blk)[len(blk) // 2]:.3f}")
    strict = sum(abs(math.remainder(b[3] - a[3], math.tau)) for a, b in zip(out, out[1:])
                 if math.dist(a[1:3], b[1:3]) < 0.0005)
    big += f" strict05={math.degrees(strict):.1f}"
    minx = min(p[1] for p in out)
    print(f"{folder.name} {name} t={t0:.1f} pts={len(path) if path else None} "
          f"start=({start[1]:.3f},{start[2]:.3f}) yaw0={math.degrees(start[3]):.1f} "
          f"wait_to_move={None if first_move_t is None else round(first_move_t - start[0], 2)} "
          f"spin_near_O={math.degrees(spin_near):.1f} spin_after={math.degrees(spin_far):.1f} "
          f"max_dev_cm={None if dev is None else round(100 * dev, 1)} min_center_x={minx:.3f}{where}{big}")
