"""RotationShim 재개입 지표(12-02 단계 0b). 실물 분석 results/2026-12-02/mppi_pi4_real/analysis/rotshim_timeline.py의
정의를 bench_node 판 기록(JSON)에 옮겼다. 다른 점: 자세는 AMCL 대신 Gazebo 참값(sim/truth)을 쓴다.
- 명령 가르기: 같은 controller의 compute_ms가 명령 15 ms 앞 ~ 5 ms 뒤 안에 있으면 mppi, 아니고 v == 0, w != 0이면
  rot(shim 회전). 실물 정의는 앞 15 ms만 본다. 시뮬은 두 토픽을 받은 시각(bench_node 콜백)으로 재는데, 같은 대기에서
  cmd_vel 콜백이 먼저 돌면 compute_ms가 몇 ms 늦게 찍히므로 뒤 5 ms를 둔다. 다음 MPPI 호출은 50 ms 뒤(20 Hz)라 잡히지 않는다.
- rot 조각: rot 명령이 0.15 s 안 간격으로 이어진 것. 길이 = 마지막 - 첫 + 0.05 s.
  분류: 시작 때 goal 0.05 m 안이면 goal(끝 방향), 아니고 시작 전 0.3 s 안에 경로 도착(plan_kept)이 있으면
  first(구간 첫 경로) / mid(중간 경로), 나머지 other.
- shim 각도: 경로 첫 점에서 0.15 m 이상 떨어진 첫 점을 로봇 몸 틀로 옮긴 atan2(y, x).
"""
import bisect
import math

SAMPLE = 0.15
ENGAGE = 0.25
XY_TOL = 0.05
MATCH_S = 0.015
MATCH_AFTER_S = 0.005
GAP_S = 0.15


def shim_angle(path, pose) -> float:
    start = path[0]
    pt = path[-1]
    for p in path[1:]:
        if math.hypot(p[0] - start[0], p[1] - start[1]) >= SAMPLE:
            pt = p
            break
    dx, dy = pt[0] - pose[0], pt[1] - pose[1]
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return math.atan2(-s * dx + c * dy, c * dx + s * dy)


def pose_at(truth, t):
    ts = [p[0] for p in truth]
    i = max(0, min(len(truth) - 1, bisect.bisect_left(ts, t)))
    return truth[i][1:4]


def label_cmds(cmd, compute_t) -> list[str]:
    out = []
    for t, v, w in cmd:
        i = bisect.bisect_left(compute_t, t)
        near = [compute_t[k] for k in (i - 1, i) if 0 <= k < len(compute_t)]
        if any(-MATCH_AFTER_S <= t - c <= MATCH_S for c in near):
            out.append("mppi")
        elif v == 0.0 and w != 0.0:
            out.append("rot")
        elif v == 0.0 and w == 0.0:
            out.append("zero")
        else:
            out.append("other")
    return out


def episodes(cmd, labels) -> list[tuple[int, int]]:
    eps, i = [], 0
    while i < len(cmd):
        if labels[i] != "rot":
            i += 1
            continue
        j = i
        while j + 1 < len(cmd) and labels[j + 1] == "rot" and cmd[j + 1][0] - cmd[j][0] < GAP_S:
            j += 1
        eps.append((i, j))
        i = j + 1
    return eps


def leg_shim(rec, goal_xy, t0, t1) -> dict:
    """MPPI 후보(TimingShim이 compute_ms를 낸 판)만 값을 낸다. 아니면 모두 None."""
    empty = {"mid_reint_n": None, "mid_reint_cmd_s": None, "mid_single_n": None,
             "first_rot_s": None, "goal_rot_s": None, "other_rot_s": None,
             "mppi_cmd_n": None, "shim_gt025_n": None, "shim_gt025_frac": None,
             "compute_gaps": None}
    compute_t = sorted(c[0] for c in rec.get("compute", [])
                       if c[1] == rec["controller"] and t0 <= c[0] <= t1)
    truth = [p for p in rec["truth"] if t0 <= p[0] <= t1]
    if not compute_t or not truth:
        return empty
    cmd = [c for c in rec["cmd"] if t0 <= c[0] <= t1]
    kept = [k for k in rec.get("kept", []) if t0 <= k[0] <= t1]
    labels = label_cmds(cmd, compute_t)
    arr_t = [k[0] for k in kept]
    time_by = {"first": 0.0, "mid": 0.0, "goal": 0.0, "other": 0.0}
    mid_n = mid_single = 0
    for i, j in episodes(cmd, labels):
        ts, te = cmd[i][0], cmd[j][0]
        pose = pose_at(truth, ts)
        gd = math.hypot(goal_xy[0] - pose[0], goal_xy[1] - pose[1])
        a = bisect.bisect_right(arr_t, ts) - 1
        if gd <= XY_TOL:
            cls = "goal"
        elif a >= 0 and ts - arr_t[a] <= 0.3:
            cls = "first" if a == 0 else "mid"
        else:
            cls = "other"
        time_by[cls] += te - ts + 0.05
        if cls == "mid":
            mid_n += 1
            mid_single += int(i == j)
    n = gt = 0
    for idx, (t, v, _) in enumerate(cmd):
        if labels[idx] != "mppi" or v < 0.05:
            continue
        q = bisect.bisect_right(arr_t, t) - 1
        if q < 0:
            continue
        pose = pose_at(truth, t)
        if math.hypot(goal_xy[0] - pose[0], goal_xy[1] - pose[1]) < 0.15:
            continue
        n += 1
        gt += int(abs(shim_angle(kept[q][1], pose)) > ENGAGE)
    gaps = sum(1 for a, b in zip(compute_t, compute_t[1:], strict=False) if b - a > GAP_S)
    return {"mid_reint_n": mid_n, "mid_reint_cmd_s": time_by["mid"], "mid_single_n": mid_single,
            "first_rot_s": time_by["first"], "goal_rot_s": time_by["goal"],
            "other_rot_s": time_by["other"], "mppi_cmd_n": n, "shim_gt025_n": gt,
            "shim_gt025_frac": gt / n if n else None, "compute_gaps": gaps}


def stall_far(truth, goal_xy, window_s, move_m, far_m=XY_TOL) -> tuple[int, float]:
    """goal에서 far_m 넘게 떨어진 채 window_s 동안 move_m보다 덜 움직인 사건 수와 가장 긴 멈춤(s)."""
    count, longest, i = 0, 0.0, 0
    while i < len(truth):
        j = i
        while j < len(truth) and truth[j][0] - truth[i][0] < window_s:
            j += 1
        if j >= len(truth):
            break
        seg = truth[i:j + 1]
        still = max(math.dist(truth[i][1:3], p[1:3]) for p in seg) < move_m
        far = min(math.dist(p[1:3], goal_xy) for p in seg) > far_m
        if still and far:
            count += 1
            k = j
            while k + 1 < len(truth) and math.dist(truth[i][1:3], truth[k + 1][1:3]) < move_m:
                k += 1
            longest = max(longest, truth[k][0] - truth[i][0])
            i = k + 1
        else:
            i += 1
    return count, longest
