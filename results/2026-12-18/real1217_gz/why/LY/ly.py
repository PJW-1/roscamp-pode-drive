#!/usr/bin/env python3
"""LOCAL_YIELD 켜는 조건의 시간표: ly.py <판 이름> <로봇 a> <로봇 b> <시작 s> <끝 s> [a goal 보낸 시각] [b goal 보낸 시각]
로봇 쪽 조건(pode_fsm nav_goal.py watch + yield_nav.py 정체)을 /<로봇>/state 자세(FSM이 쓴 자세)와 gz 참 자세로 다시 계산한다.
관제 쪽 조건(watch.py _watch_near, cleaning.py closes in)은 bag의 state 자세로 잰다(관제가 받는 것과 같은 보고)."""
import math
import sys
from bisect import bisect_right
from pathlib import Path

H = Path("/mnt/c/Users/pjw/ros2camp/wt/real1217-gz-1218/results/2026-12-18/real1217_gz")
sys.path.insert(0, str(H))
import items as it  # noqa: E402
import movers as mv  # noqa: E402
import metrics as mt  # noqa: E402

run, A, B = sys.argv[1], sys.argv[2], sys.argv[3]
t0, t1 = float(sys.argv[4]), float(sys.argv[5])
sends = {A: float(sys.argv[6]) if len(sys.argv) > 6 else t0, B: float(sys.argv[7]) if len(sys.argv) > 7 else t0}
folder = Path.home() / "gz_runs/real1217_1218" / run
# pode_fsm params.py 기본값(판에서 바꾸지 않음)
PROGRESS_M, REPORT_S, TURN_WIN, ONE_STEP, NEAR_M, NEAR_STUCK, STALL_MOVE, CLEAN_NEAR = 0.05, 1.0, 4.0, 0.05, 0.30, 5.0, 0.05, 0.30


def read():
    import rosbag2_py as rb
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    reader = rb.SequentialCompressionReader()
    reader.open(rb.StorageOptions(uri=str(folder / "bag"), storage_id="mcap"), rb.ConverterOptions("", ""))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
    truth, state, cmd, clock = ({r: [] for r in (A, B)} for _ in range(4))
    while reader.has_next():
        topic, raw, ns = reader.read_next()
        parts = topic.strip("/").split("/", 1)
        if len(parts) < 2 or parts[0] not in (A, B):
            continue
        r, kind = parts
        if kind not in ("sim/truth", "state", "cmd_vel"):
            continue
        m = deserialize_message(raw, types[topic])
        if kind == "sim/truth":
            p, q, s = m.pose.pose.position, m.pose.pose.orientation, m.header.stamp
            t = s.sec + s.nanosec * 1e-9
            truth[r].append((t, p.x, p.y, 2.0 * math.atan2(q.z, q.w)))
            clock[r].append((ns, t))
        elif kind == "state":
            state[r].append((ns, m.pose.x, m.pose.y, m.pose.theta, m.state, m.local_yield))
        else:
            cmd[r].append((ns, m.linear.x, m.angular.z))
    for r in (A, B):
        clock[r].sort()
        keys = [c[0] for c in clock[r]]
        tm = lambda ns: clock[r][max(0, bisect_right(keys, ns) - 1)][1]  # noqa: E731
        state[r] = [(tm(row[0]), *row[1:]) for row in state[r]]
        cmd[r] = [(tm(row[0]), *row[1:]) for row in cmd[r]]
        truth[r].sort()
    return truth, state, cmd


class Watch:
    """nav_goal.py NavGoals.watch + progress_at(one_way) 를 그대로 옮김."""

    def __init__(self, now, pose):
        self.anchor, self.anchor_at = pose[:2], now
        self.reset_turn(now, pose[2])

    def reset_turn(self, now, yaw):
        self.turned_at, self.turn_yaw, self.turn_net, self.turn_far, self.turn_from = now, yaw, 0.0, 0.0, None

    def see(self, now, pose):
        if math.dist(pose[:2], self.anchor) >= PROGRESS_M:
            self.anchor, self.anchor_at = pose[:2], now
            self.reset_turn(now, pose[2])
            return
        if self.turn_yaw is not None:
            self.turn_net += math.remainder(pose[2] - self.turn_yaw, math.tau)
        self.turn_yaw = pose[2]
        far = abs(self.turn_net)
        if self.turn_far >= math.pi or far < self.turn_far + ONE_STEP:
            return
        self.turn_far = far
        if self.turn_from is None:
            self.turn_from = now
        if now - self.turn_from <= TURN_WIN:
            self.turned_at = now

    def stalled_for(self, now):
        return now - max(self.anchor_at, self.turned_at)


def main():
    truth, state, cmd = read()
    body = mt.footprint()
    # 로봇 쪽 정체 시계: state 자세(FSM 자세, 약 5 Hz)로
    first = {}
    watch = {}
    rows = []
    events = sorted([(row[0], r, row) for r in (A, B) for row in state[r] if t0 - 3 <= row[0] <= t1])
    for t, r, row in events:
        pose = row[1:4]
        if t < sends[r]:
            continue
        if r not in watch:
            watch[r] = Watch(t, pose)
        w = watch[r]
        w.see(t, pose)
        s = w.stalled_for(t)
        if s >= REPORT_S and (r, "stall") not in first:
            first[(r, "stall")] = t
        if row[5] and (r, "ly") not in first:
            first[(r, "ly")] = t
        rows.append((t, r, pose, row[4], row[5], s, w.anchor_at, w.turned_at))
    print("== 로봇 쪽: 정체 시계(마지막 5 cm 이동 또는 한쪽 회전 뒤 지난 시간), state 자세 기준")
    print("t | 로봇 | 자세 | 상태 | local_yield | 정체 s | anchor_at | turned_at")
    for t, r, pose, st, ly, s, aa, ta in rows:
        print(f"{t:7.2f} | {r} | ({pose[0]:.3f}, {pose[1]:.3f}, {math.degrees(pose[2]):6.1f}) | {st:10s} | {ly:5s} | {s:4.2f} | {aa:7.2f} | {ta:7.2f}")
    # 관제 쪽 조건과 몸 사이 거리: 0.1 s 격자
    print("\n== 거리와 관제 쪽 조건(0.1 s 격자, state 자세 = 관제가 받은 자세)")
    print("t | 몸 사이(참) cm | 중심 거리(참) m | 중심 거리(보고) m | 보고 중심 거리 줄어듦 | 두 로봇 5 cm 이동 없이 지난 s(near watch) | 참 속도 a, b m/s | 명령 a, b")
    near_since, near_before = None, None
    last_gap = None
    n = 0
    while (t := t0 + n * 0.1) <= t1:
        n += 1
        ta, tb = it.at(truth[A], t), it.at(truth[B], t)
        sa = [row for row in state[A] if row[0] <= t]
        sb = [row for row in state[B] if row[0] <= t]
        if not (ta and tb and sa and sb):
            continue
        sa, sb = sa[-1], sb[-1]
        gap = mv.poly_dist(mv.to_world(body, *ta), mv.to_world(body, *tb))
        cdt = math.dist(ta[:2], tb[:2])
        cds = math.dist(sa[1:3], sb[1:3])
        closing = last_gap is not None and cds < last_gap - 1e-3
        last_gap = cds
        spots = (sa[1:3], sb[1:3])
        if cds <= NEAR_M:
            if near_since is None or any(math.dist(o, s) >= STALL_MOVE for o, s in zip(near_before, spots)):
                near_since, near_before = t, spots
            stuck = t - near_since
        else:
            near_since, near_before, stuck = None, None, float("nan")
        if cds <= CLEAN_NEAR and closing and ("closes", ) not in first:
            first[("closes",)] = t
        if cds <= NEAR_M and ("near",) not in first:
            first[("near",)] = t
        if gap <= 0 and ("touch",) not in first:
            first[("touch",)] = t

        def v(tr, r):
            a, b = it.at(tr, t - 0.1), it.at(tr, t + 0.1)
            here = it.at(tr, t)
            return ((b[0] - a[0]) * math.cos(here[2]) + (b[1] - a[1]) * math.sin(here[2])) / 0.2 if a and b else math.nan

        def c(r):
            rows_ = [row for row in cmd[r] if row[0] <= t]
            return rows_[-1][1:3] if rows_ else (math.nan, math.nan)
        print(f"{t:7.2f} | {100 * gap:6.1f} | {cdt:.3f} | {cds:.3f} | {'Y' if closing else '-'} | {stuck:4.1f} | "
              f"{v(truth[A], A):+.2f}, {v(truth[B], B):+.2f} | [{c(A)[0]:+.2f},{c(A)[1]:+.1f}] [{c(B)[0]:+.2f},{c(B)[1]:+.1f}]")
    print("\n== 처음 참이 된 시각")
    for k, t in sorted(first.items(), key=lambda kv: kv[1]):
        print(k, f"{t:.2f}")


main()
