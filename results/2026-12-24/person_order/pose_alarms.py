#!/usr/bin/env python3
"""위치 잃음 확인(LOC_WATCH)이 울린 것을 참 자리로 가른다(기록만, 판정 아님). pose_alarms.py <판 폴더> → pose_alarms.json과 요약 글.
오차 = 로봇이 말한 자리(/podeN/state)와 gz 참 자리(/podeN/sim/truth)의 차이. 울리기 전 HOLD_S 동안의 가장 큰 값으로 본다.
헛경보: 그동안 오차가 자리 5 cm · 방향 10도를 넘은 적이 없는데 울린 것(movers_1에서 멀쩡한 두 로봇의 AMCL 오차는 최대 4.0 cm · 4.8도).
놓침: 자리 10 cm나 방향 20도를 넘은 채 LATE_S 넘게 달리는데도 울리지 않은 구간."""
import json
import math
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import items  # noqa: E402
import judge as jd  # noqa: E402

HOLD_S = 4.0  # 로봇은 1초마다 재어 3초 이어지면 울린다
FINE, LOST = (0.05, 10.0), (0.10, 20.0)  # (m, 도)
LATE_S = 10.0
SAID = re.compile(r"\[(\d+\.\d+)\] \[(pode\d)\.pode_fsm\]: (POSE_SUSPECT|POSE_RECOVERED) (.*)")


def errors(said, truth):
    """[(시각, 자리 오차 m, 방향 오차 도)]. 참 자리가 없는 때는 뺀다."""
    out = []
    for t, x, y, yaw in said:
        if g := items.at(truth, t):
            out.append((t, math.dist((x, y), g[:2]), abs(math.degrees(math.remainder(yaw - g[2], math.tau)))))
    return out


def over(e, limit):
    return e[1] > limit[0] or e[2] > limit[1]


def sort_alarms(alarms, err):
    """울린 때마다 (시각, 가장 큰 자리 오차 cm, 방향 오차 도, 종류). 오차 기록이 없으면 "모름"."""
    out = []
    for t in alarms:
        near = [e for e in err if t - HOLD_S <= e[0] <= t]
        kind = "모름" if not near else "맞음" if any(over(e, FINE) for e in near) else "헛경보"
        out.append((round(t, 1), *(round(max((e[k] for e in near), default=math.nan) * s, 1) for k, s in ((1, 100), (2, 1))), kind))
    return out


def missed(err, alarms):
    """크게 틀린 채 LATE_S 넘게 이어졌는데 그 구간의 첫 LATE_S 안에 울리지 않은 구간 [(시작, 길이)]. 기록이 1초 넘게 비면 나눈다."""
    out, run = [], []
    for e in [*err, None]:
        if e and over(e, LOST) and (not run or e[0] - run[-1] <= 1.0):
            run.append(e[0])
            continue
        if run and run[-1] - run[0] > LATE_S and not any(run[0] - HOLD_S <= t <= run[0] + LATE_S for t in alarms):
            out.append((round(run[0], 1), round(run[-1] - run[0], 1)))
        run = [e[0]] if e and over(e, LOST) else []
    return out


def read(folder):
    """로봇마다 말한 자리 · 참 자리를 받은 벽시계 시각으로."""
    import rosbag2_py as rb
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    reader = rb.SequentialCompressionReader()
    reader.open(rb.StorageOptions(uri=str(folder / "bag"), storage_id="mcap"), rb.ConverterOptions("", ""))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
    said, truth, clock = {r: [] for r in jd.ROBOTS}, {r: [] for r in jd.ROBOTS}, []
    while reader.has_next():
        topic, raw, ns = reader.read_next()
        robot, _, kind = topic[1:].partition("/")
        if robot not in said or kind not in ("state", "sim/truth"):
            continue
        m = deserialize_message(raw, types[topic])
        if kind == "state":
            if (m.pose.x, m.pose.y) != (0.0, 0.0):  # 자리를 아직 모르는 보고
                said[robot].append((ns * 1e-9, m.pose.x, m.pose.y, m.pose.theta))
        else:
            p, q, s = m.pose.pose.position, m.pose.pose.orientation, m.header.stamp
            truth[robot].append((ns * 1e-9, p.x, p.y, 2.0 * math.atan2(q.z, q.w)))
            clock.append((ns * 1e-9, s.sec + s.nanosec * 1e-9))
    return said, truth, sorted(clock)


def main():
    folder = Path(sys.argv[1])
    said, truth, clock = read(folder)
    sim = jd.ps.SimClock(clock)
    log = [(float(m[1]), *m.groups()[1:]) for m in SAID.finditer(jd.log_text(folder))]
    out = {}
    for r in jd.ROBOTS:
        rang = [t for t, who, code, _ in log if who == r and code == "POSE_SUSPECT"]
        err = errors(said[r], sorted(truth[r]))
        out[r] = {"alarms": [(round(sim(t), 1), *rest) for t, (_, *rest) in zip(rang, sort_alarms(rang, err), strict=True)],
                  "recovered": [round(sim(t), 1) for t, who, code, _ in log if who == r and code == "POSE_RECOVERED"],
                  "missed": [(round(sim(t), 1), long) for t, long in missed(err, rang)]}
        kinds = [a[-1] for a in out[r]["alarms"]]
        print(f"- {r}: 울림 {len(kinds)}번(헛경보 {kinds.count('헛경보')}, 맞음 {kinds.count('맞음')}, 모름 {kinds.count('모름')}), "
              f"되찾음 {len(out[r]['recovered'])}번, 놓침 {len(out[r]['missed'])}번 "
              f"| (시뮬 초, 자리 cm, 방향 도, 종류) {out[r]['alarms']} | 놓침(시작, 길이 s) {out[r]['missed']}")
    (folder / "pose_alarms.json").write_text(json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")


if __name__ == "__main__":
    main()
