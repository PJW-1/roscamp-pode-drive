#!/usr/bin/env python3
"""stay.py <판 폴더>...: 운반 로봇(pode1 · pode2)이 상자 옆 틈 앞 (0.540, 0.238)에서 머문 구간을 센다.
머묾: 참 자리가 구간 첫 자세에서 2 cm · 10도 안에 그대로이고, 구간 첫 자리가 그 점에서 0.10 m 안이며,
그동안 cmd_vel이 1 s마다 한 번 넘게 왔다(제어기가 몰고 있었다). 3 s 넘는 것만 센다.
함께 적는 것: 지나간 한 번마다 그 점 8 cm 안에 있던 시간(jpass와 같은 셈), 'Failed to make progress' 줄 수."""
import json, math, re, sys
from bisect import bisect_left, bisect_right
from pathlib import Path
import rosbag2_py as rb
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
SPOT, NEAR, PASS_R = (0.540, 0.238), 0.10, 0.08
MOVE_M, TURN_RAD, MIN_S, WINDOW_S = 0.02, math.radians(10), 3.0, 1.0
CARRIERS = ["pode1", "pode2"]
def adiff(a, b): return abs((a - b + math.pi) % (2 * math.pi) - math.pi)
def load(folder):
    # 압축 안 된 bag(녹화기가 끝맺지 못해 reindex로 메타데이터만 다시 만든 판)은 압축 읽개가 받지 않는다
    reader = rb.SequentialCompressionReader() if "compression_mode: FILE" in (folder / "bag/metadata.yaml").read_text() else rb.SequentialReader()
    reader.open(rb.StorageOptions(uri=str(folder / "bag"), storage_id="mcap"), rb.ConverterOptions("", ""))
    want = [t for t in reader.get_all_topics_and_types() if t.name.endswith(("/sim/truth", "/cmd_vel"))]
    types = {t.name: get_message(t.type) for t in want}
    truth = {r: [] for r in CARRIERS}; cmd = {r: [] for r in CARRIERS}; clock = []
    while reader.has_next():
        topic, raw, ns = reader.read_next()
        r = topic.split("/")[1]
        if topic not in types or r not in CARRIERS and not topic.endswith("/sim/truth"):
            continue
        m = deserialize_message(raw, types[topic])
        if topic.endswith("/sim/truth"):
            s = m.header.stamp; t = s.sec + s.nanosec * 1e-9
            if r == "pode1": clock.append((ns, t))
            if r in CARRIERS:
                q = m.pose.pose.orientation
                truth[r].append((t, m.pose.pose.position.x, m.pose.pose.position.y, 2 * math.atan2(q.z, q.w)))
        else:
            cmd[r].append(ns)
    keys = [c[0] for c in clock]
    simt = lambda ns: clock[max(0, bisect_right(keys, ns) - 1)][1]
    return truth, {r: sorted(simt(ns) for ns in cmd[r]) for r in CARRIERS}
def stays(tr, cmds, window=WINDOW_S):
    """plan.md 4절의 머묾: 첫 자리가 SPOT에서 NEAR 안인 표본에서 시작해, 자리 · 방향이 그 첫 자세에서 MOVE_M · TURN_RAD 안에 그대로이고
    끝나는 window(1 s)마다 cmd_vel이 한 번 넘게 온(제어기가 몰던) 동안 늘린 구간이 MIN_S를 넘으면 머묾 하나다.
    머묾을 찾으면 그 끝 다음 표본부터, 못 찾으면 바로 다음 표본부터 다시 본다. 그래서 구간은 서로 겹치지 않고 저마다 정의를 채운다.
    window=None이면 cmd_vel을 1 s 창마다가 아니라 구간 평균(1 Hz 넘음)으로 본다(처음 판 도구의 읽기, README 10절 견줌용).
    (12-18 Codex: 처음 판은 첫 표본에 고정해 건너뛰어 놓쳤고, 둘째 판은 겹치는 구간을 사슬로 합쳐 2 cm를 넘었고 평균 빈도로 끊긴 명령을 놓쳤다)"""
    out = []
    i = 0
    while i < len(tr):
        t0, x0, y0, a0 = tr[i]
        if math.hypot(x0 - SPOT[0], y0 - SPOT[1]) > NEAR:
            i += 1
            continue
        j = i
        while j + 1 < len(tr):
            t, x, y, a = tr[j + 1]
            if math.hypot(x - x0, y - y0) > MOVE_M or adiff(a, a0) > TURN_RAD:
                break
            if window and t - t0 >= window and bisect_left(cmds, t) - bisect_left(cmds, t - window) <= 1:
                break
            j += 1
        t1 = tr[j][0]
        n = bisect_left(cmds, t1) - bisect_left(cmds, t0)
        if t1 - t0 > MIN_S and (window or n > t1 - t0):
            out.append((t0, t1, x0, y0, math.degrees(a0), n / (t1 - t0)))
            i = j + 1
        else:
            i += 1
    return out


def passes(tr):
    out = []; inside = None
    for t, x, y, a in tr:
        near = math.hypot(x - SPOT[0], y - SPOT[1]) < PASS_R
        if near and inside is None: inside = t
        if not near and inside is not None: out.append((inside, t)); inside = None
    return out
def main():
    res = {}
    for arg in sys.argv[1:]:
        folder = Path(arg); truth, cmds = load(folder)
        log = (folder / "launch.log").read_text(errors="replace")
        fails = {r: len(re.findall(rf"\[{r}\.controller_server\]: Failed to make progress", log)) for r in ["pode1", "pode2", "pode3"]}
        row = {"stays": [], "passes": [], "fails": fails}
        for r in CARRIERS:
            row["stays"] += [dict(robot=r, t0=round(a, 1), t1=round(b, 1), s=round(b - a, 1), x=round(x, 3), y=round(y, 3), yaw=round(d), cmd_hz=round(h, 1)) for a, b, x, y, d, h in stays(truth[r], cmds[r])]
            row["passes"] += [dict(robot=r, t0=round(a, 1), s=round(b - a, 1)) for a, b in passes(truth[r])]
        st = row["stays"]; ps = row["passes"]
        row["n_stay"], row["stay_s"] = len(st), round(sum(s["s"] for s in st), 1)
        row["n_pass"], row["pass_over3"], row["pass_over3_s"] = len(ps), sum(p["s"] > 3 for p in ps), round(sum(p["s"] for p in ps if p["s"] > 3), 1)
        res[folder.name] = row
        print(f"== {folder.name}: stays>3s {row['n_stay']} ({row['stay_s']} s); passes {row['n_pass']}, dwell>3s {row['pass_over3']} ({row['pass_over3_s']} s); progress fails {fails}")
        for s in st: print(f"  stay {s}")
        print("  passes " + " ".join(f"{p['robot']}@{p['t0']}:{p['s']}" for p in ps))
    json.dump(res, open("stay.json", "w"), indent=1)  # 지금 폴더에 쓴다


if __name__ == "__main__":
    main()
