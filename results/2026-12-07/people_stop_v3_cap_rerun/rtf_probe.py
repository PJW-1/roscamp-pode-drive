"""실시간 비(RTF) 재기: /clock(sim 초)과 벽시계를 1 s마다 적고, 끝나면 요약한다.
사용: rtf_probe.py <출력 tsv>            (TERM으로 끝낸다)
      rtf_probe.py --summary <tsv> [legs 폴더]
RTF = sim이 흐른 시간 / 벽시계가 흐른 시간. sim이 처음 흐르기 시작한 뒤의 표본만 쓴다."""
import sys
import time


def probe(path):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rosgraph_msgs.msg import Clock

    import signal
    stop = [False]
    # 비대화형 셸의 배경 작업은 INT를 무시한다: TERM으로 끝낸다
    signal.signal(signal.SIGTERM, lambda *_: stop.__setitem__(0, True))
    rclpy.init()
    node = rclpy.create_node("g10_rtf_probe")
    last = [None]
    node.create_subscription(Clock, "/clock", lambda m: last.__setitem__(
        0, m.clock.sec + m.clock.nanosec * 1e-9), qos_profile_sensor_data)
    with open(path, "w", encoding="utf-8") as out:
        out.write("wall\tsim\n")
        nxt = time.monotonic()
        try:
            while rclpy.ok() and not stop[0]:
                rclpy.spin_once(node, timeout_sec=0.05)
                if time.monotonic() >= nxt:
                    nxt += 1.0
                    if last[0] is not None:
                        out.write(f"{time.time():.3f}\t{last[0]:.3f}\n")
                        out.flush()
        except KeyboardInterrupt:
            pass


def summary(path, window_s=60.0):
    rows = []
    with open(path, encoding="utf-8") as f:
        next(f)
        for line in f:
            w, s = line.split()
            rows.append((float(w), float(s)))
    rows = [r for r in rows if r[1] > 0.0]
    if len(rows) < 2:
        print("RTF: 표본 부족")
        return 1
    total = (rows[-1][1] - rows[0][1]) / (rows[-1][0] - rows[0][0])
    worst, k = None, 0
    for i in range(len(rows)):
        while rows[i][0] - rows[k][0] > window_s:
            k += 1
        if rows[i][0] - rows[k][0] >= window_s * 0.9:
            r = (rows[i][1] - rows[k][1]) / (rows[i][0] - rows[k][0])
            worst = r if worst is None else min(worst, r)
    print(f"RTF 전체 {total:.3f} (표본 {len(rows)}, 벽 {rows[-1][0] - rows[0][0]:.0f} s, "
          f"sim {rows[-1][1] - rows[0][1]:.0f} s), {window_s:.0f} s 창 최소 "
          f"{'없음' if worst is None else f'{worst:.3f}'}")
    return 0


if __name__ == "__main__":
    if sys.argv[1] == "--summary":
        sys.exit(summary(sys.argv[2]))
    probe(sys.argv[1])
