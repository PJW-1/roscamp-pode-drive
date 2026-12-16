#!/usr/bin/env python3
"""판 뒤 IMU 기록 확인: bag에 담긴 imu_raw의 주기 · 시간과 IMU 노드 CPU(기록만, 판정에 쓰지 않는다).

ROS 환경에서, drive.sh down 뒤 · pack 전에(압축하면 못 읽는다):
    python3 imu_report.py pode2 <robot/pode2/TAG 폴더> [cpu_TAG.csv]
"""
import csv
import sys
from pathlib import Path


def times(bag, topics):
    import rosbag2_py
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id="mcap"),
                rosbag2_py.ConverterOptions("", ""))
    reader.set_filter(rosbag2_py.StorageFilter(topics=topics))
    out = {t: [] for t in topics}
    while reader.has_next():
        topic, _, t = reader.read_next()
        out[topic].append(t / 1e9)
    return out


def line(name, t, ref):
    if len(t) < 2:
        return f"{name}: 메시지 {len(t)}개(담기지 않음)"
    span, whole = t[-1] - t[0], ref[-1] - ref[0] if len(ref) > 1 else 0.0
    share = f", 라이다 기록 시간의 {100 * span / whole:.0f} %" if whole else ""
    gap = max(b - a for a, b in zip(t, t[1:]))
    return (f"{name}: {len(t)}개, {(len(t) - 1) / span:.1f} Hz, 담긴 시간 {span:.1f} s{share},"
            f" 가장 긴 빈틈 {gap:.2f} s")


def cpu(path):
    rows = {}
    for r in csv.DictReader(path.open(encoding="utf-8")):
        if r["kind"] in ("proc", "board") and r["cpu_pct"]:
            rows.setdefault("board" if r["kind"] == "board" else r["name"], []).append(float(r["cpu_pct"]))
    mean = {k: sum(v) / len(v) for k, v in rows.items()}
    imu = mean.get("main_node")  # pinky_imu_bno055의 실행 파일 이름
    return (f"보드 {mean.get('board', float('nan')):.1f} %, IMU 노드 "
            + ("기록 없음" if imu is None else f"한 코어의 {imu:.1f} %(보드로 {imu / 4:.1f} %p)"))


def main(argv):
    if len(argv) not in (2, 3):
        print(__doc__, file=sys.stderr)
        return 2
    imu, scan = f"/{argv[0]}/imu_raw", f"/{argv[0]}/scan"
    got = times(Path(argv[1]), [imu, scan])
    print(line(imu, got[imu], got[scan]))
    print(line(scan, got[scan], got[scan]))
    if len(argv) == 3:
        print("CPU 평균:", cpu(Path(argv[2])))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
