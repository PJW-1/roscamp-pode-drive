# 녹화에서 detection 간격과 BLOCKED 구간을 센다. 사용: python3 gaps.py <bag 폴더> [kill_t.txt]
import sys
import rosbag2_py
from rclpy.serialization import deserialize_message
from fleet_interfaces.msg import RobotState
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=sys.argv[1], storage_id=""), rosbag2_py.ConverterOptions("", ""))
det, st = [], []
while r.has_next():
    t, d, ts = r.read_next()
    if t == "/pode1/vision/detections": det.append(ts / 1e9)
    elif t == "/pode1/state":
        m = deserialize_message(d, RobotState); st.append((ts / 1e9, m.state, m.obstacle_kind))
t0 = det[0]
bl = [s for s in st if s[1] == RobotState.STATE_BLOCKED and s[2]]
b0, b1 = bl[0][0], bl[-1][0]
gaps = [(det[i] - det[i-1], det[i-1] - t0) for i in range(1, len(det)) if det[i] - det[i-1] > 0.2]
if len(sys.argv) > 2:  # stop 칸: 대역 종료 시각까지만
    b1 = min(b1, float(open(sys.argv[2]).read().strip()))
# BLOCKED 구간 [b0, b1]과 겹치는 간격 모두(양 끝을 가로지르는 간격 포함)
inb = [i for i in range(1, len(det)) if det[i] > b0 and det[i-1] < b1]
mx = max((det[i] - det[i-1] for i in inb), default=None)
print(f"detections {len(det)} span {det[-1]-t0:.1f}s; gaps>0.2 (gap, s after first): {[(round(g,3), round(a,1)) for g, a in gaps]}")
print(f"BLOCKED with kind {b0-t0:.1f}~{b1-t0:.1f}s; max gap inside BLOCKED window {mx:.3f}s")
