"""5단계 판정 6(O 출발 품질): 다리마다 멈춤(5 mm 안 0.5 s 넘게), 내려가는 줄(y 0.80 ~ 0.665)에서 줄 x 0.20과의 옆 오차.
다리 구간은 measure_o_exit.py의 departures()와 같다. 멈춘 때 관제 기록에 그 로봇의 LOCAL_YIELD · BLOCKED_WAIT · DOCK_QUEUED · ZONE 기다림이 있으면 교통 멈춤으로 따로 센다.
쓰기: o_exit_quality.py <measure_o_exit.py 경로> <bag 폴더> <관제 기록 폴더> TAG:로봇 ..."""
import importlib.util, json, math, sys
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

spec = importlib.util.spec_from_file_location('m', sys.argv[1]); M = importlib.util.module_from_spec(spec); spec.loader.exec_module(M)
BAGS, RECS = sys.argv[2], sys.argv[3]
LINE_X, Y_TOP, Y_END = 0.20, 0.80, 0.665
WAIT = ('LOCAL_YIELD', 'BLOCKED_WAIT', 'DOCK_QUEUED', 'ZONE_WAIT', 'CLEAN_LINE_WAIT')
for arg in sys.argv[4:]:
    tag, rob = arg.split(':')
    ev = [d for d in (json.loads(l) for l in open(f'{RECS}/fleet_{tag}.jsonl')) if d.get('out') == 'EventOut' and d.get('robot') == rob]
    for t0, t1 in M.departures(BAGS, tag, rob):
        r = rosbag2_py.SequentialReader()
        r.open(rosbag2_py.StorageOptions(uri=f'{BAGS}/{tag}_{rob}', storage_id='mcap'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
        types = {t.name: t.type for t in r.get_all_topics_and_types()}
        r.set_filter(rosbag2_py.StorageFilter(topics=[f'/{rob}/state']))
        pts = []
        while r.has_next():
            _, data, t = r.read_next(); ts = t / 1e9
            if t0 <= ts <= t1:
                m = deserialize_message(data, get_message(types[f'/{rob}/state'])); pts.append((ts, m.pose.x, m.pose.y))
        # 처음 움직인 뒤부터 멈춤 찾기
        i0 = next((i for i, p in enumerate(pts) if math.dist(p[1:], pts[0][1:]) > 0.005), len(pts))
        stops, a = [], i0
        for i in range(i0, len(pts)):
            if math.dist(pts[i][1:], pts[a][1:]) > 0.005:
                if pts[i - 1][0] - pts[a][0] > 0.5: stops.append((pts[a][0], pts[i - 1][0]))
                a = i
        if pts and pts[-1][0] - pts[a][0] > 0.5 and a >= i0: stops.append((pts[a][0], pts[-1][0]))
        traffic = [s for s in stops if any(s[0] - 1 <= e['t'] <= s[1] + 0.5 and e['code'] in WAIT for e in ev)]
        dxs = [x - LINE_X for _, x, y in pts if Y_END <= y <= Y_TOP]
        west = -min(dxs) if dxs else float('nan'); east = max(dxs) if dxs else float('nan')
        over = dxs and west > 0.02
        wob = dxs and west > 0.01 and east > 0.01
        print(f'{tag} {rob}@{t0 % 1000:.0f} | 멈춤 0.5 s 넘음 {len(stops) - len(traffic)}번(교통 {len(traffic)}번) '
              f'{[round(b - a, 1) for a, b in stops]} | 내려가는 줄 옆 오차 서 {west * 100:4.1f} · 동 {east * 100:4.1f} cm (표본 {len(dxs)}) '
              f'| 넘침 {"있음" if over else "없음"} · 흔들림 {"있음" if wob else "없음"}')
