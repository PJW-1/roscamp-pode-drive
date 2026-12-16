# 두 판의 움직이는 동안 cmd_vel · amcl_pose · scan · odom 간격 비교
import sys, numpy as np, rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
B = sys.argv[1]
def read(path, rob):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=path, storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    want = {f'/{rob}/{n}' for n in ('cmd_vel', 'amcl_pose', 'scan', 'odom')}
    r.set_filter(rosbag2_py.StorageFilter(topics=sorted(want & set(types))))
    out = {k: [] for k in want}; cv = []
    while r.has_next():
        top, data, t = r.read_next()
        out[top].append(t * 1e-9)
        if top.endswith('cmd_vel'):
            m = deserialize_message(data, get_message(types[top]))
            tw = m.twist if hasattr(m, 'twist') else m
            cv.append((t * 1e-9, tw.linear.x, tw.angular.z))
    return out, np.array(cv)
for tag in ('1214_s5_rpp2', '1214_s5_a3g'):
    for rob in ('pode1', 'pode3'):
        out, cv = read(f'{B}/{tag}_{rob}', rob)
        mov = cv[(np.abs(cv[:, 1]) > 0.01) | (np.abs(cv[:, 2]) > 0.05)][:, 0]
        # 움직이는 구간: 명령 사이가 1 s 안쪽으로 이어진 묶음
        def in_move(ts):
            idx = np.searchsorted(mov, ts)
            ok = np.zeros(len(ts), bool)
            for i, t in enumerate(ts):
                a = mov[idx[i] - 1] if idx[i] > 0 else -1e9
                b = mov[idx[i]] if idx[i] < len(mov) else 1e9
                ok[i] = (t - a < 0.5) and (b - t < 0.5)
            return ok
        line = f'{tag:13s} {rob} 움직인 {len(mov) / 20:5.0f} s |'
        for n in ('cmd_vel', 'amcl_pose', 'scan', 'odom'):
            ts = np.array(out[f'/{rob}/{n}'])
            if len(ts) < 3: line += f' {n} 없음 |'; continue
            d = np.diff(ts); m = in_move(ts[1:])
            dm = d[m] * 1000
            if len(dm) == 0: line += f' {n} - |'; continue
            line += f' {n} p50 {np.median(dm):4.0f} p95 {np.percentile(dm, 95):4.0f} 최대 {dm.max():5.0f} ms |'
        print(line)
