"""50 ms(인자로 바꿈)를 넘은 G 호출의 시각과 그 앞뒤 초의 top 프로세스."""
import datetime
import sys

import rosbag2_py
sys.path.insert(0, '.')
import top_avg
from rclpy.serialization import deserialize_message
from std_msgs.msg import Float32
tag = sys.argv[1]; thr = float(sys.argv[2]) if len(sys.argv) > 2 else 50.0
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=f'robot/{tag}', storage_id=''), rosbag2_py.ConverterOptions('', ''))
r.set_filter(rosbag2_py.StorageFilter(topics=['/pode2/FollowPathMPPI_G/compute_ms']))
calls = []
while r.has_next():
    _, d, ts = r.read_next(); calls.append((ts / 1e9, deserialize_message(d, Float32).data))
legs = []; 
for t, v in calls:
    if not legs or t - legs[-1][-1][0] > 3: legs.append([])
    legs[-1].append((t, v))
fr = {f['t']: f for f in top_avg.frames(open(f'robot/top_{tag}.txt', errors='replace').read().splitlines())}
def procs(hms):
    f = fr.get(hms)
    if not f: return '칸 없음'
    agg = {}
    for (_, n), v in f['procs'].items(): agg[n] = agg.get(n, 0) + v
    return 'id %.1f | ' % f['idle'] + ' '.join('%s:%.0f' % (n[:15], v) for n, v in sorted(agg.items(), key=lambda x: -x[1])[:9])
for i, leg in enumerate(legs):
    t0 = leg[0][0]
    print('구간', i, datetime.datetime.fromtimestamp(t0).strftime('%H:%M:%S.%f')[:-4], '~', datetime.datetime.fromtimestamp(leg[-1][0]).strftime('%H:%M:%S'), 'n', len(leg), 'max %.1f' % max(v for _, v in leg))
    for t, v in leg:
        if v > thr:
            hms = datetime.datetime.fromtimestamp(t).strftime('%H:%M:%S')
            print('  %.1f ms @ %s (구간 안 %.2f s)' % (v, datetime.datetime.fromtimestamp(t).strftime('%H:%M:%S.%f')[:-4], t - t0))
            for d in (-1, 0, 1):
                h = (datetime.datetime.fromtimestamp(t) + datetime.timedelta(seconds=d)).strftime('%H:%M:%S')
                print('     ', h, procs(h))
