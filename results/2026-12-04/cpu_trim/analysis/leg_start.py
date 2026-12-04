"""구간 첫 1 s와 그 뒤의 G 계산 시간 최대, 40 ms 넘은 자리."""
import sys

import rosbag2_py
from rclpy.serialization import deserialize_message
from std_msgs.msg import Float32
for bag in sys.argv[1:]:
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id=''), rosbag2_py.ConverterOptions('', ''))
    r.set_filter(rosbag2_py.StorageFilter(topics=['/pode2/FollowPathMPPI_G/compute_ms']))
    calls = []
    while r.has_next():
        _, d, ts = r.read_next(); calls.append((ts / 1e9, deserialize_message(d, Float32).data))
    legs = []
    for t, v in calls:
        if not legs or t - legs[-1][-1][0] > 3: legs.append([])
        legs[-1].append((t, v))
    out = []
    for leg in legs:
        t0 = leg[0][0]
        first = [v for t, v in leg if t - t0 <= 1.0]; rest = [v for t, v in leg if t - t0 > 1.0]
        out.append('n %d: 첫 1 s 최대 %.1f(첫 호출 %.1f) · 그 뒤 최대 %.1f · 40 ms 넘은 자리 %s' % (len(leg), max(first), leg[0][1], max(rest) if rest else 0, ['%.2f s=%.0f' % (t - t0, v) for t, v in leg if v > 40]))
    print(bag.split('/')[-1], '|', ' || '.join(out))
