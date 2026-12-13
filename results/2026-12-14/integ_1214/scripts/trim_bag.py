"""bag을 처음부터 limit_s까지만 새 bag으로 옮긴다. 사용: trim_bag.py <in bag dir> <out bag dir> <limit_s>"""
import sys
import rosbag2_py
src, dst, limit = sys.argv[1], sys.argv[2], float(sys.argv[3])
rd = rosbag2_py.SequentialReader()
rd.open(rosbag2_py.StorageOptions(uri=src, storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
wr = rosbag2_py.SequentialWriter()
wr.open(rosbag2_py.StorageOptions(uri=dst, storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
for i, t in enumerate(rd.get_all_topics_and_types()):
    wr.create_topic(rosbag2_py.TopicMetadata(id=i, name=t.name, type=t.type, serialization_format="cdr"))
t0 = None; n = kept = 0
while rd.has_next():
    topic, data, t = rd.read_next()
    t0 = t if t0 is None else t0
    n += 1
    if (t - t0) / 1e9 <= limit:
        wr.write(topic, data, t); kept += 1
print("messages", n, "kept", kept)
