"""예행 bag에서 마지막 움직이는 명령의 시각과 그 뒤 그 자리에서 가장 멀리 간 거리를 잰다. stop_time.py BAG폴더..."""
import math, sys, time
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
for bag in sys.argv[1:]:
    r = SequentialReader(); r.open(StorageOptions(bag, "mcap"), ConverterOptions("", ""))
    cmd, odom = [], []
    while r.has_next():
        topic, data, t = r.read_next()
        if topic.endswith("/cmd_vel"):
            m = deserialize_message(data, Twist)
            if abs(m.linear.x) + abs(m.angular.z) > 1e-3: cmd.append(t * 1e-9)
        elif topic.endswith("/odom"):
            p = deserialize_message(data, Odometry).pose.pose.position; odom.append((t * 1e-9, p.x, p.y))
    if not cmd: print(bag.split("/")[-1], "움직이는 명령 없음"); continue
    at = min(odom, key=lambda o: abs(o[0] - cmd[-1])); f = lambda s: time.strftime("%T", time.localtime(s)) + ("%.2f" % (s % 1))[1:]
    print(bag.split("/")[-1], "움직이는 명령", f(cmd[0]), "~", f(cmd[-1]), "그 뒤 가장 멀리 간 거리 %.1f cm" % (100 * max(math.dist(at[1:], o[1:]) for o in odom if o[0] >= at[0])))
