"""토픽을 만들어 잠깐 보내고 없애기를 되풀이한다(간격은 무작위)."""
import random, sys, time, rclpy
from std_msgs.msg import String
rclpy.init(); n = rclpy.create_node(f"churn{sys.argv[1]}"); c = 0; t = time.monotonic(); random.seed(int(sys.argv[1]))
while True:
    ps = [n.create_publisher(String, f"/t{i}", 10) for i in range(20)]
    end = time.monotonic() + random.uniform(0.0, 0.6)
    while time.monotonic() < end:
        for q in ps: q.publish(String(data="x"))
        time.sleep(random.uniform(0.001, 0.01))
    for q in ps: n.destroy_publisher(q)
    c += 20; time.sleep(random.uniform(0.0, 0.05))
    if time.monotonic() - t > 5: t = time.monotonic(); print(c, flush=True)
