"""다른 프로그램들: beat = 계속 보내는 쪽, live N = 가만히 떠 있는 참가자 N개, churn = 토픽을 만들었다 없앴다 한다."""
import sys, time, rclpy
from rclpy.context import Context
from std_msgs.msg import String
k = sys.argv[1]
if k == "beat":
    rclpy.init(); n = rclpy.create_node("beat"); p = n.create_publisher(String, "/beat", 10)
    while True: p.publish(String(data="x")); time.sleep(0.05)
if k == "live":
    keep = []
    for i in range(int(sys.argv[2])):
        c = Context(); rclpy.init(context=c); keep.append(rclpy.create_node(f"live{sys.argv[3]}_{i}", context=c))
    while True: time.sleep(1)
if k == "churn":
    rclpy.init(); n = rclpy.create_node(f"churn{sys.argv[2]}"); c = 0; t = time.monotonic()
    while True:
        ps = [n.create_publisher(String, f"/t{i}", 10) for i in range(20)]; time.sleep(float(sys.argv[3]))
        for q in ps: n.destroy_publisher(q)
        c += 20; time.sleep(float(sys.argv[3]))
        if time.monotonic() - t > 15: t = time.monotonic(); print(f"churn{sys.argv[2]} 없앤 토픽 {c}", flush=True)
