"""멈춤을 겪는 쪽: pode_fsm과 같은 구조(참가자 하나, 받는 토픽 여러 개, 주 실행기 + 보조 실행기)."""
import ctypes, os, sys, threading, time
ctypes.CDLL(None).prctl(0x59616d61, ctypes.c_ulong(-1).value, 0, 0, 0)   # 같은 사용자의 gdb가 붙을 수 있게
import rclpy
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
n = sys.argv[1]; rclpy.init()
a = rclpy.create_node(f"victim{n}", namespace=f"v{n}"); b = rclpy.create_node(f"victim{n}_in", namespace=f"v{n}")
last = [time.monotonic()]; got = [0]
def beat(_): last[0] = time.monotonic(); got[0] += 1
b.create_subscription(String, "/beat", beat, 10)
for i in range(20): a.create_subscription(String, f"/t{i}", lambda m: None, 10)
p = a.create_publisher(String, "state", 10); a.create_timer(0.2, lambda: p.publish(String(data=n)))
e = SingleThreadedExecutor(); e.add_node(b); threading.Thread(target=e.spin, daemon=True).start()
m = MultiThreadedExecutor(num_threads=8); m.add_node(a); threading.Thread(target=m.spin, daemon=True).start()
t0 = time.monotonic(); told = False
while True:
    time.sleep(0.5); s = time.monotonic() - last[0]
    if got[0] and s > 5 and not told: told = True; print(f"HANG victim{n} pid {os.getpid()} last={last[0]:.1f} t={time.monotonic()-t0-s:.1f}s got={got[0]}", flush=True)
    if told and s < 1: told = False; print(f"BACK victim{n} t={time.monotonic()-t0:.1f}s", flush=True)
