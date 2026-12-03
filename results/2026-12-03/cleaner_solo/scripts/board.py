"""주문 없는 OrderBoard를 1 Hz로 내며 run_mode를 키로 바꾼다 (실물 청소 혼자 판, 가짜 central 대신)."""
import sys
import threading
import time

import rclpy
from fleet_interfaces.msg import OrderBoard
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

KEYS = {"r": OrderBoard.MODE_RUN, "s": OrderBoard.MODE_STOP}


def main():
    log = open(sys.argv[1], "a", encoding="utf-8")
    rclpy.init()
    node = rclpy.create_node("clean_solo_board")
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pub = node.create_publisher(OrderBoard, "/central/orders", qos)
    mode = [OrderBoard.MODE_STOP]

    def publish():
        pub.publish(OrderBoard(run_mode=mode[0], orders=[], stamp=node.get_clock().now().to_msg()))

    def note(text):
        line = f"{time.strftime('%H:%M:%S')}.{int(time.time() * 1000) % 1000:03d} {text}"
        print(line, flush=True)
        log.write(line + "\n")
        log.flush()

    node.create_timer(1.0, publish)
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    publish()
    note(f"run_mode {mode[0]} (r = RUN, s = STOP, q = 끝)")
    for raw in sys.stdin:
        key = raw.strip().lower()
        if key == "q":
            break
        if key in KEYS:
            mode[0] = KEYS[key]
            publish()
            note(f"run_mode {mode[0]}")
        else:
            print("r, s, q 가운데 하나", flush=True)
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
