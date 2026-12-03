"""주문 없는 OrderBoard를 1 Hz로 내며 run_mode를 키로 바꾼다 (실물 청소 혼자 판, 가짜 central 대신)."""
import signal
import sys
import threading
import time

import rclpy
from fleet_interfaces.msg import OrderBoard
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions

KEYS = {"r": OrderBoard.MODE_RUN, "s": OrderBoard.MODE_STOP}


def main():
    log = open(sys.argv[1], "a", encoding="utf-8")
    # Ctrl+C에도 STOP을 내고 내리도록 rclpy의 신호 처리를 끈다
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    # SIGTERM · SIGHUP(터미널 닫힘)도 Ctrl+C와 같은 길로 끝낸다
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    signal.signal(signal.SIGHUP, signal.default_int_handler)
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
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spinner = threading.Thread(target=executor.spin)
    spinner.start()
    publish()
    note(f"run_mode {mode[0]} (r = RUN, s = STOP, q = 끝)")
    try:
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
    except KeyboardInterrupt:
        pass
    finally:
        # 타이머를 먼저 멈추고 STOP을 낸 뒤 내린다(관제가 마지막 RUN을 붙잡지 않게)
        mode[0] = OrderBoard.MODE_STOP
        executor.shutdown()
        spinner.join(timeout=2.0)
        for _ in range(3):
            publish()
            time.sleep(0.2)
        note(f"run_mode {mode[0]} (판 스위치 끝)")
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
