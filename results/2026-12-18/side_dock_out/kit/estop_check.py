"""비상정지 노드 확인(읽기만). 0 = 떠 있고 해제 상태, 1 = 없음 · 둘 이상 · 대역, 3 = 정지 중."""
import sys
import time

import rclpy
from fleet_interfaces.msg import EStop
from fleet_interfaces.srv import EStopRelease
from rcl_interfaces.srv import GetParameters
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

WAIT_S = 15.0

rclpy.init()
node = rclpy.create_node("estop_check")
got = []
qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                 durability=DurabilityPolicy.TRANSIENT_LOCAL)
node.create_subscription(EStop, "/safety/estop", got.append, qos)
# 해제 서비스는 진짜 estop 노드에만 있다(대역 estop_stub에는 없음)
release = node.create_client(EStopRelease, "/safety/release")
end = time.monotonic() + WAIT_S
while time.monotonic() < end and not (got and release.service_is_ready()):
    rclpy.spin_once(node, timeout_sec=0.2)
settle = time.monotonic() + 2.0  # 늦게 보이는 둘째 발행자
while got and time.monotonic() < settle:
    rclpy.spin_once(node, timeout_sec=0.2)
infos = node.get_publishers_info_by_topic("/safety/estop")
pubs = len(infos)
ready = release.service_is_ready()
# 같은 노드가 값과 해제 서비스를 함께 내는지, 지금 살아 있는지(파라미터 읽기에 답하는지) 본다
name = space = ""
same = alive = False
if pubs == 1:
    name, space = infos[0].node_name, infos[0].node_namespace
    try:
        same = any(n == "/safety/release"
                   for n, _ in node.get_service_names_and_types_by_node(name, space))
    except Exception:  # 그 사이 사라진 노드
        same = False
    ask = node.create_client(GetParameters, f"{space.rstrip('/')}/{name}/get_parameters")
    if same and ask.wait_for_service(timeout_sec=5.0):
        reply = ask.call_async(GetParameters.Request(names=["use_sim_time"]))
        rclpy.spin_until_future_complete(node, reply, timeout_sec=5.0)
        alive = reply.done() and reply.result() is not None
node.destroy_node()
rclpy.shutdown()

if not got or not pubs:
    print(f"비상정지 노드가 없다: {WAIT_S:.0f}초 안에 /safety/estop 값을 받지 못함"
          " (팀원 PC에서 estop_node가 떠 있고 같은 디스커버리 서버를 쓰는지 본다)")
    sys.exit(1)
if pubs != 1 or not ready or not same:
    print(f"비상정지 노드가 이상하다: 발행자 {pubs}개(1이어야 함), /safety/release 서비스"
          f" {'있음' if ready else '없음'}, 같은 노드 {'맞음' if same else '아님(대역으로 보임)'}")
    sys.exit(1)
if not alive:
    print(f"비상정지 노드 {space.rstrip('/')}/{name}가 답하지 않는다(죽었거나 끊김)")
    sys.exit(1)
msg = got[-1]
if msg.active:
    print(f"비상정지 중이다(source={msg.source}, stamp {msg.stamp.sec}.{msg.stamp.nanosec:09d}):"
          " 해제한 뒤 다시 한다. 정지 중에 켜면 로봇이 IDLE이 되지 않는다")
    sys.exit(3)
print(f"비상정지 노드 확인: 해제 상태(source={msg.source})")
