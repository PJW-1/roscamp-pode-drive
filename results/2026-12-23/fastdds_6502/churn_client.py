"""ros2 param get처럼 pode_fsm의 파라미터 서비스에 붙었다 떨어지기를 되풀이한다(부르지는 않는다)."""
import random, sys, time, rclpy
from rcl_interfaces.srv import DescribeParameters, GetParameters, GetParameterTypes, ListParameters
rclpy.init(); n = rclpy.create_node(f"churn{sys.argv[1]}"); names = sys.argv[2:]; c = 0; t = time.monotonic(); random.seed(int(sys.argv[1]))
S = [(GetParameters, "get_parameters"), (DescribeParameters, "describe_parameters"), (GetParameterTypes, "get_parameter_types"), (ListParameters, "list_parameters")]
while True:
    cs = [n.create_client(a, f"{x}/{b}") for x in names for a, b in S for _ in range(5)]; time.sleep(random.uniform(0.0, 0.6))
    for q in cs: n.destroy_client(q)
    c += len(cs); time.sleep(random.uniform(0.0, 0.05))
    if time.monotonic() - t > 5: t = time.monotonic(); print(c, flush=True)
