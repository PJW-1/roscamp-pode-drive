"""Operator stand-in: calls /fleet/reinstate once and appends the answer to <out>/reinstate.jsonl.

python3 operator.py <out_dir> <robot> <EMPTY|NONE>
"""
import json
import sys
import time

import rclpy
from fleet_interfaces.srv import Reinstate
from service_bridge.tools.common import load_default_contract


def main():
    out, robot, basket = sys.argv[1:4]
    rclpy.init()
    node = rclpy.create_node("restart_run_operator")
    client = node.create_client(Reinstate, load_default_contract().name("reinstate"))
    row = {"robot": robot, "basket": basket, "t_call": round(time.time(), 3)}
    if not client.wait_for_service(timeout_sec=10.0):
        row.update(accepted=None, reason="service not found in 10 s")
    else:
        future = client.call_async(Reinstate.Request(robot_id=robot, basket=basket,
                                                     note="restart run operator",
                                                     request_id=f"run-{robot}-{int(time.time())}"))
        rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
        r = future.result()
        if r is None:
            row.update(accepted=None, reason="no answer in 10 s")
        else:
            row.update(accepted=r.accepted, reason=r.reason, detail=r.detail)
    row["t_answer"] = round(time.time(), 3)
    with open(f"{out}/reinstate.jsonl", "a", encoding="utf-8") as f:
        f.write(json.dumps(row, ensure_ascii=False) + "\n")
    print(json.dumps(row, ensure_ascii=False))
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
