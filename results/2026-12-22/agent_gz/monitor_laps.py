#!/usr/bin/env python3
"""시나리오 모니터 그대로, 끝나는 조건만 하나 더한다: 주문이 끝나고 세 대가 주차했어도 청소 로봇이 정한 바퀴를
마쳤다는 사건(CLEAN_LAPS_END)이 나올 때까지 판을 이어 간다. 원래 모니터는 1바퀴 뒤 청소 로봇이 집에 서면 끝난다.
시나리오의 timeout_s는 그대로다."""
import sys

import rclpy
from fake_robots.scenario_monitor_node import ScenarioMonitorNode


def main():
    rclpy.init()
    node = ScenarioMonitorNode()
    judge, seen, ended = node.judge, node.judge.finished, []
    on_event = judge.on_event

    def watch(t, level, source, code, detail):
        if code == "CLEAN_LAPS_END":
            ended.append(t)
        return on_event(t, level, source, code, detail)

    judge.on_event = watch
    judge.finished = lambda t: seen(t) and (bool(ended) or t >= judge.scenario.timeout_s)
    try:
        while rclpy.ok() and node.exit_code is None:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    code = 1 if node.exit_code is None else node.exit_code
    node.destroy_node()
    rclpy.try_shutdown()
    sys.exit(code)


if __name__ == "__main__":
    main()
