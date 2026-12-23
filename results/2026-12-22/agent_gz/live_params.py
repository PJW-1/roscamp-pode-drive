#!/usr/bin/env python3
"""실제로 뜬 파라미터 값을 적는다(유효 판 조건, README 2.6): live_params.py <로봇,로봇,...> "<노드> <이름>" ...
한 줄에 "<로봇> <노드> <이름> <ros2 param get과 같은 글>". `ros2 param get`을 하나씩 부르면 24개에 2 ~ 6분이 걸려, 그 전에 끝난 판이 무효가 됐다(12-24).
여기서는 모두 한꺼번에 묻는다. 아직 안 뜬 노드와 아직 없는 값(뜨는 중일 수 있다)은 WAIT_S까지 다시 묻는다."""
import sys
import time

WAIT_S, AGAIN_S = 40.0, 5.0
KINDS = {bool: "Boolean", int: "Integer", float: "Double", str: "String"}


def text(value):
    kind = KINDS.get(type(value))
    return f"{kind} value is: {value}" if kind else "Parameter not set"


def record(rows, ask, spin, say, now=time.monotonic):
    """rows의 (로봇, 노드, 이름)마다 한 줄. ask(row)는 물음(안 뜬 노드면 None), 물음의 value()는 (왔나, 값)."""
    end, asked, last = now() + WAIT_S, {}, {}
    left = list(rows)
    while left and now() < end:
        for row in left:
            if row not in asked or now() - asked[row][0] > AGAIN_S:
                asked[row] = (now(), ask(row))
        spin()
        for row in list(left):
            come, value = asked[row][1].value() if asked[row][1] else (False, None)
            if come:
                last[row] = text(value)
            if come and value is not None:
                say(" ".join([*row, last[row]]))
                left.remove(row)
    for row in left:
        say(" ".join([*row, last.get(row, "Node not found")]))


class Ask:
    def __init__(self, future, read):
        self.future, self.read = future, read

    def value(self):
        if not self.future.done():
            return False, None
        got = self.future.result().values
        return True, self.read(got[0]) if got else None


def main():
    import rclpy
    from rcl_interfaces.srv import GetParameters
    from rclpy.parameter import parameter_value_to_python
    keys = [tuple(a.split()) for a in sys.argv[2:]]
    rows = [(r, node, key) for r in sys.argv[1].split(",") for node, key in keys]
    rclpy.init()
    me = rclpy.create_node("live_params")
    clients = {(r, node): me.create_client(GetParameters, f"/{r}/{node}/get_parameters") for r, node, _ in rows}

    def ask(row):
        client = clients[row[:2]]
        return Ask(client.call_async(GetParameters.Request(names=[row[2]])), parameter_value_to_python) if client.service_is_ready() else None

    record(rows, ask, lambda: rclpy.spin_once(me, timeout_sec=0.05), lambda line: print(line, flush=True))
    me.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
