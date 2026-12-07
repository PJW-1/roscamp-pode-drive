#!/usr/bin/env python3
"""도킹 노드(/<robot>/dock 액션 서버)가 약속대로 동작하는지 한 번에 확인한다.

항목: 서버가 1개인가, 피드백의 phase, 결과, 결과 뒤 cmd_vel 조용함, (--cancel-after) 취소.
항목마다 `PASS <항목>: ...` 또는 `FAIL <항목>: ...` 한 줄을 찍고, 하나라도 FAIL이면 종료 코드 1.
도메인과 디스커버리 설정은 셸 환경을 그대로 쓴다(도구 안에서 바꾸지 않는다).
"""
import argparse
import sys
import time

# ---- 상태 · 취소 응답 코드(action_msgs) ----
SUCCEEDED, CANCELED, ABORTED = 4, 5, 6
CANCEL_OK = 0
MIN_QUIET_S = 5.0
GOAL_WAIT_S, LATE_WAIT_S = 10.0, 5.0  # 목표 응답 대기, 늦은 응답 대기
STATUS_NAMES = {SUCCEEDED: "SUCCEEDED", CANCELED: "CANCELED", ABORTED: "ABORTED"}

EPILOG = """실물 예(관제 PC, 실물 네트워크 환경을 불러온 셸에서):
  source tools/real_pode/pc_env.sh
  python3 tools/real_pode/dock_check.py --robot pode1 --dock WORK
  python3 tools/real_pode/dock_check.py --robot pode1 --dock WORK --cancel-after 2
"""


# ---- 판정(ROS 없음). (통과 여부, 한 줄)을 돌려준다 ----
def _line(ok: bool, item: str, text: str) -> tuple[bool, str]:
    return ok, f"{'PASS' if ok else 'FAIL'} {item}: {text}"


def judge_servers(nodes: list[str]) -> tuple[bool, str]:
    if len(nodes) == 1:
        return _line(True, "서버", f"1개, 노드 {nodes[0]}")
    return _line(False, "서버", f"{len(nodes)}개 (1개여야 함) {sorted(nodes)}")


def judge_phases(phases: list[str]) -> tuple[bool, str]:
    if not phases:
        return _line(False, "피드백", "phase를 하나도 받지 못함")
    return _line(True, "피드백", " -> ".join(phases))


def judge_result(status: int, success: bool, ex: float, ey: float, eyaw: float) -> tuple[bool, str]:
    shown = (f"상태 {STATUS_NAMES.get(status, status)}, success={success}, error_x_cm={ex:.1f}, "
             f"error_y_cm={ey:.1f}, error_yaw_deg={eyaw:.1f}")
    return _line(status == SUCCEEDED and success, "결과", shown)


def count_in_window(stamps: list[float], t_result: float, seconds: float) -> int:
    """결과 도착 시각부터 seconds 안에 받은 메시지 수."""
    return sum(1 for t in stamps if t_result <= t <= t_result + seconds)


def judge_quiet(count: int, seconds: float, complete: bool) -> tuple[bool, str]:
    if not complete:
        return _line(False, "조용함", f"결과 뒤 {seconds:g} s 창을 끝까지 관찰하지 못함")
    return _line(count == 0, "조용함", f"결과 뒤 {seconds:g} s 동안 cmd_vel {count}개 (0개여야 함)")


def judge_cancel(code: int, listed: bool, status: int, success: bool) -> tuple[bool, str]:
    shown = (f"취소 응답 코드 {code}, goals_canceling에 내 목표 {'있음' if listed else '없음'}, "
             f"상태 {STATUS_NAMES.get(status, status)}, success={success} "
             "(받아들임 · 목록에 있음 · CANCELED · success=false여야 함)")
    ok = code == CANCEL_OK and listed and status == CANCELED and not success
    return _line(ok, "취소", shown)


def exit_code(verdicts: list[tuple[bool, str]]) -> int:
    return 0 if all(ok for ok, _ in verdicts) else 1


# ---- ROS ----
def _server_nodes(node, action: str) -> list[str]:
    from rclpy.action.graph import get_action_server_names_and_types_by_node
    found = []
    for name, ns in node.get_node_names_and_namespaces():
        if (name, ns) == (node.get_name(), node.get_namespace()):
            continue
        try:
            served = get_action_server_names_and_types_by_node(node, name, ns)
        except Exception:  # 그새 사라진 노드
            continue
        if any(n == action and "fleet_interfaces/action/Dock" in types for n, types in served):
            found.append(f"{ns.rstrip('/')}/{name}")
    return sorted(found)


def run(args) -> int:
    import rclpy
    from fleet_interfaces.action import Dock
    from geometry_msgs.msg import Twist
    from rclpy.action import ActionClient
    from rclpy.qos import QoSProfile, ReliabilityPolicy

    verdicts: list[tuple[bool, str]] = []

    def report(verdict):
        verdicts.append(verdict)
        print(verdict[1], flush=True)

    rclpy.init()
    node = rclpy.create_node("dock_check")
    action = f"/{args.robot}/dock"

    def spin_for(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)

    def wait(future, seconds) -> bool:
        end = time.monotonic() + seconds
        while not future.done() and time.monotonic() < end and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
        return future.done()

    # ---- cmd_vel 구독은 목표를 보내기 전에 만든다. 결과가 오면 센다 ----
    stamps: list[float] = []
    state = {"t_result": None}

    def on_cmd(_msg):
        stamps.append(time.monotonic())

    node.create_subscription(Twist, f"/{args.robot}/cmd_vel", on_cmd,
                             QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT))
    handle = None
    result_future = None
    try:
        spin_for(args.wait_s)  # 그래프가 채워지도록
        servers = _server_nodes(node, action)
        report(judge_servers(servers))
        if len(servers) != 1:
            return 1
        client = ActionClient(node, Dock, action)
        if not client.wait_for_server(timeout_sec=5.0):
            report(_line(False, "목표", f"{action} 서버가 응답하지 않음"))
            return 1
        phases: list[str] = []

        def on_feedback(msg):
            phases.append(msg.feedback.phase)
            print(f"  phase: {msg.feedback.phase}", flush=True)

        send = client.send_goal_async(Dock.Goal(dock_id=args.dock), feedback_callback=on_feedback)
        if not wait(send, GOAL_WAIT_S):
            wait(send, LATE_WAIT_S)  # 늦게 받아들여진 목표를 찾아 취소하려고 더 기다린다
            if send.done() and send.result().accepted:
                handle = send.result()
            report(_line(False, "목표", f"dock_id={args.dock} 응답 없음"))
            return 1
        if not send.result().accepted:
            report(_line(False, "목표", f"dock_id={args.dock} 거절됨"))
            return 1
        handle = send.result()
        report(_line(True, "목표", f"dock_id={args.dock} 받아들여짐"))
        result_future = handle.get_result_async()
        result_future.add_done_callback(lambda _f: state.update(t_result=time.monotonic()))

        cancel_code = None
        if args.cancel_after is not None:
            spin_for(args.cancel_after)
            cancel = handle.cancel_goal_async()
            cancel_code, listed = -1, False
            if wait(cancel, 5.0):
                cancel_code = cancel.result().return_code
                mine = bytes(handle.goal_id.uuid)
                listed = any(bytes(g.goal_id.uuid) == mine for g in cancel.result().goals_canceling)
            print(f"  취소 보냄 (응답 코드 {cancel_code})", flush=True)
        if not wait(result_future, args.timeout):
            report(_line(False, "결과", f"{args.timeout:g} s 안에 결과가 오지 않음"))
            return 1
        res = result_future.result()
        if cancel_code is None:
            report(judge_phases(phases))
            r = res.result
            report(judge_result(res.status, r.success, r.error_x_cm, r.error_y_cm,
                                r.error_yaw_deg))
        else:
            report(judge_cancel(cancel_code, listed, res.status, res.result.success))
        t_res = state["t_result"] if state["t_result"] is not None else time.monotonic()
        while time.monotonic() < t_res + args.quiet_s and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
        complete = time.monotonic() >= t_res + args.quiet_s
        report(judge_quiet(count_in_window(stamps, t_res, args.quiet_s), args.quiet_s, complete))
        return exit_code(verdicts)
    finally:
        if handle is not None and (result_future is None or not result_future.done()):
            wait(handle.cancel_goal_async(), 3.0)  # 남은 목표는 취소하고 끝낸다
        node.destroy_node()
        rclpy.try_shutdown()


def _quiet_s(text: str) -> float:
    value = float(text)
    if value < MIN_QUIET_S:
        raise argparse.ArgumentTypeError(f"{MIN_QUIET_S:g} s 이상이어야 한다(짧으면 관찰 없이 통과한다)")
    return value


def parse_args(argv=None):
    ap = argparse.ArgumentParser(
        description=__doc__, epilog=EPILOG, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--robot", required=True, help="로봇 이름. 예: pode1")
    ap.add_argument("--dock", required=True, help="목표 dock_id. 예: WORK, OUTBOUND")
    ap.add_argument("--cancel-after", type=float, default=None, metavar="N",
                    help="목표를 받은 뒤 N 초에 취소하고 취소 규칙을 확인한다")
    ap.add_argument("--timeout", type=float, default=120.0, help="결과를 기다리는 시간(s)")
    ap.add_argument("--wait-s", type=float, default=4.0, help="서버를 세기 전 그래프를 기다리는 시간(s)")
    ap.add_argument("--quiet-s", type=_quiet_s, default=MIN_QUIET_S,
                    help=f"결과 뒤 cmd_vel을 지켜보는 시간(s). {MIN_QUIET_S:g} 이상")
    return ap.parse_args(argv)


def main(argv=None) -> int:
    return run(parse_args(argv))


if __name__ == "__main__":
    sys.exit(main())
