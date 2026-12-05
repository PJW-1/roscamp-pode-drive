# ---- 켜는 순서: action 서버가 보인 뒤에 lifecycle manager에 STARTUP을 보낸다(G12) ----
# bt_navigator는 activate할 때 행동 트리를 읽고, 트리의 ComputePathToPose 노드가 그 서버
# (compute_path_keep)를 wait_for_service_timeout(1초)만 기다린다. 서버가 아직 없으면
# "Error loading XML"로 activate가 실패하고 lifecycle manager가 bringup을 멈춘다. 그래서
# nav2.launch.py는 주행 쪽 manager를 autostart 없이 띄우고 StartAfterServer가 서버를 본 뒤 켠다.
# launch 프로세스의 ROS 노드(launch_ros, LoadComposableNodes와 같은 방식)를 써서 프로세스를
# 늘리지 않는다(Gazebo 세 대는 LOCALHOST DDS 참여자 한도 약 32에 가깝다).
import time

from launch.action import Action

WAIT_S = 1.0
LOG_EVERY_S = 5.0
CALL_TIMEOUT_S = 600.0  # manager가 노드 넷을 켜는 동안(실물 Pi4는 수십 초)
POLL_S = 0.05


def start_after_server(node, server, manager, delay_s, logger, stopped=lambda: False) -> bool:
    """delay_s를 기다리고, server(절대 action 이름)가 보이면 manager(절대 이름)를 켠다.
    node는 다른 곳에서 spin되고 있어야 한다(응답을 받으려고). manager가 성공을 돌려주면 참."""
    from nav2_msgs.action import ComputePathToPose
    from nav2_msgs.srv import ManageLifecycleNodes
    from rclpy.action import ActionClient

    end = time.monotonic() + delay_s
    if delay_s > 0:
        logger.info(f"waiting {delay_s:.1f} s before starting {manager}")
    while time.monotonic() < end:
        if stopped():
            return False
        time.sleep(min(POLL_S, max(0.0, end - time.monotonic())))
    action = ActionClient(node, ComputePathToPose, server)
    client = node.create_client(ManageLifecycleNodes, f"{manager}/manage_nodes")
    try:
        started = said = time.monotonic()
        while not action.wait_for_server(timeout_sec=WAIT_S):
            if stopped():
                return False
            if time.monotonic() - said >= LOG_EVERY_S:
                said = time.monotonic()
                logger.warning(f"{server} is not up after {said - started:.0f} s,"
                               f" {manager} waits")
        logger.info(f"{server} is up after {time.monotonic() - started:.1f} s,"
                    f" starting {manager}")
        while not client.wait_for_service(timeout_sec=WAIT_S):
            if stopped():
                return False
        future = client.call_async(ManageLifecycleNodes.Request(
            command=ManageLifecycleNodes.Request.STARTUP))
        end = time.monotonic() + CALL_TIMEOUT_S
        while not future.done() and time.monotonic() < end and not stopped():
            time.sleep(POLL_S)
        ok = future.done() and future.result() is not None and future.result().success
        (logger.info if ok else logger.error)(
            f"{manager} startup {'succeeded' if ok else 'failed'}")
        return ok
    finally:
        node.destroy_client(client)
        action.destroy()


class StartAfterServer(Action):
    """launch action: 뒤에서 start_after_server를 돌린다. 이름과 지연은 고정 값으로 받는다
    (include 인자는 밖으로 새어 다음 로봇 값이 되기 때문에, 만들 때 이미 읽은 값을 준다)."""

    def __init__(self, *, server: str, manager: str, delay_s: float, name: str, **kwargs):
        super().__init__(**kwargs)
        self.server, self.manager, self.delay_s, self.name = server, manager, delay_s, name

    def execute(self, context):
        import launch.logging
        from launch_ros.ros_adapters import get_ros_node
        node = get_ros_node(context)
        logger = launch.logging.get_logger(self.name)
        context.add_completion_future(context.asyncio_loop.run_in_executor(
            None, start_after_server, node, self.server, self.manager, self.delay_s, logger,
            lambda: context.is_shutdown))
