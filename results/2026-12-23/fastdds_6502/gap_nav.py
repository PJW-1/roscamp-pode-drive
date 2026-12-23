"""W6의 가짜 Nav2: 감시가 스레드를 저장한 뒤 묻는 Nav2 취소의 답을 붙잡아, 그사이 통신이 끊기고 새 목표가 들어온 상황을 만든다.
순서: 취소 셋을 붙잡음 → heartbeat 끊기(cut) → "남은 목표 없음"이라고 답함 → 다른 프로그램이 새 목표를 줌(길이 없어 서 있음)
→ heartbeat 잇기(link). 새 목표가 생겼다는 상태 알림도 감시에 닿지 않게 한다(취소로 상태가 바뀌면 다시 닿는다). 사건을 nav_gap.jsonl에 적는다."""
import glob, json, math, os, sys, threading, time
sys.path[:0] = [os.environ["FSM_TEST"]]
import rclpy
from action_msgs.msg import GoalStatusArray
from fake_nav import FakeNav
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile

o = os.environ["GAP"]
log, lock = open(f"{o}/nav_gap.jsonl", "w", buffering=1), threading.Lock()


def say(**k):
    with lock:
        log.write(json.dumps({"t": round(time.time(), 3), **k}, ensure_ascii=False) + "\n")


STATUS = "/pode1/navigate_to_pose/_action/status"
rclpy.init(args=["--ros-args", "-r", "__ns:=/pode1", "-r", "/tf:=tf", "-r", "/tf_static:=tf_static", "-r", f"{STATUS}:={STATUS}_raw"])
nav = FakeNav(start=(0.35, 1.55, math.pi / 2), speed=0.15)
release, held, holding = threading.Event(), set(), False


def wrap(name, server):
    real = server._execute_cancel_request

    async def cancel(request):
        if holding and not release.is_set():
            held.add(name)
            say(ev="held", server=name)
            release.wait(30.0)
        with nav.lock:
            active = {"backup": nav._backing is not None, "navigate_to_pose": nav.current is not None and nav.navigating,
                      "follow_path": nav.current is not None and not nav.navigating}[name]
        await real(request)
        say(ev="answered", server=name, goal_left=active)
    server._execute_cancel_request = cancel


for name, server in (("follow_path", nav._server), ("backup", nav._backup_server), ("navigate_to_pose", nav._nav_goal_server)):
    wrap(name, server)
ex = MultiThreadedExecutor(num_threads=12)
ex.add_node(nav)
other = rclpy.create_node("other_client", namespace="/pode1")
ex.add_node(other)
# 목표 상태 알림은 이 중계를 거친다. muted면 버린다(감시에 닿지 않은 것과 같다)
muted, latched = False, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
relay = rclpy.create_node("status_relay", use_global_arguments=False)
ex.add_node(relay)
out = relay.create_publisher(GoalStatusArray, STATUS, latched)
relay.create_subscription(GoalStatusArray, STATUS + "_raw", lambda m: say(ev="status_lost") if muted else out.publish(m), latched)
client = ActionClient(other, NavigateToPose, "navigate_to_pose")
threading.Thread(target=ex.spin, daemon=True).start()
while not glob.glob(f"{o}/hang/*"):
    time.sleep(0.05)
say(ev="saved")
time.sleep(0.7)  # 저장하기 직전에 물은 것은 그대로 답한다. 감시는 gdb가 끝난 뒤(약 2 s) 다시 묻는다
holding = True
while len(held) < 3:
    time.sleep(0.02)
open(f"{o}/cut", "w").close()
say(ev="cut")
time.sleep(2.5)
release.set()
time.sleep(0.5)
muted = True
nav.no_path = lambda: True  # 새 목표는 길이 없어 제자리에 서 있다: 바퀴만 보면 목표가 없는 것과 같다
goal = NavigateToPose.Goal()
goal.pose.header.frame_id = "map"
goal.pose.pose.position.x, goal.pose.pose.position.y = nav.pose[0] + 0.5, nav.pose[1]
goal.pose.pose.orientation.w = 1.0
sent = client.send_goal_async(goal)
while not sent.done():
    time.sleep(0.01)
say(ev="new_goal", accepted=bool(sent.result().accepted))
time.sleep(1.0)
with nav.lock:
    say(ev="link", goal_left=nav.current is not None, v=nav.v)
muted = False
open(f"{o}/link", "w").close()
mine = nav.current
while nav.current is not None and nav.current is mine:
    time.sleep(0.02)
say(ev="new_goal_end")
nav.no_path = None
while True:
    time.sleep(1.0)
