"""감시 시험의 관제 흉내: heartbeat를 내고, 로봇이 다시 뜨면 모드를 다시 알리고, 목표를 계속 준다.
사건을 한 줄씩 적는다. CUT="시작 길이"면 그동안 heartbeat만 끊는다.
GAP=<폴더>면 그 안에 cut이 생긴 때부터 link가 생길 때까지 끊는다."""
import json, os, sys, threading, time
sys.path[:0] = [os.environ["FSM_TEST"]]
import rclpy
from fleet_interfaces.srv import SetMode
from nav_msgs.msg import Odometry
from probe import Probe, lane_goal
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import qos_profile_sensor_data

LEGS = [["P-3", "P-4", "P-5", "P-6"], ["P-6", "P-5", "P-4", "P-3"]]
rclpy.init()
out, odom = open(sys.argv[1], "w", buffering=1), open(sys.argv[1] + ".odom", "w", buffering=1)


def say(**k):
    out.write(json.dumps({"t": round(time.time(), 3), **k}, ensure_ascii=False) + "\n")


p = Probe(beat_hz=5.0)
p.create_subscription(Odometry, "/pode1/odom", lambda m: odom.write(
    f"{time.time():.3f} {m.twist.twist.linear.x:.4f}\n"), qos_profile_sensor_data)
ex = MultiThreadedExecutor(num_threads=6)
ex.add_node(p)
threading.Thread(target=ex.spin, daemon=True).start()
cut = [float(x) for x in os.environ.get("CUT", "").split()]
t0, boot, state, note, beating = time.monotonic(), None, None, "", True
handle = result = None  # 수락 기다림, 결과 기다림
leg, sent_at, mode_at = 0, 0.0, 0.0
while True:
    time.sleep(0.05)
    now = time.monotonic() - t0
    p.beating = not (cut and cut[0] <= now < cut[0] + cut[1])
    if "GAP" in os.environ and os.path.exists(os.environ["GAP"] + "/cut"):
        p.beating = os.path.exists(os.environ["GAP"] + "/link")
    if p.beating != beating:
        beating = p.beating
        say(ev="heartbeat", on=beating)
    s = p.last_state()
    if s is None:
        continue
    if s.boot_id != boot:
        boot, handle, result = s.boot_id, None, None
        say(ev="boot", id=boot[:8])
    if s.state != state:
        state = s.state
        say(ev="state", v=state)
    if s.detail and s.detail != note:
        note = s.detail
        say(ev="detail", v=note)
    fresh = time.monotonic() - p.states[-1][0] < 1.0
    if s.mode != "NORMAL" and fresh and now - mode_at > 2 and p._mode.service_is_ready():
        mode_at = now
        p._mode.call_async(SetMode.Request(request_id=f"m{now:.1f}", mode="NORMAL"))
    if result is not None and result.done():
        r = result.result().result
        say(ev="goal_end", ok=bool(r.success), why=r.reason, leg=leg)
        leg, handle, result, sent_at = leg + int(r.success), None, None, now
    if handle is not None and result is None and handle.done():
        h = handle.result()
        say(ev="accepted", v=bool(h.accepted))
        if h.accepted:
            result = h.get_result_async()
        else:
            handle, sent_at = None, now
    if (handle is None and fresh and s.mode == "NORMAL" and s.state == "IDLE"
            and now - sent_at > 1 and p.move.server_is_ready()):
        handle, sent_at = p.move.send_goal_async(lane_goal(LEGS[leg % 2])), now
        say(ev="goal", leg=leg)
